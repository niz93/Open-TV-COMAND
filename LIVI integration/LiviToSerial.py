#!/usr/bin/env python3
"""Open-TV-COMAND <-> modern LIVI bridge (LIVI 11 / protocol 12).

STM32 USB CDC: read RX CAN, write up to 8 encoded bytes for the IC.
LIVI: read nowPlaying from its versioned Unix core socket; publish VSS
signals through the official `livi-core api publish` CLI (no LIVI patch).
"""

import glob
import json
import os
import re
import select
import shutil
import socket
import struct
import subprocess
import threading
import time
import termios
import unicodedata
from pathlib import Path

try:
    from unidecode import unidecode
except ImportError:
    def unidecode(value):
        return value.encode('ascii', 'ignore').decode('ascii')

HOME = Path.home()
SERIAL_PORT = os.getenv('COMAND_SERIAL', '/dev/ttyACM0')

# Pinned to the actual LIVI core IPC protocol on main, 2026-12-20.
LIVI_PROTOCOL = 12
NUMBER_OF_CHARACTERS = 8
SCROLL_SPEED = 0.5
PAUSE_START = 2.0

CAN_PATTERN = re.compile(r'^RX ID\s+([0-9a-fA-F]{1,4})\s+(?:HEX|DATA:|Data:)(?:\s+((?:[0-9a-fA-F]{2}\s*)*))?\s*$')

VSS_SPEED = 'Speed'
VSS_GEAR = 'Powertrain.Transmission.SelectedGear'
VSS_NIGHT = 'Cabin.Infotainment.HMI.DayNightMode'
VSS_THEME = 'Cabin.Infotainment.HMI.IsDarkMode'
VSS_DIMMER = 'Cabin.Infotainment.HMI.Dimmer'


def core_sockets():
    explicit = os.getenv('LIVI_CORE_SOCKET')
    if explicit:
        return [explicit]
    uid = os.getuid()
    runtime = os.environ.get('XDG_RUNTIME_DIR')
    paths = []
    if runtime:
        paths.append(f'{runtime}/livi/core.sock')
    paths.extend([f'/run/user/{uid}/livi/core.sock', f'/tmp/livi-{uid}/core.sock'])
    return list(dict.fromkeys(paths))


def apply_patch(state, op):
    path = op.get('path', [])
    if not isinstance(path, list):
        return
    if not path:
        if op.get('op') == 'set' and isinstance(op.get('value'), dict):
            state.clear()
            state.update(op['value'])
        return
    obj = state
    try:
        for part in path[:-1]:
            obj = obj[int(part)] if isinstance(obj, list) else obj[part]
        key = path[-1]
        if isinstance(obj, list):
            key = int(key)
            if op.get('op') == 'set':
                if key == len(obj):
                    obj.append(op.get('value'))
                else:
                    obj[key] = op.get('value')
            elif op.get('op') == 'remove':
                obj.pop(key)
        elif isinstance(obj, dict):
            if op.get('op') == 'set':
                obj[key] = op.get('value')
            elif op.get('op') == 'remove':
                obj.pop(key, None)
    except (KeyError, IndexError, TypeError, ValueError):
        return


class MediaFeed:
    """LIVI IPC state mirror; runs independent from STM32 serial polling."""

    def __init__(self):
        self._song = 'STARTING'
        self._lock = threading.Lock()

    def title(self):
        with self._lock:
            return self._song

    def update(self, state):
        with self._lock:
            self._song = choose_text(state)

    def loop(self):
        while True:
            connected = False
            for path in core_sockets():
                try:
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                        client.settimeout(1.0)
                        client.connect(path)
                        connected = True
                        hello = json.dumps({
                            'type': 'hello', 'protocol': LIVI_PROTOCOL,
                            'client': 'Open-TV-COMAND',
                        }, separators=(',', ':')).encode('utf-8')
                        client.sendall(struct.pack('<I', len(hello)) + hello)
                        print(f'[LIVI] connected to {path}', flush=True)
                        data = bytearray()
                        state = {}
                        while True:
                            try:
                                chunk = client.recv(65536)
                            except socket.timeout:
                                continue
                            if not chunk:
                                raise ConnectionError('LIVI core closed the socket')
                            data.extend(chunk)
                            while len(data) >= 4:
                                size = struct.unpack_from('<I', data)[0]
                                if size > 16 * 1024 * 1024:
                                    raise ValueError(f'oversized LIVI frame: {size}')
                                if len(data) < size + 4:
                                    break
                                msg = json.loads(data[4:size + 4])
                                del data[:size + 4]
                                kind = msg.get('type')
                                if kind == 'welcome':
                                    state = msg.get('state') or {}
                                    if not isinstance(state, dict):
                                        state = {}
                                    self.update(state)
                                    print(f'[LIVI] core version: {msg.get("version")}', flush=True)
                                elif kind == 'patch':
                                    for op in msg.get('ops', []):
                                        apply_patch(state, op)
                                    self.update(state)
                                elif kind == 'refused':
                                    raise ValueError(f'LIVI refused IPC: {msg.get("reason")}')
                except (OSError, ValueError, ConnectionError, json.JSONDecodeError) as err:
                    if connected:
                        print(f'[LIVI] IPC lost: {err}', flush=True)
                    connected = False
            with self._lock:
                self._song = 'OFFLINE'
            time.sleep(2)


def livi_command():
    """Use the CLI shipped with the current LIVI AppImage or livi-core."""
    specified = os.getenv('LIVI_APPIMAGE')
    if specified:
        return [specified, 'api', 'publish']
    binary = shutil.which('livi-core')
    if binary:
        return [binary, 'api', 'publish']
    matches = []
    for pat in [str(HOME / 'LIVI/*linux-arm64.AppImage'),
                str(HOME / 'LIVI/*linux-*.AppImage'),
                str(HOME / '*linux-arm64.AppImage')]:
        matches.extend(glob.glob(pat))
    if matches:
        newest = max(set(matches), key=os.path.getmtime)
        return [newest, 'api', 'publish']
    return None


class VehiclePublisher:
    """Do not block serial receive while LIVI CLI starts or sends HTTPS."""

    def __init__(self):
        self.lock = threading.Lock()
        self.changed = threading.Event()
        self.latest = {}
        self.command = livi_command()

    def publish(self, changes):
        with self.lock:
            if any(self.latest.get(k) != v for k, v in changes.items()):
                self.latest.update(changes)
                self.latest = {k: v for k, v in self.latest.items() if v is not None}
                self.changed.set()

    def loop(self):
        while True:
            self.changed.wait(5)
            with self.lock:
                self.changed.clear()
                changes = self.latest.copy()
            if not changes:
                continue
            cmd = self.command or livi_command()
            if cmd is None:
                print('[VSS] LIVI CLI missing', flush=True)
                continue
            args = cmd + [f'{k}={str(v).lower() if isinstance(v, bool) else v}'
                          for k, v in changes.items()]
            try:
                run = subprocess.run(args, text=True, capture_output=True, timeout=7)
                if run.returncode:
                    print(f'[VSS] publish failed: {run.stderr.strip() or run.stdout.strip()}', flush=True)
                    time.sleep(1)
                else:
                    print(f'[VSS] {changes}', flush=True)
            except (OSError, subprocess.TimeoutExpired) as err:
                print(f'[VSS] publish error: {err}', flush=True)
                time.sleep(1)


def parse_can(line):
    match = CAN_PATTERN.match(line)
    if match is None:
        return None
    can_id = int(match.group(1), 16)
    raw = match.group(2) or ''
    payload = bytes.fromhex(raw) if raw.strip() else b''
    return can_id, payload


def decode_vehicle(can_id, data):
    out = {}
    if can_id == 0x448 and len(data) >= 4 and data[1:3] == b'\xE4\x00':
        # 0x02 = reverse; 0x01 = non-reverse (represented as drive).
        if data[3] == 0x02:
            out[VSS_GEAR] = -1
        elif data[3] == 0x01:
            out[VSS_GEAR] = 127
    elif can_id == 0x464 and len(data) >= 8 and data[1] == 0x24:
        # Preserve the original COMAND mapping; don't confuse 0x0264 with 0x0464.
        if data[3] == 0x00:
            out[VSS_DIMMER] = 0.0
        elif 0x0C <= data[3] <= 0x64:
            out[VSS_DIMMER] = float(data[3])
        if data[4] in (0x00, 0x40):
            night = data[4] == 0x40
            out[VSS_NIGHT] = 'NIGHT' if night else 'DAY'
            out[VSS_THEME] = night
        speed_raw = (data[7] << 8) | data[6]
        if speed_raw not in (0xFFFF, 0x3FFF) and speed_raw < 0x3FFF:
            out[VSS_SPEED] = round(speed_raw / 16.1, 1)
        else:
            out[VSS_SPEED] = None
    return out


def configure_serial(fd):
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
    attrs[3] = 0
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


# Add only characters verified on the IC TV text interface.
# Keys are Unicode characters; values are single Mercedes character bytes.
MERCEDES_CHARSET = {
    # Extended byte slots. Replace empty keys with verified Unicode characters.
    # Uncomment only after verification on IC TV; HU/QDX mappings are candidates.
    # 0x80-0x8F
    # '': 0x80,  # unknown
    # '': 0x81,  # unknown
    # '': 0x82,  # unknown
    # '': 0x83,  # unknown
    # '': 0x84,  # unknown
    # '': 0x85,  # unknown
    # '': 0x86,  # unknown
    # '': 0x87,  # unknown
    # '': 0x88,  # unknown
    # '': 0x89,  # unknown
     'Ñ': 0x8A,  # U+00D1;
    # '': 0x8B,  # unknown
    # '': 0x8C,  # unknown
    # '': 0x8D,  # unknown
    # '': 0x8E,  # unknown
    # '': 0x8F,  # unknown
    # 0x90-0x9F
    # '': 0x90,  # unknown
    # '': 0x91,  # unknown
    # '': 0x92,  # unknown
    # '': 0x93,  # unknown
    # '': 0x94,  # unknown
    # '': 0x95,  # unknown
    # '': 0x96,  # unknown
    # '': 0x97,  # unknown
    # '': 0x98,  # unknown
    # '': 0x99,  # unknown
    # '': 0x9A,  # unknown
    # '': 0x9B,  # unknown
    # '': 0x9C,  # unknown
    # '': 0x9D,  # unknown
    # '': 0x9E,  # unknown
    # '': 0x9F,  # unknown
    # 0xA0-0xAF
    # '': 0xA0,  # unknown
    # '': 0xA1,  # unknown
    # '': 0xA2,  # unknown
    # '': 0xA3,  # unknown
    # '': 0xA4,  # unknown
    # '': 0xA5,  # unknown
    # '': 0xA6,  # unknown
    # '': 0xA7,  # unknown
    # '': 0xA8,  # unknown
    # '': 0xA9,  # unknown
    # '': 0xAA,  # unknown
    # '': 0xAB,  # unknown
    # '': 0xAC,  # unknown
    # '': 0xAD,  # unknown
    # '': 0xAE,  # unknown
    # '': 0xAF,  # unknown
    # 0xB0-0xBF
     '°': 0xB0,  # U+00B0;
    # '': 0xB1,  # unknown
    # '': 0xB2,  # unknown
    # '': 0xB3,  # unknown
    # '': 0xB4,  # unknown
    # '': 0xB5,  # unknown
    # '': 0xB6,  # unknown
    # '': 0xB7,  # unknown
    # '': 0xB8,  # unknown
    # '': 0xB9,  # unknown
    # '': 0xBA,  # unknown
    # '': 0xBB,  # unknown
    # '': 0xBC,  # unknown
    # '': 0xBD,  # unknown
    # '': 0xBE,  # unknown
    # '': 0xBF,  # unknown
    # 0xC0-0xCF
     'Á': 0xC0,  # U+00C1;
     'À': 0xC1,  # U+00C0;
     'É': 0xC2,  # U+00C9;
     'È': 0xC3,  # U+00C8;
     'Í': 0xC4,  # U+00CD;
     'Ì': 0xC5,  # U+00CC;
     'Ó': 0xC6,  # U+00D3;
     'Ò': 0xC7,  # U+00D2;
     'Ú': 0xC8,  # U+00DA;
     'Ù': 0xC9,  # U+00D9;
    # '': 0xCA,  # unknown
    # '': 0xCB,  # unknown
    # '': 0xCC,  # unknown
    # '': 0xCD,  # unknown
    # '': 0xCE,  # unknown
    # '': 0xCF,  # unknown
    # 0xD0-0xDF
     'Â': 0xD0,  # U+00C2;
     'Ä': 0xD1,  # U+00C4;
     'Ê': 0xD2,  # U+00CA;
     'Ë': 0xD3,  # U+00CB;
     'Î': 0xD4,  # U+00CE;
     'Ï': 0xD5,  # U+00CF;
     'Ô': 0xD6,  # U+00D4;
     'Ö': 0xD7,  # U+00D6;
     'Û': 0xD8,  # U+00DB;
     'Ü': 0xD9,  # U+00DC;
    # '': 0xDA,  # unknown
    # '': 0xDB,  # unknown
    # '': 0xDC,  # unknown
    # '': 0xDD,  # unknown
    # '': 0xDE,  # unknown
    # '': 0xDF,  # unknown
    # 0xE0-0xEF
    # '': 0xE0,  # unknown
    # '': 0xE1,  # unknown
     'Æ': 0xE2,  # U+00C6;
    # '': 0xE3,  # unknown
    # '': 0xE4,  # unknown
    # '': 0xE5,  # unknown
    # '': 0xE6,  # unknown
    # '': 0xE7,  # unknown
    # '': 0xE8,  # unknown
    # '': 0xE9,  # unknown
    # '': 0xEA,  # unknown
    # '': 0xEB,  # unknown
    # '': 0xEC,  # unknown
    # '': 0xED,  # unknown
    # '': 0xEE,  # unknown
    # '': 0xEF,  # unknown
    # 0xF0-0xFF
    # '': 0xF0,  # unknown
    # '': 0xF1,  # unknown
    # '': 0xF2,  # unknown
    # '': 0xF3,  # unknown
    # '': 0xF4,  # unknown
    # '': 0xF5,  # unknown
    # '': 0xF6,  # unknown
    # '': 0xF7,  # unknown
    # '': 0xF8,  # unknown
    # '': 0xF9,  # unknown
    # '': 0xFA,  # unknown
    # '': 0xFB,  # unknown
    # '': 0xFC,  # unknown
    # '': 0xFD,  # unknown
    # '': 0xFE,  # unknown
    # '': 0xFF,  # unknown
}

PROTOCOL_LABELS = {'carplay': 'CARPLAY', 'androidauto': 'AND AUTO',
                   'airplay': 'AIRPLAY'}
SOURCE_LABELS = {'cd': 'CD', 'files': 'FILES', 'line': 'AUX',
                 'dab': 'DAB', 'fm': 'FM', 'phone': 'PHONE'}


def clean(value):
    return value.strip() if isinstance(value, str) and value.strip() != '-' else ''


def choose_text(state):
    now = state.get('nowPlaying') or {}
    sessions = state.get('sessions') or {}
    protocol = sessions.get('active')
    label = PROTOCOL_LABELS.get(protocol, '')
    if now.get('playing') is True:
        source = now.get('player')
        source_label = (label or 'PHONE') if source == 'phone' else SOURCE_LABELS.get(source, '')
        for candidate in (clean(now.get('title')), clean(now.get('app')), source_label):
            if candidate:
                return candidate
    if protocol:
        devices = [d for d in (state.get('devices') or [])
                   if isinstance(d, dict) and d.get('status') == 'active'
                   and d.get('protocol') == protocol]
        # Do not guess which phone is selected when multiple candidates exist.
        if len(devices) == 1:
            name = clean(devices[0].get('name'))
            if name:
                return name
        return label or 'PHONE'
    return 'LIVI'


def encode_cluster(text):
    result = bytearray()
    for char in unicodedata.normalize('NFC', text):
        if char in MERCEDES_CHARSET:
            code = MERCEDES_CHARSET[char]
            if not isinstance(code, int) or not 0x20 <= code <= 0xFF or code == 0x7F:
                raise ValueError(f'Invalid IC character code: {code!r}')
            result.append(code)
        elif 0x20 <= ord(char) <= 0x7E:
            result.append(ord(char))
        else:
            fallback = unidecode(char)
            result.extend(ord(c) for c in fallback if 0x20 <= ord(c) <= 0x7E)
    return bytes(result).strip() or b'?'


def write_cluster(fd, payload):
    payload = payload[:NUMBER_OF_CHARACTERS]
    if payload:
        try:
            written = os.write(fd, payload)
            if written != len(payload):
                print('[COMAND] partial serial TX', flush=True)
        except BlockingIOError:
            print('[COMAND] serial TX would block, text skipped', flush=True)


def main():
    media = MediaFeed()
    publisher = VehiclePublisher()
    threading.Thread(target=media.loop, daemon=True, name='livi-ipc').start()
    threading.Thread(target=publisher.loop, daemon=True, name='vss-publish').start()

    fd = os.open(SERIAL_PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    configure_serial(fd)
    print(f'[COMAND] serial {SERIAL_PORT}', flush=True)

    last_song = None
    scroll_text = b''
    max_steps = 0
    step = 0
    next_action = 0.0
    mode = 'IDLE'
    serial_buffer = bytearray()
    try:
        while True:
            now = time.monotonic()
            ready, _, _ = select.select([fd], [], [], 0.05)
            if ready:
                try:
                    chunk = os.read(fd, 4096)
                except BlockingIOError:
                    chunk = b''
                if chunk:
                    serial_buffer.extend(chunk)
                    while True:
                        indexes = [i for i in (serial_buffer.find(b'\n'),
                                               serial_buffer.find(b'\r')) if i >= 0]
                        if not indexes:
                            break
                        idx = min(indexes)
                        line = bytes(serial_buffer[:idx]).decode('ascii', 'replace').strip()
                        del serial_buffer[:idx + 1]
                        if not line:
                            continue
                        if line.startswith(('RX ID ', 'TX ID ')):
                            print(f'[CAN] {line}', flush=True)
                            if line.startswith('RX ID '):
                                packet = parse_can(line)
                                if packet:
                                    publisher.publish(decode_vehicle(*packet))
                    if len(serial_buffer) > 65536:
                        print('[COMAND] serial line overflow', flush=True)
                        serial_buffer.clear()
            song = media.title()
            if song != last_song:
                encoded_song = encode_cluster(song)
                last_song = song
                step = 0
                print(f'[IC] {song!r} -> {encoded_song!r}', flush=True)
                if len(encoded_song) > NUMBER_OF_CHARACTERS:
                    scroll_text = encoded_song + b' ' * NUMBER_OF_CHARACTERS + encoded_song
                    max_steps = len(encoded_song) + NUMBER_OF_CHARACTERS
                    mode = 'PAUSE'
                    next_action = now + PAUSE_START
                else:
                    scroll_text = encoded_song
                    max_steps = 0
                    mode = 'IDLE'
                write_cluster(fd, scroll_text[:NUMBER_OF_CHARACTERS])
            elif mode == 'PAUSE' and now >= next_action:
                mode = 'SCROLLING'
                step += 1
                write_cluster(fd, scroll_text[step:step + NUMBER_OF_CHARACTERS])
                next_action = now + SCROLL_SPEED
            elif mode == 'SCROLLING' and now >= next_action:
                step += 1
                write_cluster(fd, scroll_text[step:step + NUMBER_OF_CHARACTERS])
                next_action = now + SCROLL_SPEED
                if step >= max_steps:
                    mode = 'FINISHED'
    finally:
        os.close(fd)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass

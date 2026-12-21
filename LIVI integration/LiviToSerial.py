#!/usr/bin/env python3
"""Open-TV-COMAND <-> modern LIVI bridge (LIVI 11 / protocol 12).

STM32 USB CDC: read RX CAN, write up to 8 encoded bytes for the IC.
LIVI: read nowPlaying from its versioned Unix core socket; publish VSS
signals through the official `livi-core api publish` CLI (no LIVI patch).
"""

import csv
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


# Authoritative IC byte-to-glyph table, recorded from the physical IC display.
# Duplicate glyphs use their lowest byte as the canonical encoder value:
# e.g. H -> 0x48 (also shown by 0xE9), _ -> 0x5F (also 0x7C).
def load_ic_charset():
    table = Path(__file__).with_name('COMAND_IC_charset.csv')
    mapping = {}
    with table.open('r', encoding='utf-8-sig', newline='') as source:
        rows = list(csv.DictReader(source))
    if len(rows) != 256:
        raise ValueError(f'IC charset requires 256 entries: {table}')
    for byte, row in enumerate(rows):
        if row['hex'] != f'{byte:02X}' or int(row['byte']) != byte:
            raise ValueError(f'Invalid IC charset row at byte {byte:02X}')
        status = row['status']
        glyph = row['glyph']
        if status == 'observed':
            if len(glyph) != 1 or row['unicode'] != f'U+{ord(glyph):04X}':
                raise ValueError(f'Invalid Unicode glyph at IC byte {byte:02X}')
            mapping.setdefault(glyph, byte)
        elif status == 'terminator':
            if byte != 0 or glyph:
                raise ValueError('Only 00 can be the NUL terminator')
        elif status == 'placeholder':
            if glyph != '□' or byte not in (*range(1, 0x20), 0x7F, 0xFF):
                raise ValueError(f'Unexpected IC placeholder at {byte:02X}')
        else:
            raise ValueError(f'Invalid IC charset status: {status!r}')
    if '?' not in mapping or ' ' not in mapping:
        raise ValueError('Missing mandatory IC fallback characters')
    return mapping


MERCEDES_CHARSET = load_ic_charset()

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
    # Every printable character (including ASCII) must pass through the IC
    # mapping. Raw ASCII bytes are NOT safe: $ is 0xAB, not 0x24.
    result = bytearray()
    for char in unicodedata.normalize('NFC', text):
        code = MERCEDES_CHARSET.get(char)
        if code is not None:
            result.append(code)
            continue
        # Transliteration is only for characters absent from the IC table.
        # Its output must use the same charset mapping, not raw ASCII.
        for plain in unidecode(char) or '?':
            result.append(MERCEDES_CHARSET.get(plain, MERCEDES_CHARSET['?']))
    return bytes(result).strip() or bytes([MERCEDES_CHARSET['?']])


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

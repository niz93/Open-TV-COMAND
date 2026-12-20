#!/usr/bin/env python3
import argparse, os, select, termios, time

def frame(code):
    return f'{code:02X} [ '.encode('ascii') + bytes([code]) + b' ]'

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', default=os.getenv('COMAND_SERIAL', '/dev/ttyACM0'))
    p.add_argument('--start', type=lambda x: int(x,16), default=0x00)
    p.add_argument('--end', type=lambda x: int(x,16), default=0xFF)
    p.add_argument('--interval', type=float, default=0.5)
    p.add_argument('--repeat', action='store_true')
    a = p.parse_args()
    if not 0x00 <= a.start <= a.end <= 0xFF or not a.interval > 0:
        p.error('Range must be 00..FF; interval must be positive')
    fd = os.open(a.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    old = None
    try:
        old = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        while True:
            for code in range(a.start, a.end + 1):
                payload = frame(code)
                if not select.select([], [fd], [], 1)[1] or os.write(fd, payload) != len(payload):
                    raise RuntimeError('USB CDC write failed or partial')
                print(f'{code:02X}: {payload.hex(" ").upper()}', flush=True)
                deadline = time.monotonic() + a.interval
                while (remaining := deadline - time.monotonic()) > 0:
                    if select.select([fd], [], [], remaining)[0]:
                        try: os.read(fd, 8192)
                        except BlockingIOError: pass
            if not a.repeat: break
    except KeyboardInterrupt:
        print('\nStopped')
    finally:
        try:
            if old is not None: termios.tcsetattr(fd, termios.TCSANOW, old)
        finally: os.close(fd)

if __name__ == '__main__': main()

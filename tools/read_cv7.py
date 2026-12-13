#!/usr/bin/env python3
"""Passively display checksum-validated CV7 acceleration and angular velocity.

No device commands are sent. Host UART settings are restored on exit.
Requires python3-serial. Do not run alongside another UART owner.
"""
import argparse
import fcntl
import math
import os
import struct
import subprocess
import termios
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyTHS1')
    parser.add_argument('--baud', type=int, default=921600)
    parser.add_argument('--duration', type=float, default=10, help='seconds; 0 until Ctrl+C')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error('duration must be finite and nonnegative')
    if subprocess.run(['fuser', args.port], capture_output=True).returncode != 1:
        parser.error('串口被占用或無法確認使用狀態')
    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    original = termios.tcgetattr(fd)
    count = 0
    start = last_print = time.monotonic()
    buf = bytearray()
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1, exclusive=True) as ser:
            fcntl.ioctl(ser.fileno(), termios.TIOCEXCL)
            try:
                while args.duration == 0 or time.monotonic() - start < args.duration:
                    buf.extend(ser.read(4096))
                    while len(buf) >= 6:
                        if buf[:2] != b'\x75\x65':
                            del buf[0]
                            continue
                        size = buf[3] + 6
                        if len(buf) < size:
                            break
                        packet = bytes(buf[:size])
                        a = b = 0
                        for value in packet[:-2]:
                            a = (a + value) & 255
                            b = (b + a) & 255
                        if packet[-2:] != bytes([a, b]):
                            del buf[0]
                            continue
                        del buf[:size]
                        if packet[2] != 0x80:
                            continue
                        fields = {}
                        pos, end = 4, size - 2
                        while pos + 2 <= end:
                            length, descriptor = packet[pos:pos+2]
                            if length < 2 or pos + length > end:
                                break
                            if descriptor in (4, 5) and length == 14:
                                fields[descriptor] = struct.unpack('>fff', packet[pos+2:pos+length])
                            pos += length
                        if pos != end or not all(d in fields for d in (4, 5)):
                            continue
                        if not all(math.isfinite(v) for xyz in fields.values() for v in xyz):
                            continue
                        count += 1
                        now = time.monotonic()
                        if now - last_print >= 0.5:
                            accel = ', '.join(f'{v: .5f}' for v in fields[4])
                            gyro = ', '.join(f'{v: .5f}' for v in fields[5])
                            print(f'accel [g] XYZ=({accel})  gyro [rad/s] XYZ=({gyro})', flush=True)
                            last_print = now
            finally:
                fcntl.ioctl(ser.fileno(), termios.TIOCNXCL)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            termios.tcsetattr(fd, termios.TCSANOW, original)
        finally:
            os.close(fd)
    print(f'有效加速度／角速度資料：{count} 筆；主機串口設定已還原。')
    return 0 if count else 1


if __name__ == '__main__':
    raise SystemExit(main())

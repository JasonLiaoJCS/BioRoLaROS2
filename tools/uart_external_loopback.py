#!/usr/bin/env python3
"""Test physical UART TX/RX loopback only after disconnecting the IMU signals."""
import argparse
import array
import copy
import fcntl
import json
import os
from pathlib import Path
import select
import secrets
import subprocess
import termios
import time


def counters(fd):
    data = array.array('i', [0] * 20)
    fcntl.ioctl(fd, termios.TIOCGICOUNT, data, True)
    return dict(zip(('cts', 'dsr', 'rng', 'dcd', 'rx', 'tx', 'frame',
                     'overrun', 'parity', 'brk', 'buf_overrun'), data))


def exchange(fd, payload):
    sent = 0
    received = bytearray()
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        readable, writable, _ = select.select(
            [fd], [fd] if sent < len(payload) else [], [], 0.01)
        if writable:
            try:
                sent += os.write(fd, payload[sent:sent + 64])
            except BlockingIOError:
                pass
        if readable:
            try:
                received.extend(os.read(fd, 8192))
            except BlockingIOError:
                pass
        if sent == len(payload) and len(received) >= len(payload):
            break
    return sent, bytes(received)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--loopback-connected', action='store_true',
                        help='IMU signals disconnected; only Orin pins 8 and 10 joined')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not args.loopback_connected:
        parser.error('Requires physical IMU disconnection and pin 8-to-10 loopback first')
    port = '/dev/ttyTHS1'
    if subprocess.run(['fuser', port], capture_output=True).returncode != 1:
        raise RuntimeError('UART occupied or ownership check failed')
    # Reserve output before touching UART; never overwrite earlier evidence.
    with args.output.open('x') as output:
        report = dict(port=port, physical_loopback=True, results=[],
                      host_configuration_restored=False, passed=False)
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        original = None
        exclusive = False
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            exclusive = True
            original = termios.tcgetattr(fd)
            for rate in (115200, 921600):
                attrs = copy.deepcopy(original)
                attrs[0] = attrs[1] = attrs[3] = 0
                attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
                attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
                attrs[4] = attrs[5] = getattr(termios, 'B' + str(rate))
                attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                for trial in range(3):
                    termios.tcflush(fd, termios.TCIFLUSH)
                    before = counters(fd)
                    payload = b'ORIN-EXTERNAL-LOOPBACK:' + secrets.token_bytes(16) + bytes(range(256))
                    sent, received = exchange(fd, payload)
                    after = counters(fd)
                    errors = {key: after[key]-before[key] for key in
                              ('frame', 'overrun', 'parity', 'brk', 'buf_overrun')}
                    row = dict(baud=rate, trial=trial+1, sent=sent,
                               received=len(received), exact_match=received == payload,
                               errors=errors,
                               passed=(sent == len(payload) and received == payload
                                       and not any(errors.values())))
                    report['results'].append(row)
                    print(json.dumps(row), flush=True)
            report['passed'] = all(row['passed'] for row in report['results'])
        except BaseException as exc:
            report['error'] = str(exc)
            raise
        finally:
            try:
                if original is not None:
                    termios.tcsetattr(fd, termios.TCSANOW, original)
                    report['host_configuration_restored'] = termios.tcgetattr(fd) == original
            finally:
                if exclusive:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
                os.close(fd)
                json.dump(report, output, indent=2)
                output.write('\n')
        return 0 if report['passed'] and report['host_configuration_restored'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Bounded, read-only host/network recording; never imports ROS or controls hardware."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import datetime
import json
import os
from pathlib import Path
import re
import subprocess
import time


def read(path):
    try:
        # Some Tegra sysfs sensors can return EAGAIN. Treat that sample as
        # unavailable instead of letting TextIO's decoder abort the recorder.
        fd = os.open(path, os.O_RDONLY)
        try:
            return os.read(fd, 65536).decode('utf-8', errors='replace').strip()
        finally:
            os.close(fd)
    except OSError:
        return None


def probe(host):
    start = time.monotonic()
    try:
        result = subprocess.run(['ping', '-n', '-c', '1', '-W', '1', host],
                                capture_output=True, text=True, timeout=2)
        match = re.search(r'time[=<]([\d.]+)', result.stdout)
        return dict(host=host, reachable=result.returncode == 0,
                    rtt_ms=float(match[1]) if match else None,
                    elapsed_s=time.monotonic()-start)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return dict(host=host, reachable=None, error=type(exc).__name__)


def snapshot():
    memory = {}
    for line in (read('/proc/meminfo') or '').splitlines():
        key, value = line.split(':', 1)
        if key in ('MemTotal', 'MemAvailable', 'SwapTotal', 'SwapFree', 'Dirty', 'Writeback'):
            memory[key] = int(value.split()[0])  # kB
    vm = {}
    for line in (read('/proc/vmstat') or '').splitlines():
        key, value = line.split()
        if key in ('pswpin', 'pswpout', 'pgmajfault', 'oom_kill'):
            vm[key] = int(value)
    interfaces = {}
    for interface in Path('/sys/class/net').iterdir():
        if interface.name == 'lo':
            continue
        values = {key:read(interface/key) for key in ('operstate','carrier','speed','carrier_changes')}
        values['counters'] = {key:read(interface/'statistics'/key) for key in
            ('rx_bytes','tx_bytes','rx_errors','tx_errors','rx_dropped','tx_dropped')}
        interfaces[interface.name] = values
    processes = []
    for directory in Path('/proc').iterdir():
        if not directory.name.isdecimal():
            continue
        fields = dict(line.split(':',1) for line in (read(directory/'status') or '').splitlines()
                      if ':' in line)
        if 'VmRSS' in fields:
            processes.append(dict(pid=int(directory.name), name=fields.get('Name','').strip(),
                                  rss_kb=int(fields['VmRSS'].split()[0])))
    thermal = {read(zone/'type'):read(zone/'temp') for zone in
               Path('/sys/class/thermal').glob('thermal_zone*')}
    return dict(wall_time=datetime.datetime.now().astimezone().isoformat(),
                monotonic_s=time.monotonic(), boot_id=read('/proc/sys/kernel/random/boot_id'),
                uptime=read('/proc/uptime'), load=read('/proc/loadavg'),
                cpu=read('/proc/stat'), memory_kb=memory, vm_counters=vm,
                interfaces=interfaces, thermal_millidegrees=thermal,
                top_rss=sorted(processes,key=lambda p:p['rss_kb'],reverse=True)[:10])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=int, default=60, help='Seconds, 1..3600; default 60')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--peers', nargs='*', default=['192.168.30.1','192.168.30.254','192.168.30.213'])
    args = parser.parse_args()
    if not 1 <= args.duration <= 3600:
        parser.error('--duration must be 1..3600')
    # Accept only IPv4 literals, not flags or arbitrary command text.
    import ipaddress
    for peer in args.peers:
        ipaddress.IPv4Address(peer)
    output = args.output or (Path.home()/'.local/state/rinbo_control/host-health'/
        (datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'.jsonl'))
    output.parent.mkdir(parents=True, exist_ok=True)
    print('唯讀監測，不上電、不啟動動作。紀錄：'+str(output), flush=True)
    deadline = time.monotonic()+args.duration
    try:
        with output.open('x') as stream, ThreadPoolExecutor(max_workers=3) as pool:
            while time.monotonic() < deadline:
                started = time.monotonic()
                value = snapshot()
                value['peers'] = list(pool.map(probe, args.peers))
                value['sample_elapsed_s'] = time.monotonic()-started
                stream.write(json.dumps(value,ensure_ascii=False)+'\n')
                stream.flush()
                os.fsync(stream.fileno())
                time.sleep(max(0, min(deadline-time.monotonic(), 1-(time.monotonic()-started))))
    except KeyboardInterrupt:
        pass
    print('監測結束；沒有改動設備狀態。', flush=True)


if __name__ == '__main__':
    main()

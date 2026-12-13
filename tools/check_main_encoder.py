#!/usr/bin/env python3
"""Offline cross-package check of the 2026-12-13 main-axis scale. No ROS or network."""
import argparse
import ast
import math
from pathlib import Path
import re
import statistics
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/rinbo_control'))
from rinbo_control.main_encoder import COUNTS_PER_TURN, COUNTS_PER_RAD
from rinbo_control.encoder_live import degrees


def verify(condition, label):
    if not condition:
        raise ValueError(f'主腳換算不一致：{label}')


def check(installed=False):
    main = ROOT / 'src/rinbo_fsm/src'
    panel = ROOT / 'src/rinbo_control/rinbo_control'
    bridge = ROOT / 'src/redrhex_lowlevel_bridge'
    # Six sbRIO periods from the 2026-12-13 measurement, L1..R3.
    observed = [54978.5, 54946, 55021.5, 54988, 55005.5, 54966.5]
    verify(round(statistics.mean(observed), 2) == COUNTS_PER_TURN, 'Hall 樣本')
    for leg in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3'):
        sign = -1 if leg[0] == 'L' else 1
        for turns in (0, .25, .5, 1, -1, 10):
            raw = turns * COUNTS_PER_TURN * sign
            verify(math.isclose(degrees(leg, raw), 360*turns), leg)
            verify(math.isclose(raw / COUNTS_PER_RAD, sign*turns*math.tau), leg)
    cpp = re.findall(r'kMainCountsPerTurn\s*=\s*([\d.]+);', (main/'main_encoder.hpp').read_text())
    verify(list(map(float, cpp)) == [COUNTS_PER_TURN], 'C++')
    node = bridge/'redrhex_lowlevel_bridge/lowlevel_bridge_node.py'
    defaults = [x.args[1].value for x in ast.walk(ast.parse(node.read_text()))
                if isinstance(x, ast.Call) and len(x.args) >= 2 and
                getattr(x.args[0], 'value', None) == 'rinbo.main_position_counts_per_rev']
    verify(defaults == [COUNTS_PER_TURN], node)
    profiles = list((bridge/'config').glob('*.yaml'))
    if installed:
        pkg = ROOT/'install/redrhex_lowlevel_bridge'
        profiles += list((pkg/'share/redrhex_lowlevel_bridge/config').glob('*.yaml'))
        profiles += list((Path.home()/'redrhex_site').glob('lowlevel_bridge*.yaml'))
        verify((pkg/'lib/python3.10/site-packages/redrhex_lowlevel_bridge'/node.name).read_bytes()
               == node.read_bytes(), 'installed bridge')
        for name in ('main_encoder','cycle_file','feedback','demo','encoder_live','motion_limits',
                     'presentation','wiring','console','panel_view','panel_protocol','panel_native'):
            py = name + '.py'
            verify((ROOT/'install/rinbo_control/lib/python3.10/site-packages/rinbo_control'/py).read_bytes()
                   == (panel/py).read_bytes(), py)
    count = 0
    for path in profiles:
        for line in path.read_text().splitlines():
            if line.strip().startswith('main_position_counts_per_rev:'):
                verify(float(line.split(':')[1].split('#')[0]) == COUNTS_PER_TURN, path)
                count += 1
    verify(count >= (8 if installed else 4), 'bridge profiles')
    print(f'PASS  6 legs  {COUNTS_PER_TURN:.2f} counts/rev  {count} bridge profiles')


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--installed', action='store_true')
    check(args.parse_args().installed)

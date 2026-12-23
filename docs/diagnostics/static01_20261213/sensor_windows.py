"""Offline audit of sbRIO driver.csv. Rail bits are requests, not sensed voltages.
Print separate continuous windows. Never manufacture a position or bridge an outage.
Run: python3 sensor_windows.py <recording-dir> [<another-recording-dir> ...]
"""
import csv
from itertools import groupby
from pathlib import Path
import sys

LEGS = 'l1 l2 l3 r1 r2 r3'.split()
ENC = ['enc_' + leg for leg in LEGS]
HALL = ['hall_' + leg for leg in LEGS]


def groups(path):
    with (path / 'sbrio/driver.csv').open() as f:
        reader = csv.reader(f)
        index = next(reader).index
        e, h = [list(map(index, keys)) for keys in (ENC, HALL)]
        rails = list(map(index, ('digital_req', 'signal_req', 'power_req')))
        session, valid, seq, acq = map(index, ('session','valid_motor','seq','acq_ns'))
        commands = [index(p + leg) for p in ('enable_', 'pwm_', 'reset_') for leg in LEGS]
        def records():
            previous = None
            segment = 0
            for row in reader:
                n,t = int(row[seq]), int(row[acq])
                if previous and (n != (previous[0]+1) % 2**32 or t <= previous[1]):
                    segment += 1
                previous = n,t
                key = (row[session], segment, ''.join(row[i] for i in rails), row[valid])
                yield key, n, t, tuple(int(row[i]) for i in e), tuple(int(row[i]) for i in h), any(int(row[i]) for i in commands)
        for (sid, segment, bits, ok), g in groupby(records(), key=lambda r:r[0]):
            _, start, t0, base, halls, active = next(g)
            prev = last = base
            n,t = start,t0
            moves = enabled = hall_events = 0
            first = None
            enabled += active
            for _, n, t, last, hnow, active in g:
                if last != prev:
                    moves += 1
                    if first is None:
                        first = round((t-t0)/1e6, 3)
                hall_events += sum(x!=y for x,y in zip(halls,hnow))
                prev, halls = last,hnow
                enabled += active
            yield [path.name,sid,segment,bits,ok,'candidate' if bits in ('110','111') and ok=='1' else 'exclude',
                   start,n,round((t-t0)/1e6,3),*base,*last,moves,first,hall_events,enabled]


if __name__=='__main__':
    writer = csv.writer(sys.stdout)
    writer.writerow(['recording','session','segment','digital_signal_power','valid_motor','offline_only',
                     'first_seq','last_seq','duration_ms',*['first_'+i for i in ENC],*['last_'+i for i in ENC],
                     'count_change_frames','first_count_change_ms','hall_edges','any_enable_pwm_reset_frames'])
    for folder in sys.argv[1:]:
        writer.writerows(groups(Path(folder)))

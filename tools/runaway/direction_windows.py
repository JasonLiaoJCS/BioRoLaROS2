"""Index complete ranges in driver.csv. No wall-clock matching or control I/O."""
from collections import deque
import csv
from pathlib import Path

LEGS = 'l1 l2 l3 r1 r2 r3'.split()
BEFORE = 50_000_000
AFTER = 350_000_000


class Windows:
    """Called by the Orin decoder. Keep only a short history of row numbers."""
    def __init__(self, directory):
        self.directory = Path(directory)
        self.history = deque()
        self.pending = deque()
        self.active = set()
        self.count = 0
        self.last = None
        self.file = None

    def finish_segment(self):
        while self.pending:
            self.flush(False)
        self.history.clear()
        self.active.clear()

    def flush(self, complete):
        deadline, start, full, event = self.pending.popleft()
        self.writer.writerow(event + [start, self.last, int(full), int(complete)])

    def observe(self, r, prev, step, number, deltas):
        t = r['start_ns']
        if not prev or step != 1 or not 0 < t-prev['start_ns'] <= 10_000_000:
            self.finish_segment()
            prev = None
        self.last = number
        self.history.append((t, number))
        while len(self.history)>1 and self.history[1][0] <= t-BEFORE:
            self.history.popleft()
        while self.pending and self.pending[0][0] <= t:
            self.flush(True)
        events = set()
        if r['updated'] in (3, 4):
            events.add(('all', 'command_lock'))
        for leg, delta in zip(LEGS, deltas):
            if not r['valid_motor'] or not r['enable_'+leg] or r['reset_'+leg]:
                continue
            if r['write_status_'+leg] < 0:
                events.add((leg, 'write_error'))
                continue
            direction = r['direction_'+leg]
            continuous = (prev and prev['valid_motor'] and prev['enable_'+leg] and
                          not prev['reset_'+leg] and prev['write_status_'+leg]>=0)
            changed = continuous and (
                direction != prev['direction_'+leg])
            if changed:
                events.add((leg, 'switch'))
            # Driver direction gate: a nonzero request held at zero output.
            if r['received_'+leg] >= 1 and not r['pwm_'+leg]:
                events.add((leg, 'held'))
            if r['fast_read_ns_'+leg]:
                if r['fast_status_'+leg] < 0:
                    events.add((leg, 'read_error'))
                else:
                    if direction != r['fast_dir_'+leg]:
                        events.add((leg, 'register_direction'))
                    if r['pwm_'+leg] != r['fast_input_'+leg]:
                        events.add((leg, 'register_input'))
            # This describes motion against effort, including ordinary braking.
            # The encoder sample predates this pass's output. Skip transitions.
            if (continuous and not changed and delta and
                    prev['pwm_'+leg] and r['pwm_'+leg] and (delta>0) != bool(direction)):
                events.add((leg, 'opposite_delta'))
        for leg, why in sorted(events):
            if why != 'switch' and (leg, why) in self.active:
                continue
            start, first = self.history[0]
            detail = ['']*8
            if leg != 'all':
                read = r['fast_read_ns_'+leg]
                good = read and r['fast_status_'+leg]>=0
                write = r['dir_write_ns_'+leg]
                pwm = r['pwm_write_ns_'+leg]
                detail = [r['direction_'+leg], r['pwm_'+leg],
                          prev['direction_'+leg] if why=='switch' else '',
                          prev['pwm_'+leg] if why=='switch' else '',
                          r['fast_dir_'+leg] if good else '',
                          r['fast_input_'+leg] if good else '',
                          pwm-write if write and pwm>=write else '',
                          read-pwm if pwm and read and read>=pwm else '']
            self.pending.append((t+AFTER, first, start<=t-BEFORE,
                                 [number, r['session'], r['seq'], leg, why, t,
                                  r['bridge'], r['command'], r['request']] + detail))
            self.count += 1
        self.active = events

    def __enter__(self):
        self.file = (self.directory/'direction_events.csv').open('x',newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow('row session seq leg event start_ns bridge command request '
                             'driver_dir driver_input previous_dir previous_input fast_dir fast_input '
                             'dir_to_input_write_ns input_write_to_read_ns '
                             'first_row last_row full_before full_after'.split())
        return self

    def __exit__(self, *args):
        try:
            self.finish_segment()
        finally:
            self.file.close()


def correlate(directory):
    """Exact join with Orin TCP attempts. Multiple attempts stay ambiguous."""
    directory = Path(directory)
    trace = directory.parent/'transport.csv'
    if not trace.is_file():
        return '無 Orin 傳送紀錄'
    def key(r):
        return r['bridge'], r['command'], r['request']
    with (directory/'direction_events.csv').open() as f:
        wanted = {key(r): [0,0,'','','',''] for r in csv.DictReader(f)}
    with trace.open() as f:
        for r in csv.DictReader(f):
            info = wanted.get(key(r))
            if info is None or r['is_send']!='1':
                continue
            info[0] += 1
            if r['ok']=='1':
                info[1] += 1
                if info[1]==1:
                    info[2:] = [r[k] for k in ('enqueue_ns','send_start_ns','send_done_ns','dir_mask')]
                else:
                    info[2:] = ['']*4
    with (directory/'direction_sends.csv').open('x',newline='') as f:
        writer = csv.writer(f)
        writer.writerow('bridge command request attempts successes enqueue_ns send_start_ns send_done_ns dir_mask'.split())
        for ids, info in wanted.items():
            writer.writerow(list(ids)+info)
    counts = {}
    held = 0
    with (directory/'direction_events.csv').open() as src, (directory/'direction_check.csv').open('x',newline='') as out:
        reader = csv.DictReader(src)
        writer = csv.writer(out)
        writer.writerow(reader.fieldnames+['orin_dir','orin_vs_driver','driver_vs_register','input_vs_register'])
        for row in reader:
            leg = row['leg']
            attempts, successes, *_, mask = wanted[key(row)]
            origin = ''
            if leg in LEGS and successes==1 and mask.isdigit() and 0<=int(mask)<64:
                origin = str((int(mask)>>LEGS.index(leg))&1)
            def compare(a,b):
                return 'unknown' if not a or not b else 'match' if a==b else 'different'
            checks = [compare(origin,row['driver_dir']),compare(row['driver_dir'],row['fast_dir']),
                      compare(row['driver_input'],row['fast_input'])]
            if row['event']=='held':
                # The request may legitimately differ until the gate lets DIR move.
                held += 1
                if checks[0]=='different': checks[0]='held'
            verdict = 'different' if 'different' in checks else 'unknown' if 'unknown' in checks else 'match'
            writer.writerow(list(row.values())+[origin]+checks)
            counts[verdict] = counts.get(verdict,0)+1
    return ('命令可唯一配對 {}/{}　事件比對 一致 {} 不符 {} 無法判定 {}'.format(
        sum(v[1]==1 for v in wanted.values()),len(wanted),
        *(counts.get(k,0) for k in ('match','different','unknown')))+
        ('　方向保護暫停 {} 次'.format(held) if held else ''))

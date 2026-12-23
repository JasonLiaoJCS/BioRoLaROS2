"""Read-only: did a leg travel against a steady motor command in the last dual recording?

DIR=1 raises and DIR=0 lowers the main encoder count on every leg. Ordinary
braking right after a direction switch is small; a leg that keeps losing ground
while the driver holds one direction is what the operator needs to see.
"""
import csv
import re
import time
from pathlib import Path

from .main_encoder import COUNTS_PER_TURN
from .plans import LEGS, POSITIONS
from .recording_history import recordings

ACTIONS = {'Calibration': '校正', 'Standing': '站立', 'WireTest': '逐軸試動', 'Manual': '逐腳動作'}
FOLDER = re.compile(r'\d{8}_\d{6}_(\w+)-[a-f0-9]{32}_\d+(?:_\d+)?')
LIMIT = 1024          # counts, about 6.7 degrees; same limit as the controllers' stop
NOTE = 300            # about 2 degrees
MAX_BYTES = 150_000_000


def action_of(folder):
    match = FOLDER.fullmatch(folder.name)
    return match[1] if match else None


def latest(root, state):
    """Newest dual recording, whether or not its trace has arrived."""
    return next((run for run in recordings(Path(root), Path(state))
                 if (run.folder/'driver-run.json').is_file()), None)


def scan(path):
    """Per leg: largest travel against one uninterrupted command direction."""
    legs = {leg: dict(lost=0., at=None, driven=0) for leg in LEGS}
    track = dict.fromkeys(LEGS)            # (direction, furthest count)
    first = last = None
    with Path(path).open(newline='') as stream:
        rows = csv.reader(stream)
        head = {name: i for i, name in enumerate(next(rows))}
        clock = head['start_ns']
        columns = [(leg, *(head[f'{name}_{leg.lower()}'] for name in
                           ('enable', 'pwm', 'direction', 'enc', 'reset'))) for leg in LEGS]
        for row in rows:
            if len(row) != len(head):
                continue                   # an unfinished last line
            now = int(row[clock])
            first = now if first is None else first
            last = now
            for leg, enable, pwm, direction, enc, reset in columns:
                if row[enable] != '1' or row[reset] != '0' or float(row[pwm]) == 0:
                    track[leg] = None      # coasting or zeroing is not a reversal
                    continue
                item = legs[leg]
                item['driven'] += 1
                count = float(row[enc])
                sign = 1 if row[direction] == '1' else -1
                old = track[leg]
                if old is None or old[0] != sign or (count-old[1])*sign > 0:
                    track[leg] = (sign, count)
                    continue
                lost = (old[1]-count)*sign
                if lost > item['lost']:
                    item.update(lost=lost, at=(now-first)/1e9)
    if first is None:
        raise ValueError('這場錄製沒有完整資料。')
    return legs, (last-first)/1e9


def held(folder):
    """How often the sbRIO direction guard paused output, per leg."""
    count = dict.fromkeys(LEGS, 0)
    try:
        with (folder/'direction_events.csv').open(newline='') as stream:
            for row in csv.DictReader(stream):
                leg = (row.get('leg') or '').upper()
                if row.get('event') == 'held' and leg in count:
                    count[leg] += 1
    except OSError:
        pass
    return count


def render(run, legs, seconds, holds):
    # Gaits and free-form recordings accelerate and brake all the time. The same
    # travel is reported there, but it never condemns a zero point.
    still = action_of(run.folder) in ACTIONS
    lines = [f'【各腳健檢】{run.start:%Y/%m/%d %H:%M:%S}　{ACTIONS.get(action_of(run.folder), run.name)}　錄製 {seconds:.0f} 秒',
             '看的是：命令方向沒變時，腳有沒有自己往反方向跑。', '']
    bad = []
    for leg in LEGS:
        item = legs[leg]
        angle = item['lost']*360/COUNTS_PER_TURN
        if not item['driven']:
            text = '沒有出力，無法判斷'
        elif item['lost'] >= LIMIT:
            bad.append(leg)
            text = f'! {"倒轉" if still else "回退"} {angle:.0f}°　發生在錄製第 {item["at"]:.1f} 秒'
        elif item['lost'] >= NOTE:
            text = f'小幅回退 {angle:.1f}°，多半是煞車，留意是否變大'
        else:
            text = f'正常　最大回退 {angle:.1f}°'
        if holds[leg]:
            text += f'　換向保護暫停 {holds[leg]} 次'
        lines.append(f'{POSITIONS[leg]} {leg}　{text}')
    lines.append('')
    if bad and not still:
        lines += [f'結論：{"、".join(bad)} 在這場動作中回退較大。步態會頻繁加減速，不等於故障，請和其他場次比較。',
                  '要確認方向和零點：3 d、4 d 各錄一場校正與站立，再輸入 legcheck。']
    elif bad:
        lines += [f'結論：{"、".join(bad)} 曾在命令沒變時倒轉。這場的零點不要採用。',
                  '下一步：輸入 3 重新校正並選 d 錄製，再看是不是同一隻腳。先不要走 Tripod。']
    elif not any(item['driven'] for item in legs.values()):
        lines.append('結論：這場六腳主馬達都沒有出力，看不出有沒有倒轉。')
    else:
        lines.append('結論：有出力的腳都沒有倒轉。只代表這一場。')
    lines.append('資料夾　'+run.folder.name)
    return '\n'.join(lines)


def report(root, state):
    run = latest(root, state)
    if run is None:
        return '還沒有可以檢查的錄製。下次動作選 d（雙端），結束後再輸入 legcheck。'
    return report_for(run)


def report_for(run):
    if not (run.folder/'driver-run.json').is_file():
        return '這場只錄了 Orin，沒有底層資料，無法健檢。下次動作選 d（雙端）。'
    trace = run.folder/'sbrio'
    if not (trace/'report.txt').is_file() or not (trace/'driver.csv').is_file():
        recent = time.time()-run.folder.stat().st_mtime < 180
        return (f'{run.start:%H:%M:%S} 那場的底層資料'+
                ('還在取回，過幾秒再試。' if recent else '沒有取回。輸入 r 選這場，再按 f 補取。'))
    if (trace/'driver.csv').stat().st_size > MAX_BYTES:
        return '這場錄製太長，面板內不分析。請另錄一場短的校正或站立。'
    legs, seconds = scan(trace/'driver.csv')
    return render(run, legs, seconds, held(trace))

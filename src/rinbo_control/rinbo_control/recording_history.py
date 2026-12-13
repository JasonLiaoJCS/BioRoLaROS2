"""Browse recordings on disk, including runs left behind by a lost connection."""
from contextlib import closing, nullcontext
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import re
import shutil
import sqlite3

from .experiment import transfer
from .panel_view import compact_line, panel_width

RUN = re.compile(r'(\d{8})_(\d{6})_([\w.-]+)')
FPGA = re.compile(r'fpga-(\d{8})-(\d{6})-[a-f0-9]+')
AUTO = re.compile(r'(\w+)-([a-f0-9]{32})_\d+(?:_\d+)?')
SAMPLES = ('summary.csv', 'controller_samples.csv', 'commands.csv', 'power_samples.csv', 'fpga.csv')


@dataclass(frozen=True)
class Recording:
    folder: Path
    start: datetime
    name: str

    def times(self):
        end = None
        partial = False
        for name in SAMPLES:
            path = self.folder/name
            if not path.is_file() or path.is_symlink():
                continue
            try:
                stamp, unfinished = last_sample(path)
            except OSError:
                partial = True
                continue
            partial |= unfinished
            if stamp and stamp >= self.start and (end is None or stamp > end):
                end = stamp
        finish = '未知'
        if end:
            finish = end.strftime('%H:%M:%S' if end.date() == self.start.date() else '%m/%d %H:%M:%S')
        return f'{self.start:%Y/%m/%d %H:%M:%S} → {finish}', partial


def last_sample(path):
    # A power cut can leave a partial row or a zero-filled tail. Read only
    # the end of each stream and require a complete line before showing a time.
    with path.open('rb') as stream:
        size = stream.seek(0, 2)
        stream.seek(max(0, size-32768))
        tail = stream.read(32768)
        if size > 32768:
            tail = tail.partition(b'\n')[2]
    complete, _, remainder = tail.rpartition(b'\n')
    for row in reversed(complete.splitlines()):
        fields = row.split(b',', 2)
        if len(fields) < 3:
            continue
        try:
            if path.name == 'fpga.csv':
                stamp = datetime.fromisoformat(fields[0].decode())
            elif path.name == 'summary.csv':
                stamp = datetime.fromisoformat(fields[1].decode())
            else:
                stamp = datetime.fromtimestamp(float(fields[0]))
            return stamp.astimezone().replace(tzinfo=None), bool(remainder)
        except (ValueError, OverflowError, OSError):
            continue
    return None, bool(remainder)


def recording_name(name, db):
    match = AUTO.fullmatch(name)
    if not match:
        return name
    action, rid = match.groups()
    if action == 'Tripod' and db is not None:
        # Single-leg and file playback also use the Tripod executable.
        try:
            row = db.execute("""SELECT json_extract(request,'$.data.leg'),
                json_extract(request,'$.data.cycle'),json_extract(request,'$.data.speed')
                FROM requests WHERE id=?""", (rid,)).fetchone()
            if row:
                leg, cycle, speed = row
                if leg in ('L1','L2','L3','R1','R2','R3'):
                    return '單腳 '+leg
                if cycle in ('mixed606','mixed606-cad') and isinstance(speed,(int,float)):
                    return f'{cycle} {speed:g}×'
        except sqlite3.Error:
            pass  # The directory remains downloadable without panel history.
    return action


def panel_history(state):
    path = state/'panel.sqlite3'
    try:
        if path.is_file():
            return closing(sqlite3.connect(path.absolute().as_uri()+'?mode=ro', uri=True, timeout=0))
    except (OSError, sqlite3.Error):
        pass
    return nullcontext()


def recordings(root, state):
    if not root.exists():
        return []
    runs = []
    with panel_history(state) as db:
        for path in root.iterdir():
            match = RUN.fullmatch(path.name) or FPGA.fullmatch(path.name)
            if not match or path.is_symlink() or not path.is_dir():
                continue
            try:
                if not any((path/name).is_file() and not (path/name).is_symlink() for name in SAMPLES):
                    continue
                start = datetime.strptime(match[1]+match[2], '%Y%m%d%H%M%S')
            except (ValueError, OSError):
                continue
            name = 'FPGA' if match.re is FPGA else recording_name(match[3], db)
            runs.append(Recording(path, start, name))
    return sorted(runs, key=lambda run: (run.start, run.folder.name), reverse=True)


def browse(root, state, ask, draw, *, standalone=False):
    """Freeze the list until explicit refresh. Numbers here never dispatch motion."""
    runs = recordings(root, state)
    page_size = max(3, min(10, shutil.get_terminal_size().lines-11))
    offset = 0
    selected = None
    error = ''
    while True:
        visible = runs[offset:offset+page_size]
        lines = [f'最近錄製　共 {len(runs)} 場　｜　Orin 本機時間', '']
        if selected:
            times, partial = selected.times()
            lines.extend([selected.name, '開始 → 最後完整資料', times, ''])
            if not selected.folder.is_dir() or selected.folder.is_symlink():
                lines.append('找不到這場錄製，請按 r 更新。')
            else:
                checkpoint=selected.folder/'checkpoint'
                if checkpoint.is_file():
                    try:
                        info=checkpoint.read_text().splitlines()
                        complete=len(info)==8+int((selected.folder/'transport.csv').exists()) and info[0]=='closed' and all(
                            Path(name).name==name and (selected.folder/name).stat().st_size==int(size)
                            for name,size in (row.split() for row in info[1:]))
                    except (ValueError,OSError):
                        complete=False
                    lines.append('Orin 已關檔，大小吻合。' if complete else 'Orin 未確認完整關檔，請保留原檔。')
                if (selected.folder/'sbrio'/'report.txt').is_file():
                    lines.append('含 sbRIO 底層資料，完整性見 sbrio/report.txt。')
                    if (selected.folder/'sbrio'/'direction_events.csv').is_file():
                        lines.append('換向診斷　sbrio/direction_events.csv（含正常換向）')
                elif (selected.folder/'driver-run.json').is_file():
                    lines.append('sbRIO 資料尚未取回，稍後重查或回資料頁輸入 sd。')
                    lines.append('配對資料夾　'+selected.folder.name)
                if partial:
                    lines.append('有檔案尾列未寫完，下載會保留原檔。')
                lines.extend([transfer(selected.folder, directory=True), ''])
            lines.append('[Enter] 回清單　[r] 更新清單')
        else:
            if visible:
                lines.append('     開始時間            → 最後資料   測試')
            else:
                lines.append('尚無錄製資料。')
            for number, run in enumerate(visible, 1):
                times, partial = run.times()
                marker = '＊' if partial else '  '
                title = compact_line(run.name, max(14, panel_width()-40))
                lines.append(f'[{number:>2}] {times} {marker}{title}')
            if visible:
                lines.extend(['', '＊ 尾列未寫完。結束時間取最後一筆完整資料。'])
            nav = []
            if offset:
                nav.append('[p] 上一頁')
            if offset+page_size < len(runs):
                nav.append('[n] 下一頁')
            nav.extend(['[r] 更新', '[Enter] 離開' if standalone else '[Enter] 回資料'])
            lines.append('　'.join(nav))
        if not standalone:
            lines.append('[s] 停動作　[x] 停止並關電　[e] 急停')
        if error:
            lines.append(error)
        draw('\n'.join(lines))
        key = ask('輸入選項' if selected or not visible else '輸入本頁編號取得 scp').lower()
        error = ''
        if not standalone and key in ('s','x','e','急停','estop','off','stop','停動作','關電','stopmotion','b','q','0'):
            return key
        if standalone and key in ('b','q','0'):
            return None
        if key in ('', 'up', '回', '返回', 'back'):
            if not selected:
                return None
            selected = None
        elif key == 'r':
            runs = recordings(root, state)
            selected = None
            offset = 0
        elif not selected and key == 'n' and offset+page_size < len(runs):
            offset += page_size
        elif not selected and key == 'p' and offset:
            offset -= page_size
        elif key in {str(i) for i in range(1,len(visible)+1)}:
            selected = visible[int(key)-1]
        else:
            error = '請輸入畫面上的編號或選項。'

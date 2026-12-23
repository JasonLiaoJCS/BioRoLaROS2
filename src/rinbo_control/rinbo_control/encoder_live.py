"""Live, read-only view of all 12 encoders. Never sends motion or power commands.

The ROS reader runs in its own process (like encoder_calibration --capture) and
streams one JSON line per update, so the panel process never initialises rclpy.
"""
import json
import math
import os
import select
import subprocess
import sys
import time

from .main_encoder import COUNTS_PER_TURN
from .encoder_calibration import FIELDS
from .plans import LEGS

POSITIONS = dict(zip(LEGS, ('左前', '左中', '左後', '右前', '右中', '右後')))
STOPS = {'e': 'EmergencyStop', 'x': 'Stop', 's': 'StopMotion'}
MAIN_MOVED_DEG = 0.5   # highlight threshold, display only
ABAD_MOVED = 3         # counts, display only


def degrees(leg, counts):
    # Same convention as feedback.status / manual_motion.hpp: left is reversed.
    return counts * (-1 if leg.startswith('L') else 1) * 360.0 / COUNTS_PER_TURN


def stream(period=.2):
    """Child-process entry: print one JSON sample per period until killed."""
    from .feedback import Feedback, sensor_window
    feedback = Feedback()
    try:
        while True:
            motor, power = feedback.fresh('/motor/state'), feedback.fresh('/power/state')
            window = sensor_window(motor) if power and power.digital and power.signal else None
            row = dict(t=time.time(), fresh=bool(window), window=window,
                       sensors_on=bool(power and power.digital and power.signal),
                       relay_on=bool(power.power) if power is not None else None,
                       voltage=power.v_7 if power is not None and math.isfinite(power.v_7) else None)
            if window:
                raw = {}
                for i, name in enumerate(FIELDS):
                    value = float(getattr(motor, name).position if i < 6 else getattr(motor, name).position_encoder)
                    raw[name] = value if math.isfinite(value) else None
                row['raw'] = raw
            print(json.dumps(row), flush=True)
            time.sleep(period)
    finally:
        feedback.close()


class ProcessSource:
    """Reads the child stream without ever blocking the panel."""
    def __init__(self):
        self.proc = subprocess.Popen([sys.executable, '-m', 'rinbo_control.encoder_live', '--stream'],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.latest = None
        self.buffer = ''

    def poll(self):
        fd = self.proc.stdout.fileno()
        while select.select([fd], [], [], 0)[0]:
            chunk = os.read(fd, 65536).decode(errors='ignore')
            if not chunk:
                break
            self.buffer += chunk
            *lines, self.buffer = self.buffer.split('\n')
            for line in lines:
                try:
                    self.latest = json.loads(line)
                except ValueError:
                    pass
        if self.proc.poll() is not None and self.latest is not None:
            self.latest = dict(self.latest, fresh=False, ended=True)
        return self.latest

    def close(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(2)
            except subprocess.TimeoutExpired:
                self.proc.kill()


class SampleSource:
    """Demo/offline: poll runtime.encoder_sample()."""
    def __init__(self, runtime):
        self.runtime = runtime

    def poll(self):
        try:
            sample = self.runtime.encoder_sample()
        except (RuntimeError, ValueError, OSError):
            return dict(t=time.time(), fresh=False, sensors_on=False)
        return dict(t=time.time(), fresh=True, sensors_on=True, relay_on=False, raw=dict(sample['raw']))

    def close(self):
        pass


def render(sample, start, note='', color=True):
    """Text table of all 12 channels; start holds the reference for Δ."""
    hi = (lambda s: f'\033[1;33m{s}\033[0m') if color else (lambda s: f'*{s}')
    lines = ['即時編碼器　12 路（只讀，不會讓馬達動）', f'主腳 360° = {COUNTS_PER_TURN:,.2f} 格　ABAD 顯示伺服刻度']
    if not sample:
        lines.append('等待回讀…（需要已建立通訊；若一直沒有數字，先按 b 返回，再按 1 建立通訊）')
    else:
        power = {True: '開啟', False: '關閉'}.get(sample.get('relay_on'), '未知')
        volt = f" CH7 {sample['voltage']:.2f} V" if sample.get('voltage') is not None else ''
        state = '即時' if sample.get('fresh') else '過期／無回讀'
        lines.append(f'回讀 {state}　動力 {power}{volt}　{time.strftime("%H:%M:%S", time.localtime(sample["t"]))}')
        if not sample.get('sensors_on'):
            lines.append('感測器未供電：數字可能是 0 或不更新。按 b 返回，按 1 建立通訊後再看。')
    # ABAD servos sit on the motor power rail and only answer the RS485 poll
    # while the relay is on; otherwise the FPGA keeps their last reply.
    abad_live = bool(sample) and sample.get('relay_on') is True
    if sample and not abad_live:
        lines.append('側擺（ABAD）伺服只在「動力開啟」時回報位置；目前動力關閉，側擺數字是最後一次讀值，不會變。'
                     '要看側擺即時值：按 b 返回，按 2 開啟動力後再輸入 counts。主腳讀值不受影響。')
    lines += ['', '腳位        主腳刻度      主腳角度    Δ角度     側擺刻度   Δ側擺']
    raw = (sample or {}).get('raw') or {}
    for leg in LEGS:
        main, abad = raw.get(leg.lower()), raw.get('s'+leg.lower())
        ref = start.get(leg.lower()), start.get('s'+leg.lower())
        if main is None:
            cells = f'{"—":>12}  {"—":>10}  {"—":>8}'
        else:
            d = degrees(leg, main - ref[0]) if ref[0] is not None else 0.0
            delta = f'{d:+8.2f}°'
            cells = f'{main:>12.0f}  {degrees(leg, main):>9.2f}°  ' + (hi(delta) if abs(d) >= MAIN_MOVED_DEG else delta)
        if abad is None:
            cells += f'  {"—":>10}  {"—":>6}'
        elif not abad_live:
            cells += f'  {abad:>10.0f}  {"凍結":>4}'
        else:
            da = abad - ref[1] if ref[1] is not None else 0
            delta = f'{da:+6.0f}'
            cells += f'  {abad:>10.0f}  ' + (hi(delta) if abs(da) >= ABAD_MOVED else delta)
        lines.append(f'{POSITIONS[leg]} {leg}  {cells}')
    lines += ['', 'Δ 是從開啟此畫面（或按 z）以來的變化；變化明顯的會標亮。',
              '[z] Δ 歸零　[b]／Enter 返回　[e] 急停　[x] 關電　[s] 停步']
    if note:
        lines.append(note)
    return '\n'.join(lines)


def watch(runtime, draw, ask, source=None, period=.2):
    """Refresh until b/Enter. Returns the last table as plain text for last_result."""
    from .terminal import stop_keys
    from .demo import DemoRuntime
    source = source or (SampleSource(runtime) if isinstance(runtime, DemoRuntime) else ProcessSource())
    start, note, sample, window = {}, '', None, None
    try:
        with stop_keys:
            while True:
                sample = source.poll() or sample
                if (sample or {}).get('window') != window:
                    window = sample.get('window')
                    if start:
                        start, note = {}, '感測期間改變，Δ 重新起算。'
                raw = (sample or {}).get('raw') or {}
                for key, value in raw.items():
                    if start.get(key) is None and value is not None:
                        start[key] = value
                draw(render(sample, start, note))
                if sys.stdin.isatty():
                    fd = sys.stdin.fileno()
                    if not select.select([fd], [], [], period)[0]:
                        continue
                    key = os.read(fd, 1).decode(errors='ignore').lower()
                else:
                    key = ask('選項，Enter 返回').strip().lower()
                if key in ('b', '', '\n', '\r', 'q'):
                    break
                if key == 'z':
                    start, note = {k: v for k, v in raw.items()}, 'Δ 已歸零。'
                elif key in STOPS:
                    runtime.run_action(STOPS[key], wait=False, cancellable=False)
                    note = {'e': '已送出急停。', 'x': '已送出停止並關電。', 's': '已送出停止動作。'}[key]
    finally:
        source.close()
    return render(sample, start, color=False)


if __name__ == '__main__':
    if sys.argv[1:] != ['--stream']:
        raise SystemExit('usage: python -m rinbo_control.encoder_live --stream')
    try:
        stream()
    except KeyboardInterrupt:
        pass

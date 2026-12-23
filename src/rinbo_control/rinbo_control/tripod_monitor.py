"""Tripod readback from the native process. Observing never commands motion."""
import math
import re
import time
from collections import deque

from .experiment import transfer
from .main_encoder import COUNTS_PER_TURN

PHASE = {'STARTUP': '起步對位', 'RUNNING': '行走中', 'STOPPING': '正在減速停步'}
STOP = {'StopMotion': '操作者要求正常停步', 'Stop': '操作者要求停止並關電',
        'EmergencyStop': '操作者按下急停'}


def stop_reason(raw):
    if 'mixed606 alignment timeout: ' in raw:
        leg = raw.split('mixed606 alignment timeout: ', 1)[1].split()[0]
        return f'{leg} 在等待時間內未到達軌跡的起始角度，已停止。'
    reason = raw.partition('TRIPOD SAFETY STOP:')[2].strip() or raw.strip()
    match = re.search(r'bus (under|over)voltage ch(\d+)=([\d.]+)V threshold=([\d.]+)V', reason)
    if match:
        kind, channel, volts, limit = match.groups()
        return f'供電電壓過{"低" if kind == "under" else "高"}。第 {channel} 路量到 {float(volts):.2f} V，保護門檻 {limit} V。'
    match = re.search(r'(/motor/state|/power/state) stale for ([\d.]+)s', reason)
    if match:
        what = '馬達位置' if match[1] == '/motor/state' else '供電狀態'
        return f'{what}回報中斷了 {float(match[2]):.3f} 秒。'
    match = re.search(r'heartbeat became stale.*?age_s=([\d.]+) limit_s=([\d.]+)', reason)
    if match:
        return f'馬達控制心跳中斷了 {float(match[1]):.3f} 秒，時限 {float(match[2]):.3f} 秒。'
    match = re.search(r'leg current limit max=([\d.]+)A threshold=([\d.]+)A', reason)
    if match:
        return f'腳部電流過高，量到 {float(match[1]):.2f} A，保護門檻 {match[2]} A。'
    match = re.search(r'position error[: ]+([LR][123])(?: counts=|=)(\S+)', reason)
    if match:
        return f'{match[1]} 主腳實際位置偏離指令位置，誤差 {match[2]} 個編碼器刻度。'
    for fragment, explanation in (
        ('sensor feedback unavailable', '腳位感測中斷或校正已過期。請檢查感測供電與線路，重新校正、站立。'),
        ('sensor continuity lost', '感測資料中斷。請確認供電與線路，重新校正、站立。'),
        ('hard leg current exceeds 10A', '腳部電流超過 10 A 的保護上限。'),
        ('software /estop asserted', '控制器收到了軟體急停訊號。'),
        ('bridge did not acknowledge', '通訊橋接程式未確認收到馬達指令。'),
        ('handshake timeout: no trusted arbiter heartbeat', '啟動超時，未收到可信的馬達控制心跳。'),
        ('handshake timeout: no correlated disabled-command ACK', '啟動超時，控制端未確認已停用馬達輸出。'),
        ('handshake timeout', '馬達控制端未在時限內完成啟動握手。'),
        ('motor command graph became invalid', '馬達命令的發布來源改變，控制器已停止輸出。'),
        ('endpoint identity was revoked', '馬達控制端撤銷了本次控制授權。'),
        ('safety clock moved backward', '控制器發現量測時間倒退，無法判定資料是否有效。'),
        ('controlled shutdown timeout', '正常減速停步超過時限，控制器啟動保護。'),
        ('power relay is off', '動力繼電器已關閉。'),
        ('no /power/state', '控制器沒有收到供電狀態回報。'),
        ('invalid NaN/Inf in /power/state', '收到無效的電源量測值。'),
        ('non-positive motion sample interval', '兩次馬達量測的時間順序異常。'),
        ('no /motor/state', '控制器沒有收到馬達位置回報。'),
        ('boot/latch epoch changed', '馬達控制端的啟動或保護狀態改變，原本的控制授權已失效。'),
        ('refused the first active hold', '馬達控制端拒絕了第一個保持姿勢指令。'),
        ('controller_restarted', '面板服務重新啟動，無法確認前一次步態如何結束。'),
    ):
        if fragment in reason:
            return explanation
    return '控制器回報：'+reason.splitlines()[0][:200] if reason else '控制器沒有提供停止原因。'


def frame_summary(line, selected):
    """Only the current controller frame, never interpolated or carried forward."""
    samples = {}
    for block in line.split(' | ')[1:]:
        leg, _, fields = block.partition(' ')
        if not re.fullmatch('[LR][123]', leg) or (selected and leg != selected):
            continue
        values = dict(re.findall(r'\b(masked|signed_error|pwm_output)=(\S+)', fields))
        if values.get('masked') != '0':
            continue
        try:
            error, pwm = (abs(float(values[k])) for k in ('signed_error', 'pwm_output'))
        except (KeyError, ValueError):
            continue
        if math.isfinite(error) and math.isfinite(pwm):
            samples[leg] = (error, pwm)
    if not samples:
        return None
    error_leg = max(samples, key=lambda leg: samples[leg][0])
    pwm_leg = max(samples, key=lambda leg: samples[leg][1])
    return dict(error_leg=error_leg, degrees=samples[error_leg][0]*(360/COUNTS_PER_TURN),
                pwm_leg=pwm_leg, pwm=samples[pwm_leg][1])


class TripodMonitor:
    def __init__(self):
        self.begin(None)

    def begin(self, rid, selection=None):
        self.selection=selection or {}
        self.rid = rid
        self.active = bool(rid)
        self.phase = '等待步態回報' if rid else '尚無步態紀錄'
        self.ratio = self.target = self.last = None
        self.history = deque(maxlen=6)
        self.bucket = None
        self.reason = self.requested = ''
        self.reverse_count = 0
        self.reverse_last = None
        self.tracking = None
        self.warning = None
        self.pwm_limit = None

    def observe(self, line):
        if not self.active or line.startswith('RSLIP_ACTION_STATUS='):
            return
        warning = 'CYCLE_REVERSE_WARNING ' if 'cycle' in self.selection else 'TRIPOD_REVERSE_WARNING '
        if warning in line:
            fields = dict(re.findall(r'\b(leg|back|ms|ratio|source_seq)=(\S+)', line))
            try:
                leg = fields['leg']
                back, ms, ratio = (float(fields[k]) for k in ('back','ms','ratio'))
                seq = int(fields['source_seq'])
                if not re.fullmatch('[LR][123]', leg) or not all(
                        math.isfinite(v) and v > 0 for v in (back, ms, ratio)):
                    return
            except (KeyError, ValueError):
                return
            last = self.reverse_last
            if not last or (last['leg'], last['seq']) != (leg,seq):
                self.reverse_count += 1
                self.reverse_last = dict(leg=leg, back=back, ms=ms, ratio=ratio, seq=seq)
            return
        if 'TRIPOD SAFETY STOP:' in line:
            self.reason = self.reason or stop_reason(line)
        if 'TRIPOD_POSITION_WARNING ' in line:
            fields = dict(re.findall(r'\b(leg|abs_error)=(\S+)', line))
            try:
                leg, error = fields['leg'], float(fields['abs_error'])
            except (KeyError, ValueError):
                return
            if re.fullmatch('[LR][123]', leg) and math.isfinite(error) and error >= 0:
                self.warning = dict(leg=leg, counts=error)
            return
        if 'Safety limits |' in line:
            for name, text in re.findall(r'\b(target_ratio|max_pwm)=(\S+)', line):
                try:
                    number = float(text)
                except ValueError:
                    continue
                if math.isfinite(number) and number > 0:
                    if name == 'target_ratio':
                        self.target = number
                    else:
                        self.pwm_limit = number
        if 'TRIPOD_TRACE ' not in line and 'TRIPOD_FAULT_FRAME ' not in line:
            return
        fields = dict(re.findall(r'\b(phase|ratio|frame_s)=(\S+)', line.partition(' | ')[0]))
        try:
            ratio, stamp = float(fields['ratio']), float(fields['frame_s'])
            if not math.isfinite(ratio) or not math.isfinite(stamp):
                return
        except (KeyError, ValueError):
            return
        self.phase = PHASE.get(fields.get('phase'), '步態回報')
        self.tracking = frame_summary(line, self.selection.get('leg'))
        self.ratio, self.last = ratio, time.monotonic()
        bucket = int(stamp)
        if self.bucket == bucket and self.history:
            self.history.pop()
        self.history.append(ratio)
        self.bucket = bucket

    def recover_fault_frame(self, root, previous):
        """Older receipts have the raw cause and log directory but no last ratio."""
        from pathlib import Path
        data = previous.get('data') or {}
        reason = previous.get('reason','')
        if not reason.startswith('TRIPOD SAFETY STOP: ') or not data.get('native_log_dir'):
            return
        when = previous.get('updated_at_ns', 0)/1e9
        folder = Path(data['native_log_dir'])
        try:
            if folder.resolve().parent != (root/'logs').resolve():
                return
            files = [p for p in folder.glob('*-rinbo_tripod.log') if abs(p.stat().st_mtime-when)<5]
            if len(files) != 1 or files[0].stat().st_size > 3*1024*1024:
                return
            lines = files[0].read_text(errors='replace').splitlines()
            marker = 'TRIPOD_FAULT_FRAME reason='+reason.split(': ',1)[1]+' observation_s='
            frames = [line for line in lines if line.startswith(marker)
                      and abs(float(line[len(marker):].split()[0])-when)<5]
            if len(frames)==1:
                for line in lines:
                    self.observe(line)
                    if line==frames[0]:
                        break
        except (OSError, ValueError, IndexError):
            return

    def finish(self, status, raw):
        self.active = False
        if self.reason or status in ('failed', 'state_unknown'):
            self.phase = '步態中止' if status != 'state_unknown' else '步態狀態待確認'
            self.reason = self.reason or stop_reason(raw)
        else:
            self.phase = '已停步'
            self.reason = self.requested or '步態程序已結束。'

    def snapshot(self):
        return dict(reverse_last=self.reverse_last, reverse_count=self.reverse_count,
                    tracking=self.tracking, warning=self.warning, pwm_limit=self.pwm_limit,
                    operation_id=self.rid, active=self.active, phase=self.phase, ratio=self.ratio,
                    selection=self.selection, target=(1/self.selection['speed'] if 'cycle' in self.selection else self.target), history=list(self.history), reason=self.reason or self.requested,
                    stale=self.active and self.last is not None and time.monotonic()-self.last > 1.)


def render(data, fallback_target=None, notice=''):
    def fmt(n):
        return '—' if n is None else f'{n:.2f}'
    current = data.get('ratio')
    target = data.get('target')
    if target is None and data.get('active'):
        target = fallback_target
    label = '目前' if data.get('active') and not data.get('stale') and not notice else '最後回報'
    phase = data.get('phase', '等待面板回報')
    selection=data.get('selection') or {}
    file_playback = 'cycle' in selection
    running = phase == PHASE['RUNNING']
    if file_playback and running:
        phase = '依檔案時間播放中'
    elif running and current is not None and target == current and not data.get('stale') and not notice:
        phase = '行走中，已達目標倍率'
    if data.get('stale') and not notice:
        phase += '（回報已超過 1 秒）'
    from .cycle_file import table_label
    title=(table_label(selection['cycle']) if 'cycle' in selection else
           '單腳 T ratio　'+selection['leg'] if 'leg' in selection else 'Tripod　三腳步態')
    lines = [title+'  │  '+phase]
    if data.get('reason'):
        prefix = '停止要求' if data.get('active') and data['reason'] in STOP.values() else '停止原因'
        lines.append(prefix+'　'+data['reason'])
    if data.get('command_lock'):
        lines += ['! '+data['command_lock'], '']
    if file_playback:
        from .cycle_file import PERIOD
        speed = selection['speed']
        lines.append(f'設定播放速度　{speed:g}× 原速　達速後每圈 {PERIOD/speed:.3f} 秒')
        if running and current is not None and current > 0:
            lines.append(f'{label}播放指令　{1/current:.3g}× 原速')
    else:
        lines.append(f'{label} T ratio　{fmt(current)}　　　目標　{fmt(target)}')
    track = data.get('tracking')
    if track:
        cap = data.get('pwm_limit')
        limit = f' / {cap:g}' if cap else ''
        lines.append(f"{label}最大偏差　{track['error_leg']} {track['degrees']:.2f}°　"
                     f"最大 PWM　{track['pwm_leg']} {track['pwm']:.0f}{limit}")
    warning = data.get('warning')
    if warning:
        lines.append(f"⚠ 本場最近位置警告　{warning['leg']} 偏差 {warning['counts']:,.0f} 格")
    if data.get('active') and not notice and not data.get('stale'):
        lines.extend(data.get('directions', ()))
    alert = data.get('reverse_last')
    if alert:
        from .wiring import POSITIONS
        leg = alert['leg']
        speed = (f"播放 {1/alert['ratio']:.3g}×" if file_playback else f"T ratio {alert['ratio']:.2f}")
        lines += [f"⚠ 反向回讀 {data['reverse_count']} 次　最近 {POSITIONS[leg]} {leg}　{speed}",
                  f"指令向前，回讀在 {alert['ms']:.1f} ms 內倒退 {alert['back']:,.0f} 格。此警告不會停機。"]
    if data.get('recording'):
        recording=data['recording']
        lines.append('實驗資料　'+recording['state'])
        if recording['state'] == '已確認關檔' or recording.get('closed'):
            lines.append(transfer(recording['path'], directory=True))
        elif data.get('active'):
            stamp = re.search(r'/(\d{8})_(\d{2})(\d{2})(\d{2})_',recording['path'])
            if stamp:
                lines[-1] += f'　開始 {stamp[2]}:{stamp[3]}:{stamp[4]}'
            else:
                lines.append(recording['path'])
        else:
            lines.append(recording['path'])
            lines.append('等待關檔或取回資料，稍後可輸入 recent 查詢。')
    if data.get('history') and not file_playback:
        lines.append('最近變化　'+' → '.join(fmt(v) for v in data['history']))
    stop = data.get('stop') or {}
    if stop:
        status = stop['status']
        if status in ('completed','already_satisfied'):
            lines.append('停止要求　控制器已確認完成。')
        elif status in ('started','accepted'):
            lines.append('停止要求　控制器正在處理。')
        else:
            lines.append('停止要求　尚未確認完成。'+stop_reason(stop.get('reason','')))
    if notice:
        lines += ['', notice]
    lines += ['', '[s] 停步保留動力　[e] 急停　[x] 停止並關電', '[b] 返回選單，不送停止指令']
    return '\n'.join(lines)


def watch(runtime, target, draw, *, fd=None, interval=.3, directions=None):
    """Keep keyboard input independent of the potentially slow socket reader."""
    import os
    import select
    import sys
    import termios
    import threading

    fd = sys.stdin.fileno() if fd is None else fd
    keys = {'s': 'StopMotion', 'e': 'EmergencyStop', 'x': 'Stop',
            ' ': 'Stop', '\x1b': 'Stop', '\x03': 'Stop', 'q': 'Stop'}
    closed = threading.Event()
    latest = ({}, time.monotonic(), '')
    def refresh():
        nonlocal latest
        while not closed.is_set():
            try:
                reply = runtime.read('TripodStatus')
                if reply.get('exit_code'):
                    raise RuntimeError(reply.get('reason') or '讀取失敗')
                data = reply['data']
                if directions and data.get('active'):
                    data = dict(data,directions=directions())
                latest = (data, time.monotonic(), '')
            except (OSError, RuntimeError, ValueError, KeyError) as exc:
                latest = (latest[0], time.monotonic(), '面板回讀中斷：'+str(exc))
            closed.wait(interval)

    original = termios.tcgetattr(fd)
    mode = termios.tcgetattr(fd)
    mode[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)
    note = ''
    note_until = 0.
    previous = None
    try:
        termios.tcsetattr(fd, termios.TCSANOW, mode)
        threading.Thread(target=refresh, daemon=True).start()
        while True:
            view, received, error = latest
            if time.monotonic()-received > 1:
                error = '面板回報延遲，等待更新。'
            if time.monotonic() >= note_until:
                note = ''
            screen = render(view, target, error)
            if note:
                screen += '\n'+note
            if screen != previous:
                draw(screen)
                previous = screen
            try:
                if not select.select([fd], [], [], interval)[0]:
                    continue
                chars = os.read(fd, 64).decode('ascii', 'ignore').lower()
                if not chars:
                    return
                key = next((k for k in ('e', 'x', ' ', '\x1b', '\x03', 'q', 's') if k in chars), None)
                if key is None:
                    if 'b' in chars or 'g' in chars:
                        return
                    continue
            except KeyboardInterrupt:
                key = 'x'
            try:
                runtime.run_action(keys[key], wait=False, cancellable=False)
                note = TRIPOD_KEY_LABEL[key]+'要求已送達。'
                note_until = time.monotonic()+1.
            except (RuntimeError, OSError, ValueError) as exc:
                note = '停止要求未確認：'+str(exc)
                note_until = math.inf
    finally:
        closed.set()
        termios.tcsetattr(fd, termios.TCSANOW, original)


TRIPOD_KEY_LABEL = {'e':'急停', 's':'正常停步', **dict.fromkeys(('x','q',' ','\x1b','\x03'), '停止並關電')}

"""One live screen for every reading. Its keys can stop the robot, never move it."""
import os
import select
import sys
import threading

from . import encoder_live
from .terminal import ARROWS, SENT, STOP_WORDS, stop_action, stop_keys

TABS = {'1': '編碼器', '2': 'FPGA 位置', '3': '電壓電流', '4': '暫存器', '5': '通訊與 Hall'}
FPGA = {'2': 'legs', '3': 'power', '4': 'raw'}
KEYS = '[s] 停動作，保留動力　[x]／空白／Esc 關電　[e] 急停　[b] 返回'


class StatusReader:
    """Keep stop keys independent of the possibly slow control service."""
    def __init__(self, read, first=''):
        self.text, self.read = first or '讀取中…', read
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.closed.is_set():
            try:
                self.text = self.read()
            except (OSError, RuntimeError, ValueError, KeyError) as exc:
                self.text = '回讀中斷：'+str(exc)
            self.closed.wait(1)

    def close(self):
        self.closed.set()
        self.thread.join(1)  # a late reply must not overwrite the next action's result


def footer(tab):
    bar = '　'.join(f'[{key}] {name}' for key, name in TABS.items())
    extra = {'1': '[z] Δ 歸零\n', '5': ''}.get(tab, '[n] 另存 FPGA 原始資料　[t] 關檔與下載\n')
    return '\n\n'+bar+'\n'+extra+KEYS


def read_key(ask, period):
    """None: nothing pressed. Otherwise (stop action or None, first other key)."""
    if not sys.stdin.isatty():
        word = ask('選項，Enter 返回').strip().lower()
        return STOP_WORDS.get(word), word
    fd = sys.stdin.fileno()
    if not select.select([fd], [], [], period)[0]:
        return None
    chars = os.read(fd, 64).decode(errors='ignore').lower()
    if not chars:
        return None, 'b'
    keys = ARROWS.sub('', chars)  # an arrow key also begins with Esc
    return (stop_action(keys, q=None), keys[0]) if keys else None


def watch(runtime, draw, ask, fpga, tab='1', *, status=None, first='', encoders=None, period=.2):
    """Refresh until b or Enter. Returns the last encoder table, empty if never shown."""
    start, note, sample, window, table = {}, '', None, None, ''
    reader = None
    try:
        with stop_keys:
            while True:
                if tab == '1':
                    encoders = encoders or encoder_live.source(runtime)
                    sample = encoders.poll() or sample
                    if (sample or {}).get('window') != window:
                        window = sample.get('window')
                        if start:
                            start, note = {}, '感測期間改變，Δ 重新起算。'
                    raw = (sample or {}).get('raw') or {}
                    for name, value in raw.items():
                        if start.get(name) is None and value is not None:
                            start[name] = value
                    screen = encoder_live.render(sample, start)
                    table = encoder_live.render(sample, start, color=False)
                elif tab == '5':
                    reader = reader or StatusReader(status, first)
                    screen = reader.text
                else:
                    fpga.start()
                    screen = fpga.report(FPGA[tab])
                draw(screen+footer(tab)+('\n'+note if note else ''))
                pressed = read_key(ask, period)
                if pressed is None:
                    continue
                stop, key = pressed
                if stop:
                    try:
                        runtime.run_action(stop, wait=False, cancellable=False)
                        note = SENT[stop]+'要求已送達。'
                    except (RuntimeError, OSError, ValueError) as exc:
                        note = '停止要求未確認：'+str(exc)
                elif key in ('b', 'q', '', '\n', '\r'):
                    return table
                elif key in TABS:
                    tab, note = key, ''
                elif key == 'z' and tab == '1':
                    start, note = dict(raw), 'Δ 已歸零。'
                elif key in ('n', 't') and tab in FPGA:
                    try:
                        note = fpga.begin() if key == 'n' else fpga.end()
                    except OSError as exc:
                        note = 'FPGA 寫檔失敗：'+str(exc)
    finally:
        if encoders:
            encoders.close()
        if reader:
            reader.close()

"""The operator menu: one method per job. Prompts live in screen, pages in panel_view,
command names in commands and stop-key meanings in terminal."""
from concurrent.futures import ThreadPoolExecutor
import copy
import math
from pathlib import Path
import re
import select
import sys
import termios
import time

from . import live_view, operator_tools, wiring
from .cycle_file import PERIOD, RSLIP, samples, table_label
from .panel_view import (HELP_TOPICS, LABELS, PENDING, STATUS, command_catalog, native_dashboard,
                         native_message, next_hint, panel_footer, policy_text, resolve_command,
                         short_help, suggest_command, topic_help)
from .plan_editor import (choose_preset, edit_limits, edit_network, edit_plan, immediate_plan,
                          manage_legs, motion_library, quick_adjust, quick_power)
from .plans import (LEGS, POSITIONS, atomic_json, default_plan, describe, friendly_error, quick_plan,
                    validate_plan)
from .presentation import dashboard, execution_scope, status_text
from .runtime import DEFAULT_JETSON_IP, DEFAULT_SBRIO_IP, Cancelled
from .screen import ask, choose, clear_panel, draw_page, numeric, say, say_panel, setting_input
from .terminal import SENT, STOP_WORDS, WAIT_HINT, requested_stop, stop_keys

COUNTS = ('counts', '讀值', 'encoders', '編碼器')
RECORD = {'d': 'dual', 'y': True, 'n': False}
PARENT = {'single': 'gait', 'trajectory': 'gait', 'wire_more': 'wire', 'policy_more': 'policy'}
IDLE = '尚未從本終端執行動作。'
R3_TEXT = '''【R3 單軸診斷】只轉右後主腳，會上電。它自己管理通訊，不能和面板同時使用。
1. 先結束其他動作與錄製，輸入 q 關電離開面板。
2. 在 ~/rinbo_ros_ws 執行 ./r3.sh 預覽，再執行 ./r3.sh run。
3. 只重看上次結果，不動機器人：./r3.sh analyze
場次會出現在這裡的場次清單。完整步驟：docs/R3_SWEEP.md'''


def menu(runtime, settings, settings_path, demo=False):
    panel = Menu(runtime, settings, settings_path, demo)
    try:
        return panel.run()
    finally:
        panel.close()


class Menu:
    def __init__(self, runtime, settings, settings_path, demo):
        from .experiment import RecorderMenu
        from .fpga_view import Dashboard
        self.runtime, self.demo = runtime, demo
        self.settings_path = Path(settings_path)
        self.state_dir = self.settings_path.parent
        self.folder = self.state_dir if demo else Path.home()/'rinbo_logs'
        self.shared = getattr(runtime, 'shared_panel', False)
        self.tools = operator_tools.ToolJob()
        self.fpga = Dashboard(self.sbrio_address, self.folder, demo)
        self.recorder = RecorderMenu()
        self.reader = ThreadPoolExecutor(max_workers=1)

        self.site = site = runtime.check()
        # Keep a structurally valid preference even with every leg disabled. A
        # blocked selection remains visible until the operator changes it; never
        # silently switch a previously selected physical leg.
        fallback = default_plan(site['disabled_legs']) if site['enabled_legs'] else default_plan()
        self.plan = settings.get('plan', fallback)
        try:
            validate_plan(self.plan)
        except ValueError:
            say('上次動作格式無法使用，已載入小角度範例；執行前仍需確認。')
            self.plan = fallback
        self.ip = settings.get('ip', DEFAULT_SBRIO_IP)
        self.jetson = settings.get('jetson_ip', DEFAULT_JETSON_IP)
        self.port = settings.get('port', 50051)
        self.saved_target = (self.ip, self.jetson, self.port)

        self.page, self.view, self.track = 'main', None, None
        self.snapshot = None
        self.last_result = IDLE
        self.record_preset = None     # answer already given for the next motion
        self.record_modes = 'dyn'     # answers this motion accepts
        self.last_run = self.workshop_site = self.connection_id = None
        self.workshop = self.executing = False
        self.history = []
        self.wire_directions, self.wire_results = {}, {}
        self.wire_leg = self.wire_pending = self.wire_saved = self.wire_error = None
        self.wire_log = wiring.session_path(self.folder)
        if self.shared:
            runtime.choose_recording = self.choose_recording
            runtime.set_target(self.ip, self.port, self.jetson)

    def close(self):
        self.fpga.close()
        self.recorder.pool.shutdown(wait=False)
        self.reader.shutdown(wait=False)
        self.tools.close()

    # Main loop ---------------------------------------------------------------

    def run(self):
        say('1～7 與前版相同。輸入 h 看步驟。'+WAIT_HINT if self.shared else
            '只用編號即可操作：2 選腳與動作 → 3 執行。9 有常用動作範例。')
        if not self.shared:
            say(f'設備：sbRIO {self.ip}:{self.port} → Jetson {self.jetson}')
        while True:
            self.record_preset = None
            self.refresh()
            following = self.draw()
            self.executing = False
            try:
                if self.shared and following and sys.stdin.isatty():
                    # Leave stdin in canonical mode; an entered command wins over a refresh.
                    if not select.select([sys.stdin], [], [], .35)[0]:
                        continue
                choice = ask('輸入選項' if self.shared else '請選編號').lower()
                if self.shared:
                    choice = self.shared_choice(choice)
                if choice is not None and self.dispatch(choice) == 'exit':
                    return
            except (Cancelled, KeyboardInterrupt) as exc:
                self.require_review()
                self.last_result = str(exc) if isinstance(exc, Cancelled) and str(exc) else '已取消目前操作。'
                say('\n'+self.last_result)
            except (ValueError, RuntimeError, OSError) as exc:
                self.require_review()
                self.last_result = '未完成：'+friendly_error(str(exc))
                say('\n'+self.last_result)
                say(f'詳細日誌：{getattr(self.runtime, "diagnostic_log_path", self.runtime.log_dir)}')

    def require_review(self):
        if self.executing:
            self.workshop = False
            self.last_run = None

    def refresh(self):
        try:
            self.site = self.runtime.site()
            if self.workshop and self.workshop_site != self.site['hash']:
                self.workshop = False
                self.last_result = '現場設定已變更，已回到一般模式；選 m8 可重新開啟現場調機。'
            if self.last_run is not None and self.last_run[1] != self.site['hash']:
                self.last_run = None
        except (ValueError, RuntimeError, OSError) as exc:
            self.site = self.last_run = None
            self.workshop = False
            self.last_result = '腳的名單暫時無法讀取：'+str(exc)
        try:
            if self.page == 'gait' and hasattr(self.runtime, 'connection_status'):
                self.snapshot = self.runtime.connection_status()
            else:
                self.snapshot = self.runtime.panel_status()
            state = self.snapshot or {}
            if self.connection_id:
                done = next((r for r in state.get('operations', []) if r['request_id'] == self.connection_id), None)
                if done and done['status'] not in ('started', 'accepted', 'running'):
                    self.last_result = (done.get('operator_message') or done.get('reason') or
                                        ('通訊未完成，輸入 log 查看原因。' if done['exit_code'] else '通訊已就緒。'))
                    self.connection_id = None
            info = state.get('discovery') or {}
            if info.get('ip'):
                self.runtime.last_discovery = info
                self.ip, self.jetson = info['ip'], info['local_ip']
        except (ValueError, RuntimeError, OSError) as exc:
            self.snapshot = None
            self.last_result = '回讀檢查未完成：'+str(exc)

    def draw(self):
        """Draw the page or the requested detail. True while something on it still changes."""
        state = self.snapshot or {}
        view, self.view = self.view, None
        if self.shared:
            pending = self.wire_pending
            if not (self.site and pending and pending[0] == self.site['hash']):
                pending = None
            draw_page(native_dashboard(self.site, self.snapshot, self.last_result, demo=self.demo, plan=self.plan,
                                       workshop=self.workshop, page=self.page, detail=view is not None,
                                       wire_leg=self.wire_leg, wire_pending=pending, track=self.track))
        else:
            repeat = bool(self.last_run is not None and self.last_run[0] == self.plan and state
                          and state['bridge_count'] == 1 and not state['writers'] and state['sensors_on']
                          and state.get('sensor_valid', state['motor_fresh']) and state['power_fresh'])
            say(dashboard(self.site, self.plan, self.snapshot, self.last_result, repeat, self.demo,
                          target=f'sbRIO {self.ip}:{self.port} → Jetson {self.jetson}', workshop=self.workshop))
        # Keep the requested details nearest the next input prompt instead of
        # immediately scrolling them away behind a newly printed dashboard.
        if view is not None:
            say(self.detail(view))
        if self.page == 'data' and self.recorder.job:
            say(self.recorder.message())
        elif getattr(self.runtime, 'stop_download_notice', '') and view is None:
            say(self.runtime.stop_download_notice)
        self.refresh_tool = view == 'tool-log' and self.tools.running
        if self.shared and view is not None:
            say_panel(panel_footer(detail=True, refresh_tool=self.refresh_tool))
        return bool(self.snapshot and ((state.get('discovery') or {}).get('state') == 'searching'
                                       or self.connection_id or (self.page == 'data' and self.recorder.busy)))

    def detail(self, view):
        kind, value = view if isinstance(view, tuple) else (view, None)
        if kind == 'text':
            return value
        if kind == 'help':
            return short_help()
        if kind == 'all':
            return command_catalog()
        if kind == 'search':
            return command_catalog(value)
        if kind in HELP_TOPICS or kind == 'help-manual':
            return topic_help(kind)
        if kind == 'policy':
            return policy_text(value)
        if kind == 'plan':
            return '【完整逐腳計畫】\n'+describe(self.plan)+'\n只查看；m2 才執行。'
        if kind == 'last':
            return '【本終端最近訊息】\n'+self.last_result
        if kind == 'log':
            lines = [self.operations(), '【本終端最近訊息】\n'+self.last_result]
            if self.tools.tool:
                lines.append('【工具】'+self.tools.report().splitlines()[0]+'　[tool-log] 看輸出')
            return '\n\n'.join([*lines, '[hist] 較早的操作　[d] 通訊與 Hall　[ps] RL 狀態　[last] 只看本終端訊息'])
        if kind == 'history':
            return self.operations(history=True)
        if kind == 'tool-log':
            return self.tools.report()
        if kind == 'tool-group':
            return operator_tools.catalog(value)+'\n輸入 t 編號或工具名即可使用。tool-log 查看結果；tool-stop 結束本終端工具。'
        if kind == 'tools':
            return ('【工具箱】輸入分類或工具名，再按 Enter。\n'
                    '  [record] 錄製與網頁監看     [sensors] 感測器與故障診斷\n'
                    '  [config-tools] 設定與基準   [tool-log] 查看本終端工具輸出\n'
                    '  [tool-stop] 結束本終端工具；停止錄製用 rec-stop。\n'
                    '  模型分析較少用，放在 pmore。\n'
                    '  離開面板會關閉本終端工具。需持續監看，可另開終端執行 ./robot.sh tools monitor。')
        raise ValueError('未知的頁面：'+str(kind))

    def operations(self, history=False):
        try:
            return self.runtime.operation_report(history=history)
        except (ValueError, RuntimeError, OSError) as exc:
            return '本次回讀未完成：'+str(exc)+'；沒有重送動作。'

    def status_page(self, snapshot=None):
        state = snapshot if snapshot is not None else self.runtime.panel_status()
        if state is None:
            return '目前無法取得回讀；選 1 檢查連線。'
        return status_text(state, self.site, self.fpga.session, self.port)+(
            f'\n日誌　{getattr(self.runtime, "diagnostic_log_path", self.runtime.log_dir)}')

    # Stops, recording question and background work ---------------------------------

    def request_stop(self, action):
        self.runtime.run_action(action, wait=False, cancellable=False)

    def ask_recording(self, title, modes='dyn'):
        """The one recording question. Only a listed letter starts; Enter always cancels."""
        text = {'d': '[d] 雙端 Orin＋sbRIO（可查倒轉）', 'y': '[y] 只錄 Orin', 'n': '[n] 不錄'}
        answer = ask(title+'\n'+'　'.join(text[key] for key in modes)+
                     '\n[Enter] 取消　[s] 停動作　[x] 關電　[e] 急停\n選擇').lower()
        if answer in STOP_WORDS:
            self.request_stop(STOP_WORDS[answer])
            raise Cancelled('已送出'+SENT[STOP_WORDS[answer]]+'要求，沒有開始新動作。')
        if answer not in modes or len(answer) != 1:
            raise Cancelled('已取消，沒有開始動作。')
        return RECORD[answer]

    def choose_recording(self, action):
        if self.record_preset is not None:
            return self.record_preset
        if not sys.stdin.isatty():
            return False
        fd = stop_keys.fd
        if fd is not None:
            single_key = termios.tcgetattr(fd)
            termios.tcsetattr(fd, termios.TCSANOW, stop_keys.saved)
        try:
            return self.ask_recording('這次'+LABELS.get(action, action)+'要錄資料嗎？選了就開始。', self.record_modes)
        finally:
            if fd is not None:
                termios.tcsetattr(fd, termios.TCSANOW, single_key)

    def while_reading(self, task, *args):
        """Run slow file reading aside so the stop keys keep working."""
        say('讀取錄製檔…　'+WAIT_HINT)
        job = self.reader.submit(task, *args)
        with stop_keys:
            while not job.done():
                stop = requested_stop(self.runtime.cancel)
                if stop:
                    self.request_stop(stop)
                    raise Cancelled('已送出'+SENT[stop]+'要求，已停止讀取。')
                time.sleep(.05)
        return job.result()

    def sbrio_address(self):
        response = self.runtime.read('DiagnosticStatus')
        if response.get('exit_code') and 'DiagnosticStatus' not in getattr(self.runtime, 'panel_capabilities', ()):
            # A v7.5 owner already supplied a verified target in the menu snapshot.
            info = getattr(self.runtime, 'last_discovery', {})
        else:
            info = (response.get('data') or {}).get('discovery') or {}
        if not info.get('ip') or info.get('state') not in ('ready', 'identified'):
            raise RuntimeError(info.get('message', '等待已驗證的 sbRIO 位址'))
        return info['ip']

    # Saved plan ------------------------------------------------------------------

    def save_preferences(self, candidate=None, target=None):
        ip, jetson, port = target or self.saved_target
        try:
            atomic_json(self.settings_path, dict(ip=ip, jetson_ip=jetson, port=port,
                                                 plan=self.plan if candidate is None else candidate))
            self.saved_target = (ip, jetson, port)
        except OSError as exc:
            raise RuntimeError('設定無法儲存，這次動作／網路修改未套用，原設定保留。'
                               f'請檢查 {self.settings_path}：{exc}') from exc

    def apply_plan(self, candidate):
        self.save_preferences(candidate)
        if candidate != self.plan:
            self.history.append(copy.deepcopy(self.plan))
            del self.history[:-20]
        self.plan = copy.deepcopy(candidate)
        self.last_run = None
        if self.shared:
            self.page = 'manual'

    # Words of the shared panel. Each step returns the choice to pass on, or None once handled. ---

    def shared_choice(self, choice):
        for step in (self.navigate, self.page_keys, self.data_command, self.gait_command,
                     self.reading_command, self.wire_command, self.plan_command, self.tool_command):
            choice = step(choice)
            if choice is None:
                return None
        choice = resolve_command(choice)
        if choice in ('main', 'm', 'p', 'a', 'pmore', 'gait', 'more'):
            self.page = {'m': 'manual', 'p': 'policy', 'a': 'settings', 'pmore': 'policy_more'}.get(choice, choice)
            return None
        if choice in ('all', 'last', 'help-manual') or choice in HELP_TOPICS:
            self.view = choice
            return None
        return choice

    def navigate(self, choice):
        if choice in ('up', '回', '返回'):
            self.page = PARENT.get(self.page, 'main')
        elif choice in ('u', 'single', '單腳倍率'):
            self.page = 'single'
        elif choice in ('y', '軌跡'):
            self.page, self.track = 'trajectory', None
        elif choice in ('i', 'data', '資料'):
            self.page = 'data'
        elif choice in ('w', 'wire', '接線'):
            if choice != 'w' or self.page != 'wire_more':
                self.wire_leg = self.wire_pending = None
            self.page = 'wire'
        elif choice.startswith(('/', '／')):
            self.view = ('search', choice[1:].strip())
        elif choice == 'plan':
            self.view = 'plan'
        else:
            return choice

    def page_keys(self, choice):
        """Short keys that only exist on one page. Digits never start a motion here."""
        if self.page == 'single':
            if choice.upper() in LEGS:
                return 'single '+choice.upper()
            if choice.isdecimal() and choice != '0':
                raise ValueError('請選腳名，例如 L2。整機操作請輸入 g。')
        elif self.page == 'trajectory':
            if choice in ('1', '2'):
                self.track = {'1': 'mixed606', '2': RSLIP}[choice]
                self.last_result = '已選 '+table_label(self.track)+'，還沒有啟動。'
                return None
            if choice.replace('.', '', 1).isdecimal() and choice != '0':
                raise ValueError('這一頁的數字只選檔案。播放請加 run，例如 run 0.1；整機操作請輸入 g。')
            words = choice.split()
            if choice in ('v', 'preview') or words[:1] == ['run']:
                if not self.track:
                    raise ValueError('先選 1 或 2 決定檔案，選檔不會啟動馬達。')
                command = 'ref' if self.track == RSLIP else 'track'
                return command if words[0] != 'run' else ' '.join([command, *(words[1:] or ['0.1'])])
        elif self.page == 'data':
            if re.fullmatch(r'sd(?:[+-]|t?[1-6])?', choice):
                if self.demo:
                    self.last_result = '【演練】不會連線或讀寫 SD 卡。'
                else:
                    self.recorder.driver(self.ip, choice, self.folder)
                return None
            return {'v': 'fpga', 'l': 'link', 'n': 'rec-start', 'c': 'rec-status', 't': 'rec-stop'}.get(choice, choice)
        return choice

    def data_command(self, choice):
        if choice in ('r', 'recent', '最近錄製'):
            self.page = 'data'
            return self.recordings()
        if choice in ('t1', 't2', 't3', 't4'):
            choice = operator_tools.BY_KEY[choice].key
        choice = 'rec-export' if choice == 'z' else choice
        if choice in ('rec-start', 'rec-stop', 'rec-status', 'rec-export'):
            self.page = 'data'
            action = choice[4:]
            name = ask('實驗名稱', 'experiment') if action == 'start' else None
            if self.demo:
                self.last_result = f'【演練】{choice}　{name or ""}'
            else:
                self.recorder.launch(action, name)
        elif choice in ('fpga-start', 'fpga-stop'):
            self.page = 'data'
            self.last_result = self.fpga.begin() if choice == 'fpga-start' else self.fpga.end()
        elif choice == 'sd':
            self.page = 'data'
            return self.page_keys(choice)
        elif choice in ('legcheck', '健檢'):
            if self.demo:
                self.last_result = '【演練】健檢會讀最近一場雙端錄製，列出各腳有沒有倒轉。'
            else:
                from .legcheck import report
                self.last_result = self.while_reading(report, self.folder, self.state_dir)
            self.view = 'last'
        elif choice == 'r3':
            self.view = ('text', R3_TEXT)
        elif choice == 'hall-turn':
            self.hall_turn()
        else:
            return choice

    def recordings(self):
        from .legcheck import report_for
        from .recording_history import browse
        def check(run):
            return self.while_reading(report_for, run)
        def fetch(run):
            if self.demo:
                return '【演練】不會連線取回資料。'
            from .driver_recording import fetch_for_run
            self.recorder.background(fetch_for_run, self.ip, run.folder)
            return '背景取回中，可以離開這裡。按 r 更新。'
        return browse(self.folder, self.state_dir, ask, draw_page, check=check, fetch=fetch,
                      progress=self.recorder.message)

    def hall_turn(self):
        if self.demo:
            self.last_result = '【演練】六腳量一圈會轉動，只接受雙端錄製。'
            return
        say('六腳架空量測｜ABAD 回位，主腳同時尋找兩次 Hall，停穩後清零，完成後自動關電。')
        say('先完成通訊與開啟動力。這項量測一定要雙端錄製。'+WAIT_HINT)
        self.record_modes = 'd'
        try:
            with stop_keys:
                result = self.runtime.run_action('Calibration', data={'measure': 'hall-turn'})
        finally:
            self.record_modes = 'dyn'
        if result['status'] == 'completed':
            self.runtime.run_action('Stop', cancellable=False)
            self.last_result = '六腳 Hall 量測完成，已關電。輸入 r 看場次清單。'

    def gait_command(self, choice):
        if choice in ('ready', '準備', '一鍵準備'):
            self.page = 'gait'
            self.last_run = None
            self.workshop = False
            self.last_result = self.prepare_robot()
            if self.last_result.startswith('未完成'):
                self.view = 'last'
            return None
        quick = re.fullmatch(r'(3|4|5|cali|stand|tripod)\s+([dyn])', choice)
        if quick and not (quick[1].isdecimal() and self.page.startswith(('wire', 'single', 'trajectory'))):
            # Same action as the bare key; only the recording question is answered up front.
            self.record_preset = RECORD[quick[2]]
            return quick[1]
        if choice in ('live', '步態監看'):
            self.page = 'gait'
            self.show_tripod()
            return None
        if choice == 'align':
            from .cycle_file import align
            self.last_result = align(self.state_dir, self.runtime.site(), ask, say)
            self.view = 'last'
            return None
        if choice in ('tr', '設倍率'):
            value = ask('輸入 Tripod 或單腳測試要維持的 T ratio，例如 2；Enter 返回')
            if not value or value.lower() == 'q':
                return None
            choice = value.lower() if value.lower() in STOP_WORDS else 'ratio '+value
        words = choice.split()
        if words and words[0] in ('ratio', '倍率'):
            return self.set_ratio(words)
        if choice in ('preview', '軌跡預覽', 'track', 'track-cad', 'ref'):
            return self.preview(RSLIP if choice == 'ref' else 'mixed606', 'track' if 'track' not in choice and choice != 'ref' else choice)
        if words and words[0] in ('single', 'track', 'track-cad', 'ref'):
            return self.start_selected(words)
        return choice

    def set_ratio(self, words):
        params = (self.site or {}).get('parameters', {}).get('rinbo_tripod_rslip', {})
        if len(words) == 1:
            self.last_result = f'目標 T ratio 為 {params.get("target_ratio","未知")}。輸入 ratio 2 可修改。'
        elif len(words) == 2:
            value = float(words[1])
            if not 0 < value <= params['start_ratio']:
                raise ValueError(f'目標倍率必須大於 0 且不超過起步倍率 {params["start_ratio"]:g}。')
            self.runtime.run_action('SetTripodRatio', data={'target_ratio': value}, cancellable=False)
            self.last_result = f'已儲存。下次 Tripod 或單腳測試會降到 T ratio {value:g}，然後保持。'
        else:
            raise ValueError('請輸入 ratio 加上一個數字，例如 ratio 2。')
        if self.page not in ('single', 'settings'):
            self.page = 'gait'

    def preview(self, table, command):
        rows = samples(table)
        angles = [f'{leg} {math.degrees(rows[0][i+1]):+.2f}°' for i, leg in enumerate(LEGS)]
        play = 'run 0.1' if self.page == 'trajectory' else command+' 0.1'
        self.last_result = (f'{table_label(table)}　{len(rows)} 筆／週期 {PERIOD:.6f} 秒\n相對 Standing 的起始角度\n'
                            +'　'.join(angles[:3])+'\n'+'　'.join(angles[3:])+f'\n只是預覽，沒有啟動。要播放就輸入 {play}，數字是速度倍率。')
        self.view = 'last'

    def start_selected(self, words):
        """Single leg or file playback; both run through the native Tripod program."""
        if len(words) != 2:
            raise ValueError('輸入 single L2、track 0.1 或 ref 0.1')
        if words[0] == 'single':
            leg = words[1].upper()
            if leg not in LEGS:
                raise ValueError('請選腳名，例如 single L2。')
            if self.site and leg in self.site.get('disabled_legs', []):
                raise ValueError(f'{leg} 已屏蔽，請選其他腳。')
            selection = dict(leg=leg)
            note = f'本次單腳測試　{POSITIONS[leg]} {leg}，其他五個主馬達停用。'
        else:
            speed = float(words[1])
            if not 0 < speed <= 1:
                raise ValueError('速度倍率須大於 0 且最多 1')
            table = {'ref': RSLIP, 'track': 'mixed606', 'track-cad': 'mixed606-cad'}[words[0]]
            if table == 'mixed606-cad' and not self.demo:
                from .cycle_file import alignment
                alignment(self.state_dir, self.runtime.site())
            selection = dict(cycle=table, speed=speed)
            reference = '實測 CAD 零位' if table == 'mixed606-cad' else 'Tripod 站姿為零度'
            note = f'本次檔案追蹤　{table_label(table)}，{reference}，速率 {speed:g} 倍。'
        if not self.demo and 'DiagnosticStatus' not in self.runtime.panel_capabilities:
            raise RuntimeError('新增步態需要常駐面板 v7.6，請在設備停妥後載入新版。')
        say(note)
        self.record_modes = 'dy' if selection.get('cycle') == RSLIP else 'dyn'
        try:
            self.runtime.run_action('Tripod', data=selection, wait=False)
        finally:
            self.record_modes = 'dyn'
        self.page = 'gait'
        self.show_tripod()

    def show_tripod(self):
        from .tripod_monitor import render, watch
        target = ((self.site or {}).get('parameters') or {}).get('rinbo_tripod_rslip', {}).get('target_ratio')
        if sys.stdin.isatty():
            self.fpga.start()
            watch(self.runtime, target, draw_page, directions=self.fpga.directions)
            self.last_result = '已回到整機選單。輸入 live 可再看步態。'
        else:
            say_panel(render(self.runtime.read('TripodStatus')['data'], target))

    def reading_command(self, choice):
        """counts, fpga, d and link are tabs of one screen."""
        tab = ('1' if choice in COUNTS else '2' if choice in ('fpga', 'encoder-view') else
               '5' if choice in ('d', 'status', 'link') else None)
        if tab is None:
            return choice
        state = self.snapshot or {}
        if tab == '1' and not state.get('sensors_on') and state.get('relay_on') is False:
            try:
                with stop_keys:
                    self.runtime.wiring_action('WireSense')
            except (ValueError, RuntimeError, OSError) as exc:
                say('感測器未能開電：'+str(exc))
        table = live_view.watch(self.runtime, draw_page, ask, self.fpga, tab, status=self.status_page,
                                first=self.status_page(self.snapshot or {}))
        if table:
            self.last_result = table

    def wire_command(self, choice):
        words = choice.split()
        if len(words) == 2 and words[0] in ('j', 'k'):
            choice = ('試 ' if words[0] == 'j' else 'abad ')+words[1]
        if choice in wiring.GUIDED:
            self.guided_wiring()
            return None
        if self.page.startswith('wire'):
            if choice in ('其他', 'v') and self.wire_leg:
                self.page = 'wire_more'
                return None
            if choice.upper() in LEGS or choice in ('1', '2', '3', '4', '5', '6'):
                self.wire_leg = wiring.single_leg(choice, {'disabled_legs': []})
                self.wire_pending = None
                self.page = 'wire'
                return None
            if choice.isdecimal() and choice != '0':
                raise ValueError('選腳請填 1～6；整機操作請輸入 g。')
            if choice in ('ok', '相符', 'bad', '異常') or choice.startswith(('看到 ', 'saw ')):
                before = dict(self.wire_results)
                try:
                    self.last_result = wiring.observation(choice, self.wire_pending, self.runtime.site()['hash'],
                                                          self.wire_results)
                finally:
                    self.save_wiring(before)
                if self.wire_error:
                    self.last_result += '\n'+self.wire_error
                self.wire_pending = None
                return None
            if self.wire_leg and choice in ('+', '調', 'delta'):
                main_axis = choice == '+'
                clear_panel()
                say(f'接線快測  /  {POSITIONS[self.wire_leg]} {self.wire_leg}')
                value = ask(f'{self.wire_leg} '+('主腳相對角度（±3～90°）' if main_axis else '側擺相對刻度（±3～200）')
                            +'，輸入後試動，Enter 返回')
                if value.lower() in ('', 'q'):
                    return None
                choice = ('試 ' if main_axis else 'abad ')+self.wire_leg+' '+value
            choice = wiring.shortcut(choice, self.wire_leg)
        if choice in ('j', 'k'):
            raise ValueError(f'請加腳名，例如 {choice} L2；或輸入 w 先選腳。')
        if choice.partition(' ')[0] in wiring.COMMANDS:
            self.wire_trial(choice)
            return None
        if choice:
            self.wire_pending = None
        return choice

    def wire_trial(self, choice):
        self.executing, self.workshop, self.page = True, False, 'wire'
        self.last_run = self.wire_pending = None
        before = dict(self.wire_results)
        try:
            self.last_result, self.wire_pending = wiring.operate(
                choice, self.runtime, ask, say, stop_keys, self.wire_directions, self.wire_results)
        finally:
            self.save_wiring(before)
        if choice.lower().split()[0] in ('接線結果', 'wire-status'):
            self.last_result += self.wiring_file() or '\n尚無結果，存檔會在第一筆結果後自動建立。'
        elif self.wire_error and self.wire_results != before:
            self.last_result += '\n'+self.wire_error
        if self.wire_pending:
            self.wire_leg = self.wire_pending[1].lstrip('s').upper()
        else:
            self.view = 'last'

    def guided_wiring(self):
        self.page, self.wire_pending = 'wire', None
        if not (self.snapshot and self.snapshot.get('motor_fresh') and self.snapshot.get('power_fresh')):
            raise ValueError('通訊未就緒：先輸入 connect 建立通訊，再輸入 wire-all。')
        self.executing, self.workshop, self.last_run = True, False, None
        clear_panel()
        say('全部接線引導　依序 L1 L2 L3 R1 R2 R3，每個關節先主腳 +5°、再側擺 +20 刻度。\n'
            '每次試動前都要按 Enter；動作中和提示時 s 停動作、x 關電、e 急停。')
        self.last_result = wiring.guided(self.runtime, ask, say, stop_keys, self.wire_directions,
                                         self.wire_results, self.save_wiring)+self.wiring_file()
        self.view = 'last'

    def wiring_file(self):
        return '\n'+self.wire_error if self.wire_error else f'\n已自動存檔：{self.wire_saved}' if self.wire_saved else ''

    def save_wiring(self, before):
        # Never let a failed report write crash the panel or stop handling.
        if self.wire_results == before:
            return
        try:
            self.wire_saved = wiring.save_results(self.wire_log, self.wire_results, self.runtime.site()['hash'])
            self.wire_error = None
        except Exception as exc:
            self.wire_error = f'注意：接線紀錄未能自動存檔（{exc}）；停止鍵與面板操作不受影響。'
            say(self.wire_error)

    def plan_command(self, choice):
        """Run something once without touching the saved plan."""
        if choice in ('do', 'fav') or choice.startswith(('go ', 'do ')):
            plan = immediate_plan(choice, self.plan, self.runtime.site(), self.settings_path.with_name('motions.json'))
            if plan is not None:
                self.run_plan(plan)
            return None
        return choice

    def tool_command(self, choice):
        if choice == '' and self.refresh_tool:
            self.view = 'tool-log'
        elif choice in ('tools', '工具', '工具箱'):
            self.view = 'tools'
        elif choice == 'tool-log':
            self.view = 'tool-log'
        elif choice in operator_tools.GROUPS:
            self.view = ('tool-group', operator_tools.GROUPS[choice])
        elif choice == 'tool-stop':
            self.last_result = self.tools.stop()
        elif choice == 'c4' or choice in operator_tools.BY_KEY:
            tool = operator_tools.BY_KEY['baseline' if choice == 'c4' else choice]
            defaults = {'--master-addr': f'{self.ip}:{self.port}', '--local-ip': self.jetson}
            if tool.key == 'health':
                defaults['--duration'] = '60'
            values = [setting_input(label+'（q 取消）', defaults.get(flag)) for flag, label in tool.fields]
            self.last_result = self.tools.start(tool, values, self.demo)
            self.view = 'last' if self.demo else 'tool-log'
        else:
            return choice

    # Actions ---------------------------------------------------------------------

    def prepare_robot(self):
        """One typed consent, then the same native actions as 1, 2, 3, 4.

        Native admission still decides every step. The first step that does not
        report its own success ends the sequence; nothing is ever retried.
        """
        runtime = self.runtime
        state = runtime.panel_status() or {}
        if state.get('emergency_latched') or state.get('stop_blocked'):
            raise ValueError(next_hint(state))
        epoch = state.get('controller_epoch')
        latest = next((r for r in state.get('operations') or [] if r.get('controller_epoch') == epoch), {})
        if latest.get('action') in ('Tripod', 'RLStart') and latest.get('status') in (*PENDING, 'ready', 'holding'):
            raise ValueError('步態或 RL 還在執行。先輸入 s 停妥，再輸入 ready。')
        clear_panel()
        say('【一鍵準備】通訊 → 動力 → 校正 → 站立，依序做完。\n'
            '校正與站立時，六隻腳會自己轉動。開始前請確認：\n'
            '  機身已架空固定，手和線都離開腳，有人守著急停。\n'
            '任何一步沒成功就停在那一步，不會自動重試。\n'+WAIT_HINT+'\n')
        preset = self.ask_recording('要錄資料嗎？選了就開始。')

        def stop(action):
            runtime.run_action(action, cancellable=False)
            raise Cancelled('已完成'+SENT[action]+'，後面的步驟沒有執行。')

        def settle(sensors):
            # Watch the stop keys between steps too, and never start a motion on stale
            # readback. Encoder values are only valid once PowerOn has fed the sensors.
            deadline = time.monotonic()+5
            good = 0
            while good < 3:
                pressed = requested_stop(runtime.cancel)
                if pressed:
                    stop(pressed)
                now = runtime.panel_status() or {}
                good = good+1 if (now.get('motor_fresh') and now.get('power_fresh') and
                                  (not sensors or now.get('sensor_valid', True))) else 0
                if good < 3 and time.monotonic() >= deadline:
                    raise RuntimeError('等不到穩定的感測回讀，這一步沒有開始。')
                time.sleep(.2)

        def run(action, *accepted):
            reply = runtime.run_action(action)
            if reply.get('status') not in accepted:
                raise RuntimeError(STATUS.get(reply.get('status'), str(reply.get('status'))))

        steps = (('建立通訊', lambda: runtime.ensure_connected(self.ip, self.port, self.jetson)),
                 ('開啟動力', lambda: run('PowerOn', 'completed', 'already_satisfied')),
                 ('校正', lambda: run('Calibration', 'completed', 'already_satisfied')),
                 ('站立', lambda: run('Standing', 'holding', 'already_satisfied')))
        self.record_preset = preset
        try:
            with stop_keys:
                for index, (name, action) in enumerate(steps, 1):
                    say(f'\n【{index}／4 {name}】')
                    try:
                        if index > 1:
                            settle(sensors=index > 2)
                        action()
                    except Cancelled:
                        raise
                    except (ValueError, RuntimeError, OSError) as exc:
                        return (f'未完成：停在第 {index} 步「{name}」。{friendly_error(str(exc))}\n'
                                '後面的步驟沒有執行，也沒有自動重試。log 看原因，x 關電。')
        except (KeyboardInterrupt, SystemExit):
            # run_action already stops its own action; this covers the gap between steps.
            runtime.run_action('Stop', cancellable=False)
            raise
        finally:
            self.record_preset = None
        return '一鍵準備完成，站立保持中。5 Tripod，s 停動作，x 關電。'

    def run_plan(self, once=None):
        """Review, then execute the saved plan, or a one-off plan that is never saved."""
        self.executing = True
        site = self.runtime.site()
        if self.workshop and self.workshop_site != site['hash']:
            self.workshop = False
            self.last_run = None
            say('現場設定已變更，這次先回到一般模式確認。')
        plan = self.plan if once is None else once
        path = self.runtime.save_plan(plan, site)
        say('\n【1／5 連線】確認 sbRIO、Bridge 與新回讀；尚未上電。')
        with stop_keys:
            self.runtime.ensure_connected(self.ip, self.port, self.jetson)
        calibrate = self.runtime.needs_calibration(path)
        reason = self.runtime.calibration_reason
        repeat = not calibrate and (once is not None or self.last_run == (plan, site['hash']))
        say('\n即將執行：\n'+describe(plan))
        if self.shared:
            say('校正：'+reason)
        elif self.workshop:
            say('校正：'+('只校正 '+' '.join(plan['legs']) if calibrate else '沿用所選腳的有效校正')+'。'+reason)
        else:
            say(execution_scope(plan, site, calibrate, reason))
        say('程式將開啟馬達電源。完成後關閉馬達電源、保留感測器供電。')
        if not repeat and not self.workshop:
            say('確認機身已固定、腳可自由轉動。')
            if ask('輸入 1 開始執行；直接 Enter 取消（也接受 y／開始）') not in ('1', '開始', 'y', 'Y'):
                say('已取消，沒有執行上電／校正／動作。')
                self.last_result = '已取消執行，沒有開始動作。'
                return
        self.last_run = None
        if self.workshop:
            say('現場調機：已按 m2 開始，本次不再詢問確認。')
        say(WAIT_HINT)
        with stop_keys:
            self.runtime.execute(path, site['hash'], calibrate)
        if once is None:
            self.last_run = (copy.deepcopy(plan), site['hash'])
            self.last_result = '動作完成，馬達電源已關閉。相同設定可選 m2 重做。'
        else:
            self.last_result = '本次動作已完成，馬達電源已關閉。'
        say(self.last_result)

    def leave(self):
        """q and 0 cut robot power: confirm so a stray key never drops power mid-run."""
        if not self.shared:
            return 'exit'
        answer = ask('確定要關電並離開？輸入 y 確認，其他鍵取消（只離開不關電請用 b）').lower()
        if answer in ('y', 'yes', '是'):
            self.runtime.safe_off()
            return 'exit'
        if answer in STOP_WORDS:  # still acts at once instead of being swallowed
            return self.dispatch(resolve_command(answer))
        self.last_result = '已取消離開，未關電。只離開不關電請用 b。'

    def connect(self):
        if self.shared and not self.demo and sys.stdin.isatty():
            reply = self.runtime.run_action('Communications', wait=False)
            self.connection_id = reply['request_id'] if reply['status'] == 'started' else None
            self.last_result = ('正在建立通訊；可繼續使用選單，e 急停。' if self.connection_id else
                                reply.get('operator_message') or reply.get('reason') or '通訊已就緒。')
            return
        say('\n第 1 步｜自動整理並檢查連線。會先正常停止可辨識的舊動作、整理過期紀錄；不會上電或啟動新動作。')
        with stop_keys:
            say(status_text(self.runtime.reconnect(self.ip, self.port, self.jetson)))
        say('通訊完成。w 動一隻腳，g 操作整機。' if self.shared else
            '連線檢查完成。接下來選 m1 設定動作；設定已確認就選 m2。')
        self.last_result = '連線檢查完成，已收到腳位置與電源資料。'

    def power_off(self):
        self.last_run = None
        self.workshop = False
        okay = self.runtime.safe_off()
        response = getattr(self.runtime, 'last_response', None) or {}
        if self.shared and (response.get('data') or {}).get('completion_scope') == 'native_session_closed':
            self.last_result = '本工作階段早已結束；目前未連線，沒有新的硬體供電回讀。'
        else:
            self.last_result = '全部關電與收尾已確認。' if okay else '未確認關電成功，請查看原生原因。'

    def native(self, action):
        if action == 'Tripod' and sys.stdin.isatty():
            self.page = 'gait'
            self.runtime.run_action(action, wait=False)
            self.show_tripod()
            return
        stopping = action in ('StopMotion', 'EmergencyStop')
        if not stopping and action != 'ResetEmergency':
            say(WAIT_HINT)
        with stop_keys:
            reply = self.runtime.run_action(action, cancellable=not stopping)
        self.last_result = ({'ready': 'RL 接管就緒；按 7 送前進命令，s 停止。',
                             'running': '動作已啟動；log 查看進度，s 正常停止。',
                             'holding': '站立就緒；5 Tripod 或 6 Policy 接管，s 停止。'}.get(reply['status'])
                            or native_message(reply.get('operator_message') or '') or reply.get('reason')
                            or f"{LABELS[action]}：{STATUS.get(reply['status'], reply['status'])}")
        if stopping or action == 'ResetEmergency':
            self.last_run = None
            self.workshop = False

    def dispatch(self, choice):
        """Private action IDs from resolve_command. Returns 'exit' to leave the menu."""
        if choice in ('0', 'q'):
            return self.leave()
        if choice == 'b' and self.shared:
            say('已離開面板。原生實驗錄製可繼續；本終端的 FPGA 錄製已收尾。')
            return 'exit'
        if choice == '':
            return None
        actions = {'1': self.connect, '2': self.edit_motion, '3': self.run_plan, 'go': self.run_plan,
                   '4': self.power_off, '5': self.show_status, '6': self.network, '7': self.limits,
                   '8': self.legs, '9': self.preset, '10': self.library, '11': self.adjust, '12': self.undo,
                   '13': self.power_limit, '14': self.site_mode, '15': self.native_limits, 'r': self.starter}
        if choice in actions:
            return actions[choice]()
        if choice == 'h':
            self.view = 'help'
            return None
        if self.shared:
            native = {'16': 'PowerOn', '17': 'Calibration', '18': 'Standing', '19': 'Tripod',
                      '20': 'StopMotion', '21': 'EmergencyStop', '22': 'ResetEmergency',
                      '28': 'RLStart', '30': 'RLNormalStop'}
            shared = {'23': self.policy_check, '24': self.policy_status, '25': self.show_log,
                      '26': self.show_history, '27': self.measure, '29': self.forward, 'models': self.models}
            if choice in native:
                return self.native(native[choice])
            if choice in shared:
                return shared[choice]()
        self.quick_edit(choice)

    def show_status(self):
        self.view = ('text', self.status_page(self.snapshot or {}))

    def show_log(self):
        self.view = 'log'

    def show_history(self):
        self.view = 'history'

    def edit_motion(self):
        self.apply_plan(edit_plan(self.plan, self.runtime.site()))
        say('動作已儲存，尚未執行。\n'+describe(self.plan))
        self.last_result = '動作設定完成，尚未執行。選 m2 執行。'

    def preset(self):
        self.apply_plan(choose_preset(self.plan, self.runtime.site()))
        self.last_result = '常用動作已套用，尚未執行。選 m2 執行。'

    def library(self):
        updated = motion_library(self.settings_path.with_name('motions.json'), self.plan, self.runtime.site())
        if updated is None:
            self.last_result = '已返回，目前動作保留。'
            return
        self.apply_plan(updated)
        self.last_result = '已載入收藏動作，尚未執行。請查看本次動作，選 m2 執行。'

    def adjust(self):
        self.apply_plan(quick_adjust(self.plan, self.runtime.site()))
        self.last_result = '快速調整已儲存。選 m2 才執行；選 m6 可復原設定。'

    def undo(self):
        if not self.history:
            self.last_result = '沒有更早的動作設定。本次開啟後的修改，最多可復原 20 次。'
            return
        restored = copy.deepcopy(self.history[-1])
        self.save_preferences(restored)
        self.plan = restored
        self.history.pop()
        self.last_run = None
        self.last_result = '已復原上一份動作設定；實體位置、屏蔽名單與電源沒有改變。選 m2 才執行。'

    def power_limit(self):
        self.apply_plan(quick_power(self.plan, self.runtime.site()))
        self.last_result = f'出力上限已設為 {self.plan["max_pwm"]:g}。速度與時間保留；按 m2 執行。'

    def limits(self):
        page = self.page
        self.apply_plan(edit_limits(self.plan, self.runtime.site()))
        self.page = page if page == 'settings' else self.page
        self.last_result = '出力、加速度與速度上限已儲存，尚未執行。'

    def starter(self):
        site = self.runtime.site()
        updated = default_plan(site['disabled_legs'])
        validate_plan(updated, site['disabled_legs'])
        self.apply_plan(updated)
        say('已套用入門範例，只改設定，沒有執行動作。\n'+describe(self.plan))
        self.last_result = '已套用入門範例，尚未執行。原本的計畫可用 m6 復原。'

    def quick_edit(self, choice):
        try:
            updated = quick_plan(choice, self.plan, self.runtime.site()['disabled_legs'])
        except ValueError as exc:
            # Unknown word: suggest only; the operator must type it themselves.
            hint = self.shared and str(exc).startswith('請選選單項目') and suggest_command(
                choice, (*operator_tools.BY_KEY, *operator_tools.GROUPS, *HELP_TOPICS),
                self.page.startswith('wire'))
            if hint:
                raise ValueError(hint) from exc
            raise
        self.apply_plan(updated)
        self.last_result = '只改了計畫，沒有動。m2 執行整份計畫；要馬上小轉請用 jog，例如 jog L2 +5。'
        say(self.last_result)

    def legs(self):
        self.workshop = False
        self.last_result = manage_legs(self.runtime)
        # Mask changes are committed separately by the native tool.
        # A preference-write failure must not claim to undo that mask.
        try:
            self.save_preferences()
        except RuntimeError as exc:
            say('屏蔽名單以畫面重新讀取的結果為準；操作偏好另存失敗。'+str(exc))

    def native_limits(self):
        from .motion_limits import edit_motion_limits
        edit_motion_limits(self.runtime, ask, say, numeric)
        self.last_run = None
        self.workshop = False
        self.last_result = '到位／追蹤限制已查看；下次啟動使用儲存的設定。'

    def site_mode(self):
        say('\n現場調機模式｜適合你在機器人旁連續調整與試動。')
        say('開啟後：按 m2 就開始，可能上電並校正所選腳；改參數或換腳後也不再多問一次。')
        say('改設定本身不會動。關電、執行失敗、修改現場設定或重開會回到一般模式。')
        value = choose('1 開啟現場調機　2 一般模式　0 返回', ('1', '2', '0'))
        if value == '0':
            return
        self.workshop_site = self.runtime.site()['hash'] if value == '1' else None
        self.workshop = value == '1'
        self.last_result = ('現場調機已開啟：確認設定後，按 m2 直接開始。' if self.workshop else
                            '已回到一般模式：新動作會先詢問確認。')

    def network(self):
        say('面板平常會自動辨認 sbRIO。這裡是找不到時才用的候選位址，找到後以實際位址為準。')
        current = (self.ip, self.jetson, self.port)
        target = edit_network(*current, self.demo, lookup=lambda: self.runtime.panel_status().get('discovery', {}))
        self.save_preferences(target=target)
        if target != current:
            self.last_run = None
            self.workshop = False
        self.ip, self.jetson, self.port = target
        if self.shared:
            self.runtime.set_target(self.ip, self.port, self.jetson)
        self.last_result = f'候選位址已儲存：sbRIO {self.ip}:{self.port}，Jetson {self.jetson}。'

    def policy_check(self, action='RLPrepare'):
        self.page = 'policy'
        reply = self.runtime.run_action(action, cancellable=False)
        self.last_result = 'Policy 狀態已讀回；以原生 ACK 與即時狀態顯示控制權。'
        self.view = ('policy', reply)

    def policy_status(self):
        self.policy_check('RLStatus')

    def models(self):
        from .policy_model_menu import wizard
        self.page = 'policy'
        self.last_result = wizard(ask, say, demo=self.demo)

    def measure(self):
        from .encoder_calibration import wizard
        self.page = 'policy'
        self.last_result = wizard(self.runtime, self.state_dir, ask, say, demo=self.demo)

    def forward(self):
        vx = float(ask('前進命令 vx（大於 0.10，最多 0.45）', 0.20))
        duration = float(ask('持續秒數（1～120）', 10))
        with stop_keys:
            self.runtime.forward_policy(vx, duration)
        self.last_result = '前進命令已結束；log 查看原生停止結果。'

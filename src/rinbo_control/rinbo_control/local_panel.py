"""Terminal client of the persistent native owner; owns no ROS/backend process."""
import copy
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import uuid

from .panel_protocol import SOCKET, URGENT, result, target, validate
from .runtime import Runtime, Cancelled, DEFAULT_SBRIO_IP, DEFAULT_JETSON_IP
from .calibration_progress import CalibrationProgress
from .panel_view import STATUS, native_message, operation_detail, report_text
from .terminal import PRIORITY, SENT, requested_stop


class PanelError(RuntimeError):
    def __init__(self, response):
        self.response = response
        self.code = response.get('native_exit_code', response.get('exit_code', 31))
        super().__init__(native_message(response.get('operator_message') or '') or
                         response.get('reason') or '原生操作未完成')


def exchange(request, endpoint=SOCKET, bootstrap=False):
    """Send exactly once. A lost reply never triggers an automatic mutation retry."""
    validate(request)
    sent = False
    try:
        with socket.socket(socket.AF_UNIX) as connection:
            # The owner admits a stop at once. Do not sit on a frozen one.
            connection.settimeout(3 if request['action'] in URGENT else 10)
            try:
                connection.connect(str(endpoint))
            except (FileNotFoundError, ConnectionRefusedError):
                if not bootstrap:
                    raise
                start = subprocess.run(['systemctl', '--user', 'start', 'rinbo-panel.service'],
                                       capture_output=True, text=True, timeout=8)
                if start.returncode:
                    raise RuntimeError('原生控制服務無法啟動：'+start.stderr.strip())
                deadline = time.monotonic()+3
                while True:
                    try:
                        connection.connect(str(endpoint))
                        break
                    except (FileNotFoundError, ConnectionRefusedError):
                        if time.monotonic() >= deadline:
                            raise RuntimeError('原生控制服務尚未就緒；請查看 rinbo-panel.service 日誌')
                        time.sleep(.05)
            sent = True  # a partial send can also be accepted by the controller
            connection.sendall((json.dumps(request)+'\n').encode())
            with connection.makefile('r', encoding='utf-8') as reader:
                line = reader.readline(4*1024*1024)
                if not line:
                    raise RuntimeError('原生回覆中斷；動作可能仍在執行，請查看進度或按停止')
                response = json.loads(line)
                if response.get('request_id') != request['request_id']:
                    raise RuntimeError('原生回覆的操作編號不符')
                return response
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        missing = isinstance(exc, (FileNotFoundError, ConnectionRefusedError)) and not sent
        return result(request, 'state_unknown' if sent else 'not_sent', 31 if sent else 10,
                      '控制服務尚未啟動；選 1 建立通訊。' if missing else str(exc), command_sent=sent,
                      unanswered=True)


class PanelRuntime(Runtime):
    """Reuse inert file/configuration readers and the existing terminal editors.

    All hardware and native setting mutations go to the one controller. No
    local feedback node, guardian, Bridge, or SSH master is constructed.
    """
    shared_panel = True

    def __init__(self, state_dir, progress=print, cancel=lambda: False, *, transport=exchange):
        super().__init__(state_dir, progress, cancel, noninteractive=True)
        self.choose_recording = None
        self.record_name = None
        self.stop_download_notice = ''
        self.panel_capabilities = set()
        self.transport = transport
        self.request_target = dict(sbrio_ip=DEFAULT_SBRIO_IP, orin_ip=DEFAULT_JETSON_IP,
                                   ros_domain_id=int(os.environ.get('ROS_DOMAIN_ID', '99')))
        self.last_response = None
        self.pending = None
        self.cursor = 0
        self.event_epoch = None
        self.prepared_plans = {}
        self.manual_completed = False
        self.last_operation = None
        self.operation_events = []
        self.calibration_progress = CalibrationProgress()
        self.last_progress_line = None

    def set_target(self, ip, port, local_ip):
        self.request_target.update(sbrio_ip=ip, orin_ip=local_ip, sbrio_port=port)

    @property
    def diagnostic_log_path(self):
        # The persistent server owns process logs, not this terminal client.
        native_dir = ((self.last_response or {}).get('data') or {}).get('native_log_dir')
        if native_dir and Path(native_dir).is_dir():
            return Path(native_dir)
        # Compatibility with an already-running server that predates this field.
        # Its event log exists and includes the operation ID and raw error.
        events = self.state_dir / 'panel-events.log'
        return events if events.is_file() else self.state_dir

    def request(self, action, data=None):
        req = dict(protocol=1, request_id=uuid.uuid4().hex, action=action, stream=False,
                   **self.request_target)
        if data is not None:
            req['data'] = data
        return req

    def read(self, action='CheckConnection'):
        response=self.transport(self.request(action))
        if action=='RLStatus':
            from .policy_models import annotate_status
            response=annotate_status(response,self.state_dir)
        return response

    def show_events(self, response):
        epoch = response.get('controller_epoch')
        if epoch != self.event_epoch:
            self.cursor, self.event_epoch = 0, epoch
        for event in response.get('events', []):
            if event['sequence'] > self.cursor:
                self.cursor = event['sequence']
                if self.pending:
                    self.operation_events.append(event)
                    self.operation_events = self.operation_events[-2000:]
                line = event['line']
                if event.get('kind')=='RLStart' and 'POLICY TRACE ' in line:
                    continue  # Full native trace stays in logs; use 24 for a concise live view.
                # Raw JSON remains in the native operation record. The screen
                # shows readable progress, never mistakes a power CLI for completion.
                if line.startswith(('RSLIP_ACTION_STATUS=', '{')):
                    continue
                action = (self.pending or {}).get('action')
                if action in ('Calibration','Standing','Tripod'):
                    if event.get('kind') != action:
                        continue
                    shown = self.calibration_progress.consume(line) if action == 'Calibration' else None
                    if shown is None:
                        if not any(token in line for token in ('SAFETY STOP','[ERROR]','State:',
                            'ALL ', 'STANDING HANDOFF READY','HEALTHY LEGS STANDING','STARTUP','RUNNING')):
                            continue
                        if any(token in line for token in ('TRACE','PREFAULT','FAULT_FRAME')):
                            continue
                        shown = line
                    if shown == self.last_progress_line:
                        continue
                    self.last_progress_line = shown
                    self.progress(shown)
                else:
                    self.progress(line)

    def finished_reply(self, reply):
        if reply.get('action') in ('RLStatus','RLPrepare'):
            from .policy_models import annotate_status
            reply=annotate_status(reply,self.state_dir)
        self.last_response = self.last_operation = reply
        self.progress(f'{reply.get("action", "原生操作")}：{STATUS.get(reply["status"], reply["status"])}')
        from .experiment import STOP_ACTIONS, stop_download_hint
        if reply.get('action') in STOP_ACTIONS:
            self.stop_download_notice = stop_download_hint(self.record_name, Path.home()/'rinbo_logs')
            self.progress(self.stop_download_notice)
        if reply.get('action') == 'Calibration' and reply['status'] == 'completed':
            detail = operation_detail(reply, self.operation_events)
            if detail['calibration_note']:
                self.progress(detail['calibration_note'])
        return reply

    def operation_report(self, history=False):
        logs = self.read('ReadLogs')
        if logs.get('exit_code'):
            raise PanelError(logs)
        return report_text(logs, history=history)

    def run_action(self, action, data=None, *, wait=True, cancellable=True):
        if action=='RLStart':
            # Read-only compatibility for the already-loaded v7 owner. Repeated
            # 28 does not re-prepare, reset or send a new handoff request.
            observed=self.read('RLStatus')
            current=observed.get('data') or {}
            if (not observed.get('exit_code') and current.get('motor_authority') and
                    current.get('state') in ('ready','forward') and
                    (current.get('native_state') or {}).get('readiness')=='ready'):
                hint=('Policy 已接管，輸入 forward 送前進命令；不需再次 takeover。' if current['state']=='ready'
                      else 'Policy 正在執行前進命令；stop-rl 正常停 RL，off 停止並關電。')
                selected=current.get('selected_model') or {}
                if current.get('model_sha256') and selected.get('sha256') and selected['sha256']!=current['model_sha256']:
                    hint='已選新模型，但本次仍使用原模型。先 s 停妥 → 4 站立 → 6 重新接管 → 7 前進。'
                reply=dict(observed,status='already_satisfied',operator_message=hint,
                           observation_only=True,requested_action='RLStart',
                           data=dict(current,completion_scope='existing_native_rl_owner',new_motion_started=False))
                self.last_response=self.last_operation=reply
                self.progress(hint)
                return reply
        req = self.request(action, data)
        from .experiment import MOTIONS
        record = self.choose_recording(action) if self.choose_recording and action in MOTIONS else False
        if record:
            if 'DiagnosticStatus' not in self.panel_capabilities:
                raise RuntimeError('常駐服務尚未載入實驗錄製版。可先從 data 手動錄製，或停妥後載入新版服務。')
            req['record'] = True
            if record=='dual': req['dual']=True
        self.operation_events = []
        self.calibration_progress = CalibrationProgress()
        self.last_progress_line = None
        if wait and action not in URGENT:
            history = self.read('ReadLogs')
            if not history.get('exit_code'):
                self.event_epoch = history.get('controller_epoch')
                self.cursor = max((event['sequence'] for event in history.get('events', [])), default=0)
        self.progress(f'原生操作：{action}｜編號 {req["request_id"]}')
        reply = self.transport(req, bootstrap=action in ('Communications', 'TuneLimits', 'SetLegMask', 'SetTripodRatio'))
        if action in MOTIONS and not reply.get('exit_code'):
            from .experiment import motion_run_name
            self.record_name = motion_run_name(req) if req.get('record') else None
            self.stop_download_notice = ''
        self.last_response = self.last_operation = reply
        if action in URGENT and reply.get('unanswered'):
            raise PanelError(dict(reply, operator_message='', reason=self.stop_without_owner()))
        if reply.get('exit_code'):
            raise PanelError(reply)
        if not wait or reply['status'] != 'started':
            return self.finished_reply(reply)
        self.pending = req
        epoch = reply.get('controller_epoch')
        # Each poll is ReadLogs, never a re-submission of a hardware request.
        deadline = time.monotonic()+7200
        last_notice = time.monotonic()
        try:
            while True:
                stop = requested_stop(self.cancel)
                if stop and action not in URGENT and cancellable:
                    self.run_action(stop, cancellable=False)
                    raise Cancelled('已完成'+SENT[stop])
                if stop and action in URGENT and PRIORITY[stop] > PRIORITY[action]:
                    # A gentle stop that takes too long can still be overtaken.
                    return self.run_action(stop, cancellable=False)
                logs = self.read('ReadLogs')
                if logs.get('unanswered') and action in URGENT:
                    raise PanelError(dict(logs, reason=self.stop_without_owner()))
                if logs.get('exit_code'):
                    raise PanelError(dict(logs, reason='監看連線中斷；原生操作可能仍在執行。請查看狀態或按停止。'))
                if epoch and logs.get('controller_epoch') != epoch:
                    raise PanelError(result(req, 'state_unknown', 31, '原生控制者已重載；不重送動作，請輸入 status 查看狀態。'))
                self.show_events(logs)
                reply = next((item for item in logs.get('operations', [])
                              if item['request_id'] == req['request_id']), None)
                if reply and reply['status'] not in ('started', 'accepted', 'running', 'native_done'):
                    self.last_response = self.last_operation = reply
                    if reply.get('exit_code'):
                        raise PanelError(reply)
                    return self.finished_reply(reply)
                if action == 'Tripod' and reply and reply['status'] == 'running':
                    return self.finished_reply(reply)  # keep stop menu reachable while walking
                if time.monotonic() >= deadline:
                    raise PanelError(result(req, 'state_unknown', 31, '等待操作結果逾時；請輸入 status 查看或 off 停止並關電，不會重送動作。'))
                if time.monotonic()-last_notice >= 5:
                    self.progress('原生操作仍在處理。s 停動作，x 或空白關電，e 急停。')
                    last_notice = time.monotonic()
                time.sleep(.2)
        except Exception:
            raise
        except BaseException:
            # Includes the terminal's SIGHUP/TERM exit signal. Only an operation
            # started by this waiting client is stopped; idle viewers detach.
            if action not in URGENT:
                self.run_action('Stop', cancellable=False)
            raise
        finally:
            self.pending = None

    def stop_without_owner(self):
        """The panel service did not answer a stop. End the verified motion programs directly.

        Same identity check and SIGINT the service itself uses; each controller then
        publishes its own disabled command. Power is never claimed to be off here.
        """
        from .connection_recovery import MOTION_NAMES, find_motion, stop_motion
        warning = '繼電器可能仍通電，請按實體急停確認。'
        try:
            found = find_motion([self.executable('rinbo_fsm', name) for name in MOTION_NAMES],
                                self.request_target['ros_domain_id'])
            if not found:
                return '面板服務沒有回應；沒有找到執行中的動作程式。'+warning
            stop_motion(found, self.log_dir, self.progress, timeout=3)
        except (OSError, RuntimeError, ValueError) as exc:
            return '面板服務沒有回應，直接停止動作程式也失敗：'+str(exc)+'。立刻按實體急停。'
        names = '、'.join(Path(process.exe).name for process in found)
        return f'面板服務沒有回應，已改為直接停止動作程式（{names}）。'+warning

    def forward_policy(self, vx=.2, duration=10.):
        import math
        if not math.isfinite(vx) or not .1 < vx <= .45 or not math.isfinite(duration) or not 0 < duration <= 120:
            raise ValueError('前進命令需 0.10 < vx <= 0.45；架空單次 0 < 秒數 <= 120。')
        status=self.read('RLStatus')
        data=status.get('data') or {}
        if status.get('exit_code') or not data.get('motor_authority') or data.get('state')!='ready':
            raise RuntimeError('先輸入 takeover，等到「接管就緒」再輸入 forward。')
        session=data['session']
        self.progress(f'架空前進命令 vx={vx:.2f}，持續 {duration:g} 秒（命令值，不是實測速度）。s 停動作，x 或空白關電，e 急停。')
        start=time.monotonic();next_report=start
        try:
            while time.monotonic()-start < duration:
                stop=requested_stop(self.cancel)
                if stop:
                    self.run_action(stop,cancellable=False)
                    return
                sent=time.monotonic()
                reply=self.transport(self.request('RLCommand',dict(session=session,vx=vx,sent_s=sent)))
                if reply.get('exit_code'):
                    raise PanelError(reply)
                if sent>=next_report:
                    self.progress(f'RL 前進 {sent-start:.1f}/{duration:g}s｜vx={vx:.2f}｜持續更新中')
                    next_report=sent+1
                time.sleep(max(0,.05-(time.monotonic()-sent)))
        except BaseException:
            self.run_action('Stop',cancellable=False)
            raise
        self.run_action('RLNormalStop',cancellable=False)

    def connection_status(self):
        """Allow the owner to recover an existing idle transport after DHCP changes."""
        return self.panel_status(check_connection=True)

    def panel_status(self, *, check_connection=False):
        if check_connection:
            response = self.read('CheckConnection')
        elif not self.panel_capabilities or 'DiagnosticStatus' in self.panel_capabilities:
            response = self.read('DiagnosticStatus')
            if response.get('exit_code') and not self.panel_capabilities:
                old=self.read('TripodStatus')
                if old.get('controller_version','').startswith('panel-local-v7.5'):
                    response=self.read()  # preserve the already-running legacy owner's normal menu
        else:
            response = self.read()
        self.panel_capabilities=set(response.get('capabilities', []))
        self.last_response = response
        info = (response.get('data') or {}).get('discovery') or {}
        if info.get('ip'):
            self.set_target(info['ip'],info['port'],info['local_ip'])
        snapshot = dict(bridge_count=0, writers=[], motor_fresh=False, power_fresh=False,
                        sensors_on=False, relay_on=None, voltage=None, legs={})
        snapshot.update(response.get('data') or {})
        snapshot['status_read_deferred'] = (snapshot.get('readiness') == 'starting'
                                           and 'bridge_count' not in (response.get('data') or {}))
        snapshot.update(controller_version=response.get('controller_version', '未啟動'),
                        controller_epoch=response.get('controller_epoch'),
                        native_features_ready='Manual' in response.get('capabilities', []),
                        controller_target=response.get('controller_target'),
                        active_operation=response.get('active_operation'),
                        stop_blocked=response.get('stop_blocked', False),
                        emergency_latched=response.get('emergency_latched', False),
                        operations=response.get('operations', []), shared_panel=True,
                        control=response.get('control') or snapshot.get('control') or {})
        return snapshot

    status = panel_status

    def wiring_action(self, action, data=None):
        if action not in self.read().get('capabilities', []):
            raise RuntimeError('目前的常駐面板尚未載入逐軸測試。設備停妥後需載入新版 rinbo-panel.service。')
        self.manual_completed = False
        return self.run_action(action, data)['data']

    def encoder_sample(self):
        import subprocess
        import sys
        result = subprocess.run([sys.executable, '-m', 'rinbo_control.encoder_calibration', '--capture'],
                                capture_output=True, text=True, timeout=10)
        try:
            value = json.loads(result.stdout.strip().splitlines()[-1])
        except (ValueError, IndexError):
            raise RuntimeError('Encoder 回讀程序未取得有效結果：'+result.stderr[-400:])
        if result.returncode or 'error' in value:
            raise RuntimeError(value.get('error', 'Encoder 回讀未完成'))
        return value

    def reconnect(self, ip, port=50051, local_ip=DEFAULT_JETSON_IP):
        self.set_target(ip, port, local_ip)
        self.manual_completed = False
        self.run_action('Communications')
        return self.panel_status()

    def ensure_connected(self, ip, port=50051, local_ip=DEFAULT_JETSON_IP):
        self.set_target(ip, port, local_ip)
        state = self.panel_status()
        if (state.get('readiness') == 'ready' and not state['stop_blocked']
                and state.get('controller_target') == list(target(self.request('CheckConnection')))):
            self.progress('沿用常駐控制者的現有連線，不重建或重新開電。')
            return state
        return self.reconnect(ip, port, local_ip)

    def save_plan(self, plan, site):
        path = super().save_plan(plan, site)
        self.prepared_plans[str(path)] = copy.deepcopy(plan)
        return path

    def needs_calibration(self, path):
        self.calibration_reason = '常駐控制者會在執行時核對所選腳的有效紀錄；符合就沿用，不靠本視窗的舊紀錄。'
        return not self.manual_completed  # review hint only; native recomputes

    def execute(self, path, site_hash, calibrate):
        response = self.read()
        if 'Manual' not in response.get('capabilities', []):
            raise RuntimeError('常駐控制者尚未載入本地控制台新版；請在現場完成停止後重載 rinbo-panel.service。')
        self.manual_completed = False
        self.run_action('Manual', dict(plan=self.prepared_plans[str(path)], site_hash=site_hash))
        self.manual_completed = True

    def safe_off(self):
        self.manual_completed = False
        self.run_action('Stop', cancellable=False)
        return True

    def close(self):
        # Exiting a viewer must not destroy the shared owner or a different GUI's motion.
        return True

    def tune_limits(self, stage, updates, dry_run, revision):
        return self.run_action('TuneLimits', dict(stage=stage, updates=updates,
            dry_run=dry_run, revision=revision))['data']

    def change_legs(self, operation, names=()):
        return self.run_action('SetLegMask', dict(operation=operation, names=list(names)))['data']

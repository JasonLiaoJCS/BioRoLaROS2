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


class PanelError(RuntimeError):
    def __init__(self, response):
        self.response = response
        self.code = response.get('native_exit_code', response.get('exit_code', 31))
        super().__init__(response.get('operator_message') or response.get('reason') or '原生操作未完成')


def exchange(request, endpoint=SOCKET, bootstrap=False):
    """Send exactly once. A lost reply never triggers an automatic mutation retry."""
    validate(request)
    sent = False
    try:
        with socket.socket(socket.AF_UNIX) as connection:
            connection.settimeout(10)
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
                      '控制服務尚未啟動；選 1 建立通訊。' if missing else str(exc), command_sent=sent)


class PanelRuntime(Runtime):
    """Reuse inert file/configuration readers and the existing terminal editors.

    All hardware and native setting mutations go to the one controller. No
    local feedback node, guardian, Bridge, or SSH master is constructed.
    """
    shared_panel = True

    def __init__(self, state_dir, progress=print, cancel=lambda: False, *, transport=exchange):
        super().__init__(state_dir, progress, cancel, noninteractive=True)
        self.transport = transport
        self.request_target = dict(sbrio_ip=DEFAULT_SBRIO_IP, orin_ip=DEFAULT_JETSON_IP,
                                   ros_domain_id=int(os.environ.get('ROS_DOMAIN_ID', '99')))
        self.last_response = None
        self.pending = None
        self.cursor = 0
        self.event_epoch = None
        self.prepared_plans = {}
        self.manual_completed = False

    def set_target(self, ip, port, local_ip):
        self.request_target.update(sbrio_ip=ip, orin_ip=local_ip, sbrio_port=port)

    def request(self, action, data=None):
        req = dict(protocol=1, request_id=uuid.uuid4().hex, action=action, stream=False,
                   **self.request_target)
        if data is not None:
            req['data'] = data
        return req

    def read(self, action='CheckConnection'):
        return self.transport(self.request(action))

    def show_events(self, response):
        epoch = response.get('controller_epoch')
        if epoch != self.event_epoch:
            self.cursor, self.event_epoch = 0, epoch
        for event in response.get('events', []):
            if event['sequence'] > self.cursor:
                self.cursor = event['sequence']
                line = event['line']
                # Raw JSON remains in the native operation record. The screen
                # shows readable progress, never mistakes a power CLI for completion.
                if not line.startswith(('RSLIP_ACTION_STATUS=', '{')):
                    self.progress(line)

    def run_action(self, action, data=None, *, wait=True, cancellable=True):
        req = self.request(action, data)
        if action not in URGENT:
            history = self.read('ReadLogs')
            if not history.get('exit_code'):
                self.event_epoch = history.get('controller_epoch')
                self.cursor = max((event['sequence'] for event in history.get('events', [])), default=0)
        self.progress(f'原生操作：{action}｜編號 {req["request_id"]}')
        reply = self.transport(req, bootstrap=action in ('Communications', 'TuneLimits', 'SetLegMask'))
        self.last_response = reply
        if reply.get('exit_code'):
            raise PanelError(reply)
        if not wait or reply['status'] != 'started':
            return reply
        self.pending = req
        epoch = reply.get('controller_epoch')
        # Each poll is ReadLogs, never a re-submission of a hardware request.
        deadline = time.monotonic()+7200
        last_notice = time.monotonic()
        try:
            while True:
                if cancellable and action not in URGENT and self.cancel():
                    self.run_action('Stop', cancellable=False)
                    raise Cancelled('已要求停止並完成原生收尾')
                logs = self.read('ReadLogs')
                if logs.get('exit_code'):
                    raise PanelError(dict(logs, reason='監看連線中斷；原生操作可能仍在執行。請查看狀態或按停止。'))
                if epoch and logs.get('controller_epoch') != epoch:
                    raise PanelError(result(req, 'state_unknown', 31, '原生控制者已重載；不重送動作，請選 5 查看狀態。'))
                self.show_events(logs)
                reply = next((item for item in logs.get('operations', [])
                              if item['request_id'] == req['request_id']), None)
                if reply and reply['status'] not in ('started', 'accepted', 'running', 'native_done'):
                    self.last_response = reply
                    if reply.get('exit_code'):
                        raise PanelError(reply)
                    return reply
                if action in ('Standing', 'Tripod') and reply and reply['status'] == 'running':
                    self.last_response = reply
                    return reply  # show "started", never "completed"
                if time.monotonic() >= deadline:
                    raise PanelError(result(req, 'state_unknown', 31, '等待操作結果逾時；請選 5 查看或選 4 停止，不會重送動作。'))
                if time.monotonic()-last_notice >= 5:
                    self.progress('原生操作仍在處理；Q 可停止並收尾。')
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

    def panel_status(self):
        response = self.read()
        self.last_response = response
        snapshot = dict(bridge_count=0, writers=[], motor_fresh=False, power_fresh=False,
                        sensors_on=False, relay_on=None, voltage=None, legs={})
        snapshot.update(response.get('data') or {})
        snapshot['status_read_deferred'] = (snapshot.get('readiness') == 'starting'
                                           and 'bridge_count' not in (response.get('data') or {}))
        snapshot.update(controller_version=response.get('controller_version', '未啟動'),
                        native_features_ready='Manual' in response.get('capabilities', []),
                        controller_target=response.get('controller_target'),
                        active_operation=response.get('active_operation'),
                        stop_blocked=response.get('stop_blocked', False),
                        emergency_latched=response.get('emergency_latched', False),
                        operations=response.get('operations', []), shared_panel=True,
                        control=response.get('control') or snapshot.get('control') or {})
        return snapshot

    status = panel_status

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

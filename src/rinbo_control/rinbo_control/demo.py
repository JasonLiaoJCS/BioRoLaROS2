"""Explicit interface rehearsal: no ROS, sockets, subprocesses or receipts."""
from pathlib import Path
import json
import time
from .main_encoder import COUNTS_PER_TURN
from .plans import LEGS, atomic_json, updated_mask, validate_plan
from .runtime import Cancelled


class DemoRuntime:
    def __init__(self, state_dir, progress=print, cancel=lambda: False, *, disabled_legs=()):
        self.log_dir = Path(state_dir)/'demo'
        self.progress, self.cancel = progress, cancel
        self.connected = False
        self.calibrated = False
        self.calibration_reason = '尚未檢查校正。'
        self.calibrated_legs = set()
        self.sensors = False
        self.disabled = list(disabled_legs)
        self.revision = 1
        from .motion_limits import FIELDS, NODES
        self.parameters = {NODES[stage]: {(key if key == 'max_pwm' else 'safety.'+key): field.default for key,field in fields.items()}
                           for stage,fields in FIELDS.items()}
        self.motion_limits_demo = True

    def check(self):
        return self.site()

    def site(self):
        return {'revision': self.revision, 'parameters': self.parameters, 'disabled_legs': list(self.disabled),
                'enabled_legs': [leg for leg in LEGS if leg not in self.disabled],
                'hash': f'DEMO-{self.revision}'}

    def tune_limits(self, stage, updates, dry_run, revision):
        from .motion_limits import NODES
        if revision != self.revision: raise RuntimeError('設定版本已改變')
        parameters = self.parameters[NODES[stage]]
        changes = {key: {'before': parameters[(key if key == 'max_pwm' else 'safety.'+key)], 'after': value} for key,value in updates.items()}
        changed = any(item['before'] != item['after'] for item in changes.values())
        if changed and not dry_run:
            parameters.update({(key if key == 'max_pwm' else 'safety.'+key): value for key,value in updates.items()})
            self.revision += 1
        return {'changes': changes, 'changed': changed, 'hash': self.site()['hash']}

    def change_legs(self, operation, names=()):
        desired = updated_mask(self.disabled, operation, names)
        if desired != self.disabled:
            if self.connected:
                self.safe_off()
            self.disabled = desired
            self.calibrated = False
            self.calibrated_legs = set()
            self.revision += 1
            self.progress('【介面演練】屏蔿名單已更新；沒有修改實體機器人的設定。')
        else:
            self.progress('名單已經是這個狀態，沒有變更。')
        return self.site()

    def connect(self, *args):
        self.connected = True
        self.progress('【介面演練】模擬 sbRIO 雜湊檢查 → core → FPGA 成功 → Bridge → 新回讀；沒有連線設備。')
        return self.status()

    def reconnect(self, *args):
        self.progress('【介面演練】模擬停止舊動作、整理過期紀錄並沿用通訊；沒有操作設備。')
        return self.connect(*args)

    def status(self):
        return {'bridge_count': int(self.connected), 'writers': [], 'motor_fresh': self.connected,
                'power_fresh': self.connected, 'sensors_on': self.sensors,
                'relay_on': False if self.connected else None, 'voltage': 24.0 if self.connected else None,
                'legs': {leg: dict(angle_deg=0.0, hall=False) for leg in LEGS} if self.connected else {}}

    def panel_status(self):
        return self.status() if self.connected else None

    def ensure_connected(self, *args):
        return self.status() if self.connected else self.connect(*args)

    def save_plan(self, plan, site):
        validate_plan(plan, site['disabled_legs'])
        path = self.log_dir/'demo-plan.json'
        atomic_json(path, plan)
        return path

    def needs_calibration(self, path):
        selected = set(json.loads(Path(path).read_text())['legs'])
        needed = not (self.calibrated and selected <= self.calibrated_legs)
        self.calibration_reason = ('演練：所選腳尚無有效校正，將只校正本次選中的腳。' if needed else
                                   '演練：所選腳已有有效校正，不重新尋零。')
        return needed

    def execute(self, path, site_hash, calibrate):
        legs = set(json.loads(Path(path).read_text())['legs'])
        for step in ['【2／5 電源】模擬 Off → Digital → Signal → 馬達停用確認 → Relay 回讀',
                     '【3／5 校正】'+(('模擬只校正：'+' '.join(sorted(legs))) if calibrate else '模擬沿用校正'),
                     '【4／5 動作】模擬執行所選腳的動作', '【5／5 收尾】模擬關閉馬達電源']:
            if self.cancel():
                raise Cancelled('介面演練已停止')
            self.progress('【介面演練】'+step)
            time.sleep(.05)
        self.calibrated = self.sensors = True
        if calibrate:
            self.calibrated_legs = legs

    def safe_off(self):
        self.calibrated = self.sensors = False
        self.calibrated_legs = set()
        self.progress('【介面演練】模擬全部關電')
        return True

    def close(self):
        return True


class DemoPanelRuntime(DemoRuntime):
    """Exercise the shared-owner menu without constructing a socket or Runtime."""
    shared_panel = True

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.relay = False
        self.emergency = False
        self.motion = None
        self.last_response = None
        self.operations = []
        self.wire_counts = {}
        from .tripod_monitor import TripodMonitor
        self.tripod = TripodMonitor()
        self.parameters['rinbo_tripod_rslip'].update(start_ratio=8., target_ratio=1.)

    def read(self, action):
        if action != 'TripodStatus':
            raise ValueError('演練沒有這項回讀')
        if self.tripod.active:
            elapsed = time.monotonic()-self.demo_start
            ratio = max(self.tripod.target, 8.-max(0.,elapsed-8)*.2)
            phase = 'STARTUP' if elapsed < 8 else 'RUNNING'
            if 'cycle' in self.tripod.selection and elapsed > 8:
                rate = self.tripod.selection['speed'] * min(1., (elapsed-8)/8)
                ratio = 1/rate
            self.tripod.observe(f'TRIPOD_TRACE frame_s={elapsed} phase={phase} ratio={ratio}')
        return dict(data=self.tripod.snapshot(), exit_code=0)


    def set_target(self, *args):
        pass

    def panel_status(self):
        value = self.status()
        value.update(shared_panel=True, controller_version='DEMO（純介面演練）',
                     controller_epoch='demo',operations=list(reversed(self.operations)),
                     active_operation=next((r['request_id'] for r in reversed(self.operations)
                         if r['action'] == self.motion and r['status'] in ('running', 'holding')), None),
                     native_features_ready=True, relay_on=self.relay if self.connected else None,
                     emergency_latched=self.emergency, stop_blocked=self.emergency)
        return value

    def run_action(self, action, **kwargs):
        from .experiment import MOTIONS
        chooser=getattr(self,'choose_recording',None)
        if chooser and action in MOTIONS and chooser(action): self.progress('【演練】本次動作同步錄製')
        status = 'completed'
        data = {}
        from .tripod_monitor import STOP
        if self.tripod.active and action in STOP:
            self.tripod.requested = STOP[action]
            self.tripod.finish('stopped','')
        if action == 'SetTripodRatio':
            if self.motion in ('Standing','Tripod','RLStart'):
                raise RuntimeError('請在動作前設定目標倍率。')
            self.parameters['rinbo_tripod_rslip']['target_ratio'] = kwargs['data']['target_ratio']
        elif action == 'Stop':
            self.safe_off()
        elif action in ('RLPrepare','RLStatus'):
            data=dict(model_path='DEMO：未載入實體 ONNX',model_sha256='DEMO',policy_computing=False,
                      motor_authority=False,mask={'disabled_legs':list(self.disabled)})
        elif action == 'EmergencyStop':
            self.emergency = True
            self.safe_off()
        elif action == 'ResetEmergency':
            self.safe_off(); self.connected = True; self.emergency = False
        elif action in ('StopMotion','RLNormalStop'):
            self.motion = None
        elif self.emergency:
            raise RuntimeError('演練急停尚未復歸；輸入 reset 復歸。')
        elif not self.connected:
            raise RuntimeError('演練尚未連線；選 1。')
        elif action == 'PowerOn':
            status = 'already_satisfied' if self.relay else 'completed'
            self.relay = self.sensors = True
        elif action == 'RLStart':
            if self.motion!='Standing':raise RuntimeError('演練：先選 4 站立。')
            self.motion=action;status='ready'
        elif action in ('Calibration','Standing','Tripod'):
            if not self.relay:
                raise RuntimeError('演練尚未開啟動力；選 2 開啟動力。')
            self.motion = action
            if action == 'Tripod':
                self.tripod.begin('demo',kwargs.get('data'))
                self.tripod.target = self.parameters['rinbo_tripod_rslip']['target_ratio']
                self.demo_start = time.monotonic()
            status = 'running' if action == 'Tripod' else 'holding' if action == 'Standing' else 'completed'
        self.progress('【介面演練】'+action+'：'+status+'；沒有連線設備。')
        import uuid
        self.last_response = dict(action=action,request_id=uuid.uuid4().hex,controller_epoch='demo',
                                  status=status, exit_code=0, data=data,updated_at_ns=time.time_ns())
        self.operations.append(self.last_response)
        return self.last_response

    def operation_report(self, history=False):
        from .panel_view import report_text
        return '【純介面演練】\n'+report_text(dict(controller_epoch='demo',operations=list(reversed(self.operations))),history=history)

    def forward_policy(self,vx=.2,duration=10):
        if self.motion!='RLStart':raise RuntimeError('演練：先選 6 接管。')
        self.progress(f'【純介面演練】前進 vx={vx}，{duration} 秒；沒有發送馬達命令。')
        self.run_action('RLNormalStop')

    def wiring_action(self, action, data=None):
        if self.emergency or not self.connected or self.motion:
            raise RuntimeError('演練：請先連線、停止其他動作及解除急停。')
        if action == 'WireSense' and self.relay:
            raise RuntimeError('演練：請先關閉動力。')
        self.sensors = True
        if action == 'WireSense':
            return dict(sensors_only=True)
        from .wiring import validate_trial
        validate_trial(data)
        key = ('s' if data['kind'] != 'main' else '')+data['leg'].lower()
        start = self.wire_counts.get(key, 2000 if key.startswith('s') else 0)
        target = data['value'] if data['kind'] == 'target' else start + data['value']
        if key.startswith('s') and (not 0 <= target <= 65535 or not 3 <= abs(target-start) <= 200):
            raise ValueError('ABAD 試動限 3～200 刻度。')
        if not key.startswith('s'):
            self.wire_counts[key] = target
        self.relay = self.calibrated = False
        self.calibrated_legs = set()
        self.progress('【純演練】以下為模擬位置。')
        return dict(measurement=dict(start=start, target=target, actual=target))

    def encoder_sample(self):
        from .encoder_calibration import FIELDS
        if not self.connected or self.relay:
            raise RuntimeError('演練：先保持通訊且關閉動力。')
        raw = {f: (2000 if f.startswith('s') else self.wire_counts.get(f, 0) * COUNTS_PER_TURN / 360 *
                   (-1 if f.startswith('l') else 1)) for f in FIELDS}
        return dict(raw=raw, source_ns=time.time_ns(),
                    source_frame='demo', source_gid='demo', sequence=time.monotonic_ns() // 1000000 % 2**32, motor_authority=False,
                    power_relay_on=False, motor_output_enabled=False, demo=True)

    def safe_off(self):
        super().safe_off()
        self.relay = False
        self.connected = False
        self.motion = None
        return True

    def reconnect(self, *args):
        if self.emergency:
            raise RuntimeError('演練急停尚未復歸；輸入 reset 復歸。')
        self.relay = self.sensors = False
        self.motion = None
        return super().reconnect(*args)

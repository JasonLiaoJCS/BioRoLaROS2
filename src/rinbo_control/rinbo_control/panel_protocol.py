"""Local GUI wire contract. This module has no ROS or hardware side effects."""
import base64
import ipaddress
import json
import math
import re
from pathlib import Path

ACTIONS = {'Communications', 'PowerOn', 'Calibration', 'Standing', 'Tripod',
           'StopMotion', 'Stop', 'EmergencyStop', 'ResetEmergency', 'CheckConnection', 'ReadLogs',
           'FpgaConsole', 'PhysicalCleanup', 'Manual', 'WireTest', 'WireSense', 'TuneLimits', 'SetLegMask',
           'DiagnosticStatus', 'TripodStatus', 'SetTripodRatio', 'RLPrepare', 'RLStatus', 'RLStart', 'RLNormalStop', 'RLCommand'}
READONLY = {'CheckConnection', 'ReadLogs', 'TripodStatus', 'DiagnosticStatus'}
URGENT = {'Stop', 'EmergencyStop', 'StopMotion', 'RLNormalStop'}
MOTION = {'Calibration', 'Standing', 'Tripod', 'RLStart'}
ROOT = Path.home()/'.local/state/rinbo_control'
SOCKET = ROOT/'panel.sock'
MAX_REQUEST = 8192


def validate(request):
    if not isinstance(request, dict):
        raise ValueError('request must be an object')
    allowed = {'protocol', 'request_id', 'action', 'sbrio_ip', 'orin_ip', 'ros_domain_id', 'stream', 'sbrio_port', 'data','record','dual'}
    if set(request)-allowed:
        raise ValueError('unknown fields; credentials and commands are not accepted')
    if type(request.get('protocol')) is not int or request['protocol'] != 1:
        raise ValueError('unsupported protocol')
    if not isinstance(request.get('request_id'), str) or not re.fullmatch('[0-9a-f]{32}', request['request_id']):
        raise ValueError('request_id must be 32 lowercase hex digits')
    if request.get('action') not in ACTIONS:
        raise ValueError('unsupported action')
    for key in ('sbrio_ip', 'orin_ip'):
        ipaddress.IPv4Address(request.get(key, ''))
    if type(request.get('ros_domain_id')) is not int or not 0 <= request['ros_domain_id'] <= 232:
        raise ValueError('ros_domain_id must be integer 0..232')
    if type(request.get('stream', False)) is not bool:
        raise ValueError('stream must be boolean')
    if request.get('stream') and request['action'] != 'ReadLogs':
        raise ValueError('only ReadLogs supports stream')
    port = request.get('sbrio_port', 50051)
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('sbrio_port must be integer 1..65535')
    action, data = request['action'], request.get('data')
    if 'dual' in request and (request['dual'] is not True or request.get('record') is not True):
        raise ValueError('dual requires recording')
    if 'record' in request:
        from .experiment import MOTIONS
        if type(request['record']) is not bool or action not in MOTIONS: raise ValueError('invalid record option')
    if action=='Calibration' and data is not None:
        if data != {'measure': 'hall-turn'} or request.get('dual') is not True:
            raise ValueError('六腳 Hall 單圈量測需要雙端錄製')
        return request
    if action=='Tripod' and data is not None:
        if not isinstance(data,dict): raise ValueError('invalid gait selection')
        if set(data)=={'leg'} and data['leg'] in ('L1','L2','L3','R1','R2','R3'): return request
        from .cycle_file import RSLIP
        if data.get('cycle') == RSLIP and request.get('record') is not True:
            raise ValueError('R-SLIP 需獨立錄製，請選 y 或 d。未啟動追軌。')
        if (set(data)=={'cycle','speed'} and data['cycle'] in ('mixed606','mixed606-cad',RSLIP) and type(data['speed']) in (int,float)
                and 0<data['speed']<=1): return request
        raise ValueError('invalid gait selection')
    fields = {'WireTest': {'leg', 'kind', 'value', 'site_hash'},
              'Manual': {'plan', 'site_hash'},
              'TuneLimits': {'stage', 'updates', 'dry_run', 'revision'},
              'SetTripodRatio': {'target_ratio'},
              'SetLegMask': {'operation', 'names'},
              'RLCommand': {'session', 'vx', 'sent_s'}}
    if action in fields:
        if not isinstance(data, dict) or set(data) != fields[action]:
            raise ValueError('invalid '+action+' data')
        if action == 'RLCommand':
            if (not isinstance(data['session'], str) or not re.fullmatch('[0-9a-f]{32}', data['session'])
                    or any(type(data[k]) not in (int,float) or not math.isfinite(data[k]) for k in ('vx','sent_s'))
                    or not (data['vx'] == 0 or .1 < data['vx'] <= .45) or data['sent_s'] <= 0):
                raise ValueError('invalid RL command: session, monotonic time, vx=0 or 0.10 < vx <= 0.45')
        elif action == 'SetTripodRatio':
            value = data['target_ratio']
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError('T ratio 必須是大於零的有限數值')
        elif action == 'WireTest':
            from .wiring import validate_trial
            if data['kind'] == 'r3_sweep':
                if request.get('dual') is not True or data['leg'] != 'R3' or data['value'] != -90:
                    raise ValueError('R3 診斷只允許固定行程及雙端錄製')
                validate_trial(dict(data, kind='main'))
            else:
                validate_trial(data)
        elif action == 'Manual':
            from .plans import validate_plan
            validate_plan(data['plan'])
            if not isinstance(data['site_hash'], str) or len(data['site_hash']) > 128:
                raise ValueError('invalid site_hash')
        elif action == 'TuneLimits':
            from .motion_limits import FIELDS
            if (data['stage'] not in FIELDS or not isinstance(data['updates'], dict)
                    or not data['updates'] or set(data['updates'])-set(FIELDS[data['stage']])
                    or type(data['dry_run']) is not bool or type(data['revision']) is not int):
                raise ValueError('invalid tuning fields')
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in data['updates'].values()):
                raise ValueError('tuning values must be finite numbers')
        elif (data['operation'] not in ('disable', 'enable', 'enable-all')
              or not isinstance(data['names'], list)
              or any(v not in ('L1','L2','L3','R1','R2','R3') for v in data['names'])):
            raise ValueError('invalid leg mask request')
    elif data is not None:
        raise ValueError('data is not supported for this action')
    return request


def target(request):
    value = (request['sbrio_ip'], request['orin_ip'], request['ros_domain_id'])
    port = request.get('sbrio_port', 50051)
    return value if port == 50051 else (*value, port)


def decode(value):
    if len(value) > MAX_REQUEST*2:
        raise ValueError('request too large')
    return validate(json.loads(base64.b64decode(value, validate=True).decode('utf-8')))


def result(request, status, code=0, reason='', **extra):
    extra.setdefault('native_exit_code', code)
    return dict(protocol=1, request_id=request.get('request_id'), action=request.get('action'),
                operation_id=request.get('request_id'), status=status, reason=reason,
                exit_code=code, **extra)

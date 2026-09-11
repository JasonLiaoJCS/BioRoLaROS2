"""Local GUI wire contract. This module has no ROS or hardware side effects."""
import base64
import ipaddress
import json
import re
from pathlib import Path

ACTIONS = {'Communications', 'PowerOn', 'Calibration', 'Standing', 'Tripod',
           'StopMotion', 'Stop', 'EmergencyStop', 'ResetEmergency', 'CheckConnection', 'ReadLogs',
           'FpgaConsole', 'PhysicalCleanup', 'Manual', 'TuneLimits', 'SetLegMask'}
READONLY = {'CheckConnection', 'ReadLogs'}
URGENT = {'Stop', 'EmergencyStop', 'StopMotion'}
MOTION = {'Calibration', 'Standing', 'Tripod'}
ROOT = Path.home()/'.local/state/rinbo_control'
SOCKET = ROOT/'panel.sock'
MAX_REQUEST = 8192


def validate(request):
    if not isinstance(request, dict):
        raise ValueError('request must be an object')
    allowed = {'protocol', 'request_id', 'action', 'sbrio_ip', 'orin_ip', 'ros_domain_id', 'stream', 'sbrio_port', 'data'}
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
    fields = {'Manual': {'plan', 'site_hash'},
              'TuneLimits': {'stage', 'updates', 'dry_run', 'revision'},
              'SetLegMask': {'operation', 'names'}}
    if action in fields:
        if not isinstance(data, dict) or set(data) != fields[action]:
            raise ValueError('invalid '+action+' data')
        if action == 'Manual':
            from .plans import validate_plan
            validate_plan(data['plan'])
            if not isinstance(data['site_hash'], str) or len(data['site_hash']) > 128:
                raise ValueError('invalid site_hash')
        elif action == 'TuneLimits':
            from .motion_limits import FIELDS
            import math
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

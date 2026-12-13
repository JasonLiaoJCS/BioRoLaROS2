#!/usr/bin/env python3
"""Versioned model diagnostics and explicit native operator commands."""
import argparse
import json
from pathlib import Path
import signal
import socket
import sys
import time
import uuid
from sim2real.core import MODEL, MaskSnapshot

ROOT=Path(__file__).resolve().parents[1]


def native(action, sbrio_ip, orin_ip, domain):
    request=dict(protocol=1,request_id=uuid.uuid4().hex,action=action,sbrio_ip=sbrio_ip,orin_ip=orin_ip,ros_domain_id=domain)
    with socket.socket(socket.AF_UNIX) as connection:
        connection.settimeout(15)
        connection.connect(str(Path.home()/'.local/state/rinbo_control/panel.sock'))
        connection.sendall((json.dumps(request)+'\n').encode())
        response=json.loads(connection.makefile().readline())
    return response


def forward(vx, vy, wz, duration):
    import rclpy
    from geometry_msgs.msg import Twist
    if not 0<duration<=60 or not all(__import__('math').isfinite(v) for v in (vx,vy,wz)):
        raise ValueError('finite commands; duration must be 0..60s')
    rclpy.init();node=rclpy.create_node('rinbo_shadow_command')
    pub=node.create_publisher(Twist,'/redrhex/shadow/cmd_vel',10)
    msg=Twist();msg.linear.x=vx;msg.linear.y=vy;msg.angular.z=wz
    running=True
    def stop(*_):
        nonlocal running
        running=False
    old={s:signal.signal(s,stop) for s in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP)}
    end=time.monotonic()+duration
    try:
        while running and rclpy.ok() and time.monotonic()<end:
            pub.publish(msg);rclpy.spin_once(node,timeout_sec=.05)
    finally:
        if rclpy.ok():pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        for s,handler in old.items():signal.signal(s,handler)
    return dict(status='shadow_command_stopped',motor_command_sent=False,topic='/redrhex/shadow/cmd_vel')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='action',required=True)
    from sim2real.v13 import DEFAULT_BUNDLE
    s=sub.add_parser('v13-check',help='450-D V13 CPU parity check; no motor commands')
    s.add_argument('--bundle',type=Path,default=DEFAULT_BUNDLE)
    s=sub.add_parser('v13-replay',help='offline calibrated 60 Hz JSONL replay; no motor commands')
    s.add_argument('--bundle',type=Path,default=DEFAULT_BUNDLE)
    s.add_argument('--input',type=Path,required=True)
    s.add_argument('--output',type=Path,required=True)
    s=sub.add_parser('inspect');s.add_argument('--output',type=Path);s.add_argument('--model',type=Path,default=MODEL)
    s=sub.add_parser('shadow');s.add_argument('--output',required=True);s.add_argument('--duration',type=float,default=10);s.add_argument('--calibration');s.add_argument('--assumption',choices=['upright_negative_y','upright_negative_z'])
    s=sub.add_parser('forward');s.add_argument('--vx',type=float,required=True);s.add_argument('--vy',type=float,default=0);s.add_argument('--wz',type=float,default=0);s.add_argument('--duration',type=float,default=10)
    s=sub.add_parser('rig-forward',help='explicit native rig command; requires current RLStart ready')
    s.add_argument('--vx',type=float,default=.2);s.add_argument('--duration',type=float,default=10)
    s=sub.add_parser('native');s.add_argument('operation',choices=['Communications','PowerOn','Calibration','Standing','Tripod','StopMotion','Stop','EmergencyStop','ResetEmergency','CheckConnection','ReadLogs','RLPrepare','RLStatus','RLStart','RLNormalStop']);s.add_argument('--sbrio-ip');s.add_argument('--orin-ip');s.add_argument('--domain',type=int,default=99)
    sub.add_parser('status')
    a=p.parse_args(argv)
    if a.action=='v13-check':
        from sim2real.v13 import self_test
        result=self_test(a.bundle)
    elif a.action=='v13-replay':
        from sim2real.v13 import replay
        result=replay(a.input,a.output,a.bundle)
    elif a.action=='inspect':
        from sim2real.model import inspect
        result=inspect(a.model)
        if a.output:
            a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    elif a.action=='shadow':
        from sim2real.observer import observe
        result=observe(a.output,a.duration,a.calibration,a.assumption)
    elif a.action=='forward':result=forward(a.vx,a.vy,a.wz,a.duration)
    elif a.action=='rig-forward':
        sys.path.insert(0,str(ROOT/'src/rinbo_control'))
        from rinbo_control.local_panel import PanelRuntime
        settings=json.loads((Path.home()/'.local/state/rinbo_control/settings.json').read_text())
        runtime=PanelRuntime(Path.home()/'.local/state/rinbo_control')
        runtime.set_target(settings['ip'],settings.get('port',50051),settings['jetson_ip'])
        runtime.forward_policy(a.vx,a.duration)
        result=runtime.last_response or {}
    elif a.action=='native':
        settings=json.loads((Path.home()/'.local/state/rinbo_control/settings.json').read_text())
        result=native(a.operation,a.sbrio_ip or settings['ip'],a.orin_ip or settings['jetson_ip'],a.domain)
    else:
        mask=MaskSnapshot.read()
        result=dict(model_path=str(MODEL),mask=mask.__dict__,motor_authority=False,policy_computing=False,
                    installed_artifact='native-policy-v1',native_rl_transport='native-policy-v1',
                    note='Use native CheckConnection for loaded panel version. This command reports files only.')
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))
    return result.get('exit_code',0)

if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,RuntimeError,OSError,KeyError,TypeError,AssertionError) as e:
        print(json.dumps(dict(status='blocked',reason=str(e)),ensure_ascii=False));sys.exit(2)

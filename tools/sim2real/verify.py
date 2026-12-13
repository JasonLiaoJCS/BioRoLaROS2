"""Repeatable offline verification; isolates ROS tests from the robot domain."""
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
if __name__=='__main__':
    env=dict(os.environ,ROS_DOMAIN_ID='223',ROS_LOCALHOST_ONLY='1')
    env['PYTHONPATH']=str(ROOT)+os.pathsep+env.get('PYTHONPATH','')
    commands=[['c++','-std=c++17','-O2','-fPIC','-shared','-I',str(ROOT/'src/rinbo_fsm/src'),str(ROOT/'training/encoder_only/native_target.cpp'),'-o',str(ROOT/'training/encoder_only/libnative_target.so')],
              [sys.executable,'-m','pytest','-q','tests/sim2real'],
              [sys.executable,'tools/parameter_baseline.py','check']]
    for command in commands:
        result=subprocess.run(command,cwd=ROOT,env=env)
        if result.returncode:
            if command[-1]=='check' and result.returncode==2:
                print('Baseline has review differences; inspect parameter vs pre-existing code hash differences separately.')
            else:raise SystemExit(result.returncode)

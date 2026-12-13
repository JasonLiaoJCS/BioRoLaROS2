"""Read-only model diagnostics. Native.execute owns RLStart/normal stop."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys



def workspace_root():
    for parent in Path(__file__).resolve().parents:
        if (parent/'tools/sim2real_cli.py').is_file() and (parent/'build/rinbo_fsm/rinbo_legs').is_file():
            return parent
    raise FileNotFoundError('Sim2Real workspace assets are missing from this installation')


def prepare(root):
    proc = subprocess.run([sys.executable, str(Path(root)/'tools/sim2real/native_worker.py'), '--check'],
                          capture_output=True, text=True, timeout=30)
    if proc.returncode:
        raise ValueError('Policy preparation failed: '+(proc.stderr or proc.stdout)[-2000:])
    return json.loads(proc.stdout)


def operate(action, root, native_state=None):
    if action not in ('RLPrepare','RLStatus'):
        raise ValueError('motor actions must use the serialized native owner')
    from .policy_models import PolicyLibrary
    selected=PolicyLibrary().selected()
    data = dict(profile=selected['contract']['profile'],model_path=selected['model_path'],
                model_sha256=selected['sha256'],selected_model=selected,
                native_state=native_state, policy_computing=False, motor_authority=False,
                resident_policy_loaded=False, command=None, attitude_protection='unavailable',
                first_fault=None, native_rl_transport='native-policy-v1',
                assumptions=['fixed suspended body, negative-Y gravity',
                             'main joint origin relative to current native Standing',
                             'ABAD angles assumed fixed; original native servo targets retained'],
                qualification='rig experiment only; no ground locomotion validation',
                baseline_source='effective native Tripod counts PD/PWM/filter/power/communication guards')
    native_config = subprocess.run([str(Path(root)/'build/rinbo_fsm/rinbo_legs'),'status','--json'],
                                   capture_output=True,text=True,timeout=5)
    if native_config.returncode:
        data['first_fault']='native_configuration_unavailable'
        return 'failed',20,data
    config=json.loads(native_config.stdout)
    data['mask']=dict(source=config['path'],revision=config['revision'],sha256=config['hash'],disabled_legs=config['disabled_legs'])
    if action=='RLPrepare':
        data['diagnostic']=prepare(root)
    return 'completed',0,data

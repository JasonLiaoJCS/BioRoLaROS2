#!/usr/bin/env python3
"""Review/apply paired Python candidate or rollback; never controls services."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
FILES={
 'src/rinbo_control/rinbo_control/panel_protocol.py':'install/rinbo_control/lib/python3.10/site-packages/rinbo_control/panel_protocol.py',
 'src/rinbo_control/rinbo_control/panel_server.py':'install/rinbo_control/lib/python3.10/site-packages/rinbo_control/panel_server.py',
 'src/rinbo_control/rinbo_control/rl_operations.py':'install/rinbo_control/lib/python3.10/site-packages/rinbo_control/rl_operations.py',
 'src/redrhex_rl_controller/redrhex_rl_controller/observation_builder.py':'install/redrhex_rl_controller/lib/python3.10/site-packages/redrhex_rl_controller/observation_builder.py',
 'src/redrhex_rl_controller/redrhex_rl_controller/rl_controller_node.py':'install/redrhex_rl_controller/lib/python3.10/site-packages/redrhex_rl_controller/rl_controller_node.py'}


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else None


def idle():
    blocked=('rinbo_control.panel_server','rinbo_control.console','rinbo_ros_bridge','rinbo_cali','rinbo_standing','rinbo_tripod','rinbo_manual','redrhex_rl_controller/rl_controller_node','redrhex_lowlevel_bridge/lowlevel_bridge_node')
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal() or int(path.name)==os.getpid():continue
        try:
            args=(path/'cmdline').read_bytes().decode(errors='replace').split('\0')
            if any(token in arg for token in blocked for arg in args) and not any(arg in ('-c','pytest') for arg in args):
                raise RuntimeError(f'active controller PID={path.name}; operator must complete native Stop and close controller before applying')
        except (FileNotFoundError,PermissionError,ProcessLookupError):continue


def replace(source,dest):
    dest.parent.mkdir(parents=True,exist_ok=True)
    fd,name=tempfile.mkstemp(prefix=dest.name+'.sim2real-',dir=dest.parent);os.close(fd)
    try:shutil.copy2(source,name);os.replace(name,dest)
    finally:Path(name).unlink(missing_ok=True)


def main():
    p=argparse.ArgumentParser();p.add_argument('--apply',action='store_true');p.add_argument('--rollback',type=Path);a=p.parse_args()
    from parameter_baseline import Standard,control_values,differences
    standard=Standard();before=standard.read()
    report=dict(apply=a.apply,service_restart=False,files=[dict(source=s,destination=d,source_sha256=sha(ROOT/s),installed_sha256=sha(ROOT/d)) for s,d in FILES.items()])
    if not a.apply:print(json.dumps(report,indent=2));return
    idle()
    with (Path.home()/'.local/state/rinbo_control/console.lock').open('a') as owner, (standard.site.with_name(standard.site.name+'.motion.lock')).open('a') as motion:
        fcntl.flock(owner,fcntl.LOCK_EX|fcntl.LOCK_NB);fcntl.flock(motion,fcntl.LOCK_EX|fcntl.LOCK_NB);idle()
        if a.rollback:
            backup=a.rollback.resolve();manifest=json.loads((backup/'manifest.json').read_text())
            for row in manifest['files']:
                if row['destination'] not in FILES.values():raise ValueError('unexpected rollback destination')
                if sha(ROOT/row['destination'])!=row['after']:raise ValueError('installed file changed after deployment; refusing overwrite')
            for row in manifest['files']:
                if row['before'] is not None and sha(backup/row['destination'])!=row['before']:
                    raise ValueError('rollback backup hash mismatch')
            for row in manifest['files']:
                dest=ROOT/row['destination']
                if row['before'] is None:dest.unlink(missing_ok=True)
                else:
                    src=backup/row['destination']
                    if sha(src)!=row['before']:raise ValueError('rollback backup hash mismatch')
                    replace(src,dest)
            print(json.dumps(dict(rolled_back=str(backup),services_started=False)));return
        backup=Path.home()/'.local/state/rinbo-deploy-backups'/('sim2real-'+time.strftime('%Y%m%d-%H%M%S'));backup.mkdir(parents=True,exist_ok=False)
        manifest=dict(files=[],services_started=False)
        for source,destination in FILES.items():
            dest=ROOT/destination
            if dest.exists():
                previous=backup/destination;previous.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(dest,previous)
            manifest['files'].append(dict(destination=destination,before=sha(dest),after=sha(ROOT/source)))
        (backup/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        try:
            for source,destination in FILES.items():replace(ROOT/source,ROOT/destination)
            after=standard.read()
            if differences(control_values(before),control_values(after)):raise RuntimeError('native parameter drift during install')
        except BaseException:
            for row in manifest['files']:
                dest=ROOT/row['destination']
                if row['before'] is None:dest.unlink(missing_ok=True)
                else:replace(backup/row['destination'],dest)
            raise
        print(json.dumps(dict(installed=True,loaded=False,backup=str(backup),native_parameters_unchanged=True)))

if __name__=='__main__':main()

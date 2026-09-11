#!/usr/bin/env python3
"""Atomically install reviewed FSM/Bridge files; never start/stop a process.

Run only after the offline tests recorded in standing_handoff_20260911 pass.
Panel Python files are installed separately by deploy_local_panel_update.py.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import time

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT/'docs/diagnostics/standing_handoff_20260911'
FSM = ('rinbo_cali', 'rinbo_standing', 'rinbo_tripod', 'rinbo_manual')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    sources = {('rinbo_fsm', name): Path('/tmp/rinbo-fsm-recorder-v2-build')/name for name in FSM}
    sources['rinbo_ros_bridge', 'rinbo_ros_bridge'] = Path('/tmp/rinbo-power-handoff-build/rinbo_ros_bridge')
    source_hashes = {str(p.relative_to(ROOT)): sha(p) for directory in
                     ('src/rinbo_fsm/src', 'src/rinbo_ros_bridge/src')
                     for p in (ROOT/directory).iterdir() if p.is_file()}
    assert b'standing-handoff-v3' in sources['rinbo_fsm','rinbo_standing'].read_bytes()
    assert b'BRIDGE LOOP DELAY' in sources['rinbo_ros_bridge','rinbo_ros_bridge'].read_bytes()
    for name in FSM:
        assert b'max_graph_validation_s=' in sources['rinbo_fsm',name].read_bytes()
    for (package, name), path in sources.items():
        installed = ROOT/'install'/package/'lib'/package/name
        expected = ROOT/'build'/package/name
        if installed.resolve() != expected:
            raise RuntimeError(f'Overlay path changed; review {installed}')
    # Deployment gate only: do not overwrite an artifact currently in use.
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal(): continue
        try: name = Path(os.readlink(proc/'exe')).name.removesuffix(' (deleted)')
        except OSError: continue
        if name in (*FSM, 'rinbo_ros_bridge'):
            raise RuntimeError(f'Active native executable PID {proc.name}; no files changed, no signal sent')
    manifest = dict(version='standing-handoff-v3-20260911', service_restarted=False,
                    processes_signalled=[], source_sha256=source_hashes, files=[])
    if not args.apply:
        print(json.dumps(dict(apply=False, artifacts={str(p):sha(p) for p in sources.values()}))); return
    backup = Path.home()/'.local/state/rinbo-deploy-backups'/time.strftime('%Y%m%d-%H%M%S-standing-handoff')
    backup.mkdir(parents=True, exist_ok=False)
    manifest['backup'] = str(backup)
    for (package,name), src in sources.items():
        dst = ROOT/'build'/package/name
        entry = dict(path=str(dst),before_sha256=sha(dst),sha256=sha(src))
        shutil.copy2(dst,backup/name)
        tmp = dst.with_name(dst.name+'.handoff-'+str(os.getpid()))
        shutil.copy2(src,tmp); os.replace(tmp,dst)
        assert sha(dst) == entry['sha256']
        manifest['files'].append(entry)
    (backup/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    (EVIDENCE/'deployment.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))


if __name__ == '__main__':
    main()

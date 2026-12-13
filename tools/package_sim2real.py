#!/usr/bin/env python3
"""Create a versioned review/training archive; never deploy or switch services."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=Path('/home/jetson/redrhex_models/releases/sim2real-20260911-v1.tar.gz'));a=parser.parse_args()
    if a.output.exists():raise SystemExit('versioned archive already exists; choose a new --output')
    paths=[]
    for directory in ('tools/sim2real','training/encoder_only','tests/sim2real','docs/diagnostics/sim2real_20260911','src/rinbo_control/rinbo_control','config/parameter_baselines'):
        paths += [p for p in (ROOT/directory).rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.name != 'package-result.json']
    for name in ('tools/sim2real_cli.py','tools/deploy_sim2real.py','tools/package_sim2real.py','tools/parameter_baseline.py','docs/SIM2REAL_ENCODER_ONLY_20260911.md','docs/IMPORTANT_PARAMETER_BASELINE.md','docs/redrhex_sim2real_sbrio.md','src/redrhex_rl_controller/README.md','src/redrhex_rl_controller/redrhex_rl_controller/observation_builder.py','src/redrhex_rl_controller/redrhex_rl_controller/rl_controller_node.py','src/rinbo_fsm/src/motion_effort.hpp','src/rinbo_fsm/src/control_velocity.hpp'):
        paths.append(ROOT/name)
    paths.append(ROOT/'tools/rslip_panel_server.sh')
    entries={str(p.relative_to(ROOT)):p.read_bytes() for p in sorted(set(paths))}
    model_dir=Path('/home/jetson/redrhex_models/legacy-20260618-fbcde81')
    for name in ('policy.onnx','manifest.json'):entries['models/legacy-20260618-fbcde81/'+name]=(model_dir/name).read_bytes()
    entries['workspace-changes.patch']=subprocess.check_output(['git','diff','--binary'],cwd=ROOT)
    manifest=dict(schema='rinbo.sim2real.review-package.v1',base_git_sha='600291890049f0d3e3c6550d2e6ae49b541301d4',
                  archive_creation_deploys=False,archive_creation_restarts_services=False,
                  deployment_evidence='docs/diagnostics/sim2real_20260911/publication/runtime-summary.json',
                  motor_eligible=False,encoder_actor_weights_present=False,
                  native_target_binary_arch='aarch64; rebuild on training workstation',
                  files={name:hashlib.sha256(raw).hexdigest() for name,raw in entries.items()})
    entries['PACKAGE_MANIFEST.json']=(json.dumps(manifest,indent=2)+'\n').encode()
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with tarfile.open(a.output,'w:gz') as archive:
        for name,raw in entries.items():
            info=tarfile.TarInfo(name);info.size=len(raw);info.mode=0o644;archive.addfile(info,io.BytesIO(raw))
    # Re-read every artifact after packaging; archive creation alone isn't verification.
    with tarfile.open(a.output,'r:gz') as archive:
        for name,expected in manifest['files'].items():
            if hashlib.sha256(archive.extractfile(name).read()).hexdigest()!=expected:raise RuntimeError('archive content hash mismatch '+name)
    digest=hashlib.sha256(a.output.read_bytes()).hexdigest()
    a.output.with_suffix(a.output.suffix+'.sha256').write_text(digest+'  '+a.output.name+'\n')
    print(json.dumps(dict(archive=str(a.output),sha256=digest,files=len(entries),bytes=a.output.stat().st_size),indent=2))

if __name__=='__main__':main()

"""Offline audit/replay of the exact native rig adapter. Never imports ROS.

Replay expectations must come from the training computer, not this adapter.
A passing replay establishes software parity on those samples, not physics.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.sim2real import native_worker as W

SCHEMA = 'rinbo_rig_replay_v1'
SITE = Path.home()/'redrhex_site/rinbo_fsm_disabled_leg.yaml'
SOURCE_FILES = (
    'tools/sim2real/native_worker.py',
    'src/redrhex_rl_controller/redrhex_rl_controller/action_decoder.py',
    'src/redrhex_rl_controller/redrhex_rl_controller/redrhex_contract.py',
    'src/rinbo_fsm/src/rinbo_policy.cpp',
    'src/rinbo_fsm/src/policy_target.hpp',
    'src/rinbo_fsm/src/control_velocity.hpp',
    'src/rinbo_fsm/src/motion_effort.hpp',
)


def runtime_contract(record, site=SITE):
    import yaml
    site_bytes=Path(site).read_bytes()
    config=yaml.safe_load(site_bytes)
    return dict(model_id=record['id'], model_sha256=record['sha256'],
        model_contract=record['contract'],
        source_sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in SOURCE_FILES},
        native_binary_sha256=hashlib.sha256((ROOT/'install/rinbo_fsm/lib/rinbo_fsm/rinbo_policy').read_bytes()).hexdigest(),
        site_sha256=hashlib.sha256(site_bytes).hexdigest(), site_revision=config['revision'],
        disabled_legs=config['disabled_legs'], native_parameters=config['parameters']['rinbo_tripod_rslip'],
        native_order=['L1','L2','L3','R1','R2','R3'], policy_order=['R1','R2','R3','L1','L2','L3'],
        counts_per_rad=W.COUNTS_PER_RAD, control_dt_s=W.C.CONTROL_DT,
        position_origin='first native sample anchored to INIT_MAIN_DRIVE_POS; not measured URDF alignment',
        initial_policy_position_rad=W.C.INIT_MAIN_DRIVE_POS,
        action_history='two inference lag; cleared at vx=0',
        phase_clock='fixed 0.008 s per inference; reset at vx=0',
        command=dict(vx='0 or (0.1,0.45] m/s requested; not measured chassis speed', vy=0, wz=0),
        observations={k:list(v) for k,v in W.C.OBSERVATION_SLICES.items()},
        fixture_assumptions=dict(base_lin_vel=[0]*3,base_ang_vel=[0]*3,
            projected_gravity=[0,-1,0],abad_position=[0]*6,abad_velocity=[0]*6),
        actuation='semantic main velocity -> native counts PD/PWM + startup/stop envelope + final native leg mask; ABAD held at Standing targets',
        mask_semantics='native output masked; measured main encoders retained in observation; training mask equivalence unverified',
        unresolved=['weight-specific training source/config/golden trajectory',
            'Standing origin vs training joint pose', 'body/ABAD feedback assumed',
            'actuator dynamics, delay/noise, ground contact and friction not identified'],
        physical_equivalence_verified=False)


class ZeroSession:
    def get_inputs(self):
        return [SimpleNamespace(name='obs')]

    def run(self, *_):
        return [np.zeros((1,12),dtype=np.float32)]


def audit(record=None, site=SITE):
    record=record or W.PolicyLibrary().selected()
    session=W.load_model(record)
    result=W.diagnose(session,record)
    actual=W.RigPolicy(session, capture=True)
    zero=W.RigPolicy(ZeroSession())
    differences=[]
    # Same observations and decoder state, changing only the network action.
    # Synthetic fixed rig probe is explicitly not a simulator trajectory.
    for i in range(256):
        t=1+i*W.C.CONTROL_DT
        vx=.2 if 16<=i<240 else 0.
        counts=np.array([1,1,0,-1,-1,-1])*i*25.
        velocities=np.array([1,1,0,-1,-1,-1])*100.
        packet=(i+1,t,*counts,*velocities)
        a=actual.infer(packet,t,vx)
        b=zero.infer(packet,t,vx)
        differences.append((np.array(a[4:10])-b[4:10])/W.COUNTS_PER_RAD)
    result['runtime']=runtime_contract(record,site)
    result['action_influence']=dict(scope='256 synthetic rig inputs; network vs zero actions, before native mask/ramp/PWM',
        native_order=['L1','L2','L3','R1','R2','R3'],
        max_abs_velocity_difference_rad_s=np.abs(differences).max(axis=0).tolist(),
        note='Nonzero means RL changes the requested target on these inputs; not walking performance.')
    result['simulation_parity']='pending_training_vectors'
    result['physical_equivalence_verified']=False
    return result


def load_vectors(path, model_sha256):
    """Fixed numeric shapes, finite data, and explicit independent provenance."""
    if Path(path).stat().st_size>64*1024*1024:
        raise ValueError('replay file exceeds 64 MiB')
    # Bound uncompressed size too, before numpy allocates compressed arrays.
    import zipfile
    with zipfile.ZipFile(path) as archive:
        if sum(info.file_size for info in archive.infolist())>64*1024*1024:
            raise ValueError('expanded replay exceeds 64 MiB')
    with np.load(path,allow_pickle=False) as archive:
        meta=json.loads(str(archive['metadata'].item()))
        if meta.get('schema')!=SCHEMA or meta.get('model_sha256')!=model_sha256:
            raise ValueError('replay schema/model SHA256 mismatch')
        if meta.get('producer')!='training_simulator' or not meta.get('training_revision'):
            raise ValueError('expected outputs must be exported by training_simulator with training_revision')
        if meta.get('profile')!='legacy56-rig-relative':
            raise ValueError('replay requires the fixed suspended rig profile')
        vectors={k:archive[k] for k in ('native_observation','vx','episode_start',
            'expected_policy_input','expected_raw_action','expected_raw_target_counts_s')}
    n=len(vectors['vx'])
    if not 128<=n<=20000:
        raise ValueError('replay requires 128..20000 ordered samples')
    widths=dict(native_observation=14,vx=None,episode_start=None,
        expected_policy_input=56,expected_raw_action=12,expected_raw_target_counts_s=6)
    for key,width in widths.items():
        a=vectors[key]
        if a.shape!=((n,) if width is None else (n,width)) or a.dtype.kind not in 'fibu' or not np.isfinite(a).all():
            raise ValueError('invalid replay shape/type/finite values: '+key)
    starts=vectors['episode_start']
    if not starts[0] or not np.isin(starts,[0,1]).all():
        raise ValueError('replay must start at an episode boundary with boolean reset markers')
    vx=vectors['vx']
    if not (((vx==0)|((vx>.1)&(vx<=.45))).all() and (vx==0).any() and (vx>0).any()):
        raise ValueError('replay must cover idle and supported forward commands')
    previous=None
    for i,row in enumerate(vectors['native_observation']):
        if row[0]<1 or row[0]!=int(row[0]) or row[1]<0:
            raise ValueError('invalid replay sequence/time')
        if starts[i]:previous=None
        if previous is not None and (row[0]<=previous[0] or row[1]<=previous[1]):
            raise ValueError('replay sequence/time must increase within each episode')
        previous=row
    return meta,vectors


def compare(path, record=None):
    record=record or W.PolicyLibrary().selected()
    meta,vectors=load_vectors(path,record['sha256'])
    session=W.load_model(record)
    runner=None
    fields={name:[] for name in ('policy_input','raw_action','raw_target_counts_s')}
    for i,packet in enumerate(vectors['native_observation']):
        if vectors['episode_start'][i]:runner=W.RigPolicy(session,capture=True)
        runner.infer(packet,float(packet[1]),float(vectors['vx'][i]))
        for key in fields:fields[key].append(runner.last_step[key])
    tolerances=dict(policy_input=1e-6,raw_action=1e-5,raw_target_counts_s=.02)
    results={}
    for key,rows in fields.items():
        values=np.array(rows);expected=vectors['expected_'+key]
        error=np.abs(values-expected)
        mismatch=error>tolerances[key]
        first=np.argwhere(mismatch)
        results[key]=dict(passed=not bool(mismatch.any()),max_abs_error=float(error.max()),
            atol=tolerances[key],first_mismatch=(first[0].tolist() if len(first) else None))
        if key=='policy_input' and len(first):
            channel=int(first[0,1])
            results[key]['first_observation_field']=next(name for name,(start,end) in W.C.OBSERVATION_SLICES.items() if start<=channel<end)
    return dict(scope='independent provided vectors vs actual native rig worker; targets before native envelope/mask',
        passed=all(value['passed'] for value in results.values()),samples=len(vectors['vx']),
        producer_declaration=meta,model_sha256=record['sha256'],
        vectors_sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest(),fields=results,
        physical_equivalence_verified=False,
        limitation='Producer provenance is a declaration; passing samples do not certify simulator physics, native PWM or all possible inputs.')


def feedback(path):
    """Summarize existing native POLICY TRACE records, never start a recorder."""
    rows=[]
    with Path(path).open() as stream:
        for line in stream:
            if 'POLICY TRACE ' in line:line=line.split('POLICY TRACE ',1)[1]
            elif not line.lstrip().startswith('{'):continue
            try:row=json.loads(line)
            except json.JSONDecodeError:
                raise ValueError('invalid/truncated trace JSON; use a complete log')
            if 'main_raw_counts' not in row:continue
            for key in ('main_raw_counts','target_counts','target_counts_s','pwm'):
                a=np.asarray(row[key],dtype=float)
                if a.shape!=(6,) or not np.isfinite(a).all():raise ValueError('invalid trace '+key)
            for key in ('updated_s','max_pwm','clip_fraction'):
                if not isinstance(row[key],(float,int)) or not np.isfinite(row[key]):raise ValueError('invalid trace '+key)
            if type(row['motor_authority']) is not bool or type(row['policy_computing']) is not bool:
                raise ValueError('trace must contain actual boolean authority/computing fields')
            if rows and (row['session']!=rows[0]['session'] or row['updated_s']<=rows[-1]['updated_s']):
                raise ValueError('provide one session in increasing time order')
            rows.append(row)
    if len(rows)<2:raise ValueError('at least two complete POLICY TRACE samples required')
    active=[row for row in rows if row['motor_authority']]
    legs=[]
    for i,name in enumerate(['L1','L2','L3','R1','R2','R3']):
        errors=np.array([r['target_counts'][i]-r['main_raw_counts'][i] for r in active])
        legs.append(dict(leg=name,
            measured_travel_counts=rows[-1]['main_raw_counts'][i]-rows[0]['main_raw_counts'][i],
            target_travel_counts=rows[-1]['target_counts'][i]-rows[0]['target_counts'][i],
            active_tracking_rmse_counts=float(np.sqrt(np.mean(errors**2))) if len(errors) else None,
            active_tracking_max_abs_counts=float(np.abs(errors).max()) if len(errors) else None,
            max_abs_pwm=max(abs(r['pwm'][i]) for r in rows),
            pwm_at_cap_samples=sum(r['max_pwm']>0 and abs(r['pwm'][i])>=r['max_pwm'] for r in active)))
    return dict(scope='recorded native output/encoder evidence; no new hardware operation',
        session=rows[0]['session'],samples=len(rows),duration_s=rows[-1]['updated_s']-rows[0]['updated_s'],
        max_trace_gap_s=max(b['updated_s']-a['updated_s'] for a,b in zip(rows,rows[1:])),
        authority_samples=len(active),computing_and_authority_samples=sum(r['policy_computing'] for r in active),
        clip_fraction_max=max(r['clip_fraction'] for r in rows),legs=legs,
        first_fault=next((r['first_fault'] for r in rows if r.get('first_fault')),None),
        physical_equivalence_verified=False,
        limitation='Trace is about 10 Hz, not every control tick. Travel includes all recorded states. No measured chassis speed or training trajectory; PWM at cap and tracking error are diagnostic evidence, not pass/fail thresholds.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=['audit','compare','feedback'])
    parser.add_argument('--vectors',type=Path)
    parser.add_argument('--recording',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.operation=='compare' and not args.vectors:parser.error('compare requires --vectors')
    if args.operation=='feedback' and not args.recording:parser.error('feedback requires --recording')
    result=(audit() if args.operation=='audit' else compare(args.vectors)
            if args.operation=='compare' else feedback(args.recording))
    W.atomic_json(args.output,result)
    print(json.dumps(dict(report=str(args.output),passed=result.get('passed'),
        simulation_parity=result.get('simulation_parity'),physical_equivalence_verified=False),ensure_ascii=False))
    return 0 if result.get('passed',True) else 2


if __name__=='__main__':
    try:
        raise SystemExit(main())
    except (ValueError,OSError,KeyError,TypeError) as exc:
        print('Sim2Real audit failed: '+str(exc),file=sys.stderr)
        raise SystemExit(1)

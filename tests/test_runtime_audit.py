"""Replay checks are offline; generated fixtures only test the verifier itself."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.sim2real import runtime_audit as A


@pytest.fixture
def vectors(tmp_path,monkeypatch):
    record=A.W.PolicyLibrary().builtin()
    monkeypatch.setattr(A.W,'load_model',lambda _:A.ZeroSession())
    runner=A.W.RigPolicy(A.ZeroSession(),capture=True)
    data={k:[] for k in ['native_observation','vx','episode_start',
        'expected_policy_input','expected_raw_action','expected_raw_target_counts_s']}
    for i in range(256):
        start=i in (0,128)
        if start:runner=A.W.RigPolicy(A.ZeroSession(),capture=True)
        packet=(i%128+1,(i%128)*.008,*([float(i)]*6),*([0.]*6))
        vx=.2 if 8<i%128<120 else 0.
        runner.infer(packet,packet[1],vx)
        data['native_observation'].append(packet)
        data['vx'].append(vx);data['episode_start'].append(start)
        for name in ('policy_input','raw_action','raw_target_counts_s'):
            data['expected_'+name].append(runner.last_step[name])
    arrays={k:np.asarray(v) for k,v in data.items()}
    arrays['metadata']=np.array(json.dumps(dict(schema=A.SCHEMA,producer='training_simulator',
        training_revision='synthetic-verifier-unit-test-only',profile='legacy56-rig-relative',model_sha256=record['sha256'])))
    return tmp_path/'vectors.npz',arrays,record


def test_replay_round_trip_is_only_software_evidence(vectors):
    path,data,record=vectors;np.savez(path,**data)
    result=A.compare(path,record)
    assert result['passed'] and result['samples']==256
    assert result['physical_equivalence_verified'] is False


@pytest.mark.parametrize('field,column',[
    ('expected_policy_input',44),('expected_raw_action',1),('expected_raw_target_counts_s',0)])
def test_reports_first_divergence_instead_of_passing(vectors,field,column):
    path,data,record=vectors
    data[field][37,column]+=1
    np.savez(path,**data)
    result=A.compare(path,record)
    assert not result['passed']
    detail=result['fields'][field.removeprefix('expected_')]
    assert detail['first_mismatch']==[37,column]
    if field=='expected_policy_input':assert detail['first_observation_field']=='last_actions'


@pytest.mark.parametrize('damage', ['hash','producer','nan','shape','reset','time','command','no_forward'])
def test_invalid_evidence_rejected(vectors,damage):
    path,data,record=vectors
    if damage in ('hash','producer'):
        m=json.loads(str(data['metadata'].item()))
        m['model_sha256' if damage=='hash' else 'producer']='wrong'
        data['metadata']=np.array(json.dumps(m))
    elif damage=='nan':data['expected_raw_action'][1,1]=np.nan
    elif damage=='shape':data['expected_policy_input']=data['expected_policy_input'][:,:55]
    elif damage=='reset':data['episode_start'][0]=False
    elif damage=='time':data['native_observation'][10,1]=0
    elif damage=='command':data['vx'][11]=.8
    elif damage=='no_forward':data['vx'][:]=0
    np.savez(path,**data)
    with pytest.raises(ValueError):A.compare(path,record)


def test_capture_does_not_change_live_outputs_or_history():
    captured=A.W.RigPolicy(A.ZeroSession(),capture=True)
    live=A.W.RigPolicy(A.ZeroSession())
    for i in range(150):
        packet=(i+1,1+i*.008,*([i*10.]*6),*([100.]*6))
        vx=.2 if 5<i<130 else 0.
        assert captured.infer(packet,packet[1],vx)==live.infer(packet,packet[1],vx)
        np.testing.assert_array_equal(captured.previous,live.previous)
    assert live.last_step is None


def test_per_channel_saturation_is_reported_not_called_qualified():
    class Saturated(A.ZeroSession):
        def run(self,*_):return [np.array([[2,-3,0,0,0,0,0,0,0,0,0,0]],dtype=np.float32)]
    result=A.W.diagnose(Saturated(),A.W.PolicyLibrary().builtin())
    assert result['saturation_per_channel']==[1,1,0,0,0,0,0,0,0,0,0,0]
    assert result['warnings']
    assert result['raw_action_min'][1]==-3


def test_feedback_uses_actual_authority_and_preserves_mask_evidence(tmp_path):
    path=tmp_path/'trace.log'
    rows=[]
    for i in range(3):
        rows.append(dict(session='a'*32,updated_s=1+i*.1,max_pwm=500,clip_fraction=1,
            main_raw_counts=[i,i,0,-i,-i,-i],target_counts=[i+2,i+2,0,-i-2,-i-2,-i-2],
            target_counts_s=[1,1,0,-1,-1,-1],pwm=[500,100,0,-100,-100,-100],
            motor_authority=i>0,policy_computing=True,first_fault=''))
    path.write_text('\n'.join('[INFO] POLICY TRACE '+json.dumps(r) for r in rows))
    result=A.feedback(path)
    assert result['authority_samples']==result['computing_and_authority_samples']==2
    assert result['legs'][0]['active_tracking_rmse_counts']==2
    assert result['legs'][0]['pwm_at_cap_samples']==2
    assert result['legs'][2]['max_abs_pwm']==0
    assert not result['physical_equivalence_verified']
    rows[2]['session']='b'*32
    path.write_text('\n'.join(json.dumps(r) for r in rows))
    with pytest.raises(ValueError,match='one session'):A.feedback(path)

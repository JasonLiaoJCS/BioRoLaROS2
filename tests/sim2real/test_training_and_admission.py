import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import pytest
import torch
from training.encoder_only.model import Actor,ActorCritic
from training.encoder_only.runtime import EncoderActor
from training.encoder_only.export import export
from training.encoder_only.train import update
from tools.sim2real.core import sha

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/rinbo_control'))
sys.path.insert(0,str(ROOT/'src/redrhex_rl_controller'))
torch.set_num_threads(1)


def test_encoder_actor_onnx_export_runtime_and_no_future_leak(tmp_path):
    torch.manual_seed(3);model=Actor().eval();h=torch.randn(1,32,30);cmd=torch.tensor([[.22,0,0]])
    with torch.no_grad():
        before=model.encoder.forward_sequence(h)
        changed=h.clone();changed[:,20:]+=10
        after=model.encoder.forward_sequence(changed)
        torch.testing.assert_close(before[:,:20],after[:,:20])
    path=tmp_path/'fixture-only.onnx'
    torch.onnx.export(model,(h,cmd),str(path),input_names=['encoder_history','command'],output_names=['actions'],opset_version=17)
    sidecar=tmp_path/'manifest.json';sidecar.write_text(json.dumps(dict(sha256=sha(path),contract=json.loads((ROOT/'training/encoder_only/contract.json').read_text()),quality='synthetic_test_only',motor_eligible=False)))
    runtime=EncoderActor(path,sidecar)
    with torch.no_grad():expected=model(h,cmd).numpy()
    np.testing.assert_allclose(runtime.infer(h.numpy(),cmd.numpy()),expected,atol=1e-5,rtol=1e-4)
    with pytest.raises(ValueError):runtime.infer(h.numpy().reshape(1,-1),cmd.numpy())
    with pytest.raises(ValueError):runtime.infer(h.numpy(),np.zeros((1,3),dtype=np.float64))


def test_export_rejects_random_checkpoint_as_trained(tmp_path):
    p=tmp_path/'fixture.pt';torch.save(dict(actor=Actor().state_dict(),origin='synthetic_test_only',iteration=0),p)
    with pytest.raises(ValueError,match='real encoder-only'):export(p,tmp_path/'out')
    assert not (tmp_path/'out').exists()


def test_ppo_update_backpropagates_without_privileged_actor_input():
    model=ActorCritic(36);optimizer=torch.optim.Adam(model.parameters(),lr=.001)
    h=torch.randn(4,2,32,30);cmd=torch.randn(4,2,3);critic=torch.randn(4,2,36)
    with torch.no_grad():
        dist=model.distribution(h.flatten(0,1),cmd.flatten(0,1));act=dist.sample().reshape(4,2,12);logp=dist.log_prob(act.flatten(0,1)).sum(-1).reshape(4,2)
        value=model.critic(critic).squeeze(-1)
    old=model.actor.actor[-2].weight.detach().clone()
    data=dict(history=h,command=cmd,critic=critic,ready=torch.ones(4,2,dtype=torch.bool),action=act,logprob=logp,value=value,reward=torch.randn(4,2),done=torch.zeros(4,2))
    loss=update(model,optimizer,data,torch.zeros(2));assert np.isfinite(loss)
    assert not torch.equal(old,model.actor.actor[-2].weight)


def test_native_rl_start_fails_before_ros_or_runtime_binding():
    from rinbo_control.rl_operations import operate
    status,code,data=operate('RLStart',ROOT)
    assert status=='rejected' and code==20 and data['motor_authority'] is False
    assert data['native_rl_transport']=='not_implemented'
    status,code,data=operate('RLNormalStop',ROOT)
    assert status=='already_satisfied' and not data['motor_authority']


def test_legacy_command_deadman_and_measured_abad_not_overwritten():
    from redrhex_rl_controller.observation_builder import ObservationBuilder
    b=ObservationBuilder({'abad_feedback_source':'joint_states'})
    assert b.external_command_stop_reason(1.,.25)
    msg=SimpleNamespace(linear=SimpleNamespace(x=.22,y=0),angular=SimpleNamespace(z=0))
    b.update_cmd_vel(msg,now_s=1.)
    assert b.external_command_stop_reason(1.1,.25) is None
    assert b.external_command_stop_reason(1.25,.25)
    np.testing.assert_array_equal(b.cmd_vel,[0,0,0])
    b.joint_pos.update(dict(zip(b.abad_joint_names,[.1]*6)))
    b.update_commanded_abad_position(np.ones(6)*.4,2.)
    np.testing.assert_allclose(b.get_abad_positions(),[.1]*6)


def test_legacy_rate_and_boundary_archived_contract():
    # The archive proves default code semantics, not which checkpoint used them.
    from tools.sim2real.legacy_parity import compare
    report=compare(ROOT)
    modes={tuple(r['command']):r['mode'] for r in report['rows']}
    assert modes[(.1,0,0)]==4 and modes[(.22,0,0)]==0
    assert report['weight_specific_parity']=='unknown'
    assert report['main_max_error']>0 # discrepancy is visible, never relabeled parity success


def test_rl_prepare_is_cpu_only_and_reports_native_snapshot():
    from rinbo_control.rl_operations import operate
    status,code,data=operate('RLPrepare',ROOT,{'readiness':'test_fixture'})
    assert status=='completed' and code==0
    assert data['native_state']=={'readiness':'test_fixture'}
    assert data['verdict']['loadable'] and not data['verdict']['motor_eligible']
    assert not data['resident_policy_loaded'] and not data['motor_authority']
    assert data['mask']['source']=='/home/jetson/redrhex_site/rinbo_fsm_disabled_leg.yaml'


def test_panel_rl_resolves_workspace_separately_from_state_directory(tmp_path):
    import threading
    from rinbo_control.panel_server import Controller
    controller=SimpleNamespace(lock=threading.RLock(),epoch='fixture',
                               native=SimpleNamespace(root=tmp_path),
                               observed_status=lambda: {'readiness':'fixture'})
    request=dict(protocol=1,request_id='f'*32,action='RLStatus',
                 sbrio_ip='127.0.0.1',orin_ip='127.0.0.1',ros_domain_id=223)
    response=Controller.submit(controller,request)
    assert response['status']=='completed',response
    from tools.sim2real.core import MaskSnapshot
    assert response['data']['mask']['revision']==MaskSnapshot.read().revision
    assert not response['data']['motor_authority']
    assert not list(tmp_path.iterdir())

"""CPU export of an existing V13 student; never grants motor authority."""
from __future__ import annotations
import argparse
import copy
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


def main():
    import numpy as np
    import onnx
    import torch
    from tensordict import TensorDict
    from rsl_rl.modules import ActorCritic
    from scripts.rsl_rl.spring_run_v13_energy import protocol as p

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evaluation-request', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    req = json.loads(args.evaluation_request.read_text())
    p.validate_request(req)
    if req['stage'] != 'D4' or req['operation'] != 'evaluate':
        raise ValueError('Expected source-bound D4 evaluation request')
    cp = torch.load(p.verify(req['parent']), map_location='cpu', weights_only=False)
    p.validate_checkpoint(cp, req)
    cfg = json.loads(p.verify(cp['resolved_config']).read_text())
    settings = dict(cfg['agent']['policy']); settings.pop('class_name')
    torch.set_num_threads(1)
    obs = TensorDict({'policy':torch.zeros(1,50), 'history':torch.zeros(1,400),
                      'teacher':torch.zeros(1,530)}, batch_size=[1])
    policy = ActorCritic(obs, cfg['agent']['obs_groups'], 6, **settings).cpu().eval()
    policy.load_state_dict(cp['model_state_dict'], strict=True)
    if policy.actor_obs_normalizer.eps != .01:
        raise ValueError('Normalizer contract changed')
    if cp['control'] != {'alpha':1.,'independent':0.,'energy_weight':1.}:
        raise ValueError('Only this autonomous tripod-projected control is supported')
    env_cfg = cfg['env']
    signs = env_cfg['leg_direction_multiplier']
    assert signs == [-1.,-1.,-1.,1.,1.,1.]

    class Export(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.normalizer = copy.deepcopy(policy.actor_obs_normalizer)
            self.actor = copy.deepcopy(policy.actor)
            self.register_buffer('signs',torch.tensor(signs,dtype=torch.float32))

        def forward(self, observation):
            actions = self.actor(self.normalizer(observation.clamp(-100,100))).clamp(-1,1)
            a = actions[:,[1,2,4]].mean(1,keepdim=True)
            b = actions[:,[0,3,5]].mean(1,keepdim=True)
            projected = torch.cat((b,a,a,b,a,b),dim=1)
            return actions, 11.25*(1+projected)*self.signs

    model = Export().eval()
    out = args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    graph = out/f'student_D4_{cp["updates"]}.onnx'
    torch.onnx.export(model,torch.zeros(1,450),str(graph),opset_version=17,
        input_names=['observation'],output_names=['actions','drive_velocity_rad_s'],
        dynamo=False,do_constant_folding=True)
    metadata = {'schema':'redrhex.v13.student-handoff.v1','checkpoint_sha256':req['parent']['sha256'],
        'student_updates':str(cp['updates']),'hardware_ready':'false','observation_layout':'current50 + previous8x50 newest-first',
        'action_order':'RM,RF,RR,LR,LM,LF','normalization':'embedded (x-mean)/(std+0.01)',
        'control_hz':'60','tripod_projection':'[mean(0,3,5),mean(1,2,4),mean(1,2,4),mean(0,3,5),mean(1,2,4),mean(0,3,5)]'}
    graph_proto=onnx.load(graph)
    onnx.helper.set_model_props(graph_proto,metadata)
    onnx.checker.check_model(graph_proto)
    onnx.save(graph_proto,graph)

    rng=np.random.default_rng(2531)
    mean=policy.actor_obs_normalizer._mean.detach().numpy()
    std=policy.actor_obs_normalizer._std.detach().numpy()
    x=np.clip(np.concatenate((np.zeros((1,450)),rng.normal(size=(256,450))*std+mean,
        rng.uniform(-1,1,size=(64,450)),np.full((1,450),100),np.full((1,450),-100))),-100,100).astype(np.float32)
    with torch.no_grad():
        batch=torch.from_numpy(x)
        original=policy.act_inference(TensorDict({'policy':batch[:,:50],'history':batch[:,50:]},batch_size=[len(x)]))
        expected_actions=original.clamp(-1,1)
        expected_drive=p.target_velocity(original,torch.zeros_like(original),alpha=1.,independent=0.)*torch.tensor(signs)
        actual=model(batch)
        torch.testing.assert_close(actual[0],expected_actions,atol=0,rtol=0)
        torch.testing.assert_close(actual[1],expected_drive,atol=2e-6,rtol=1e-6)
    np.savez_compressed(out/'parity_vectors.npz',observation=x,
        actions=expected_actions.numpy(),drive_velocity_rad_s=expected_drive.numpy())
    (out/'resolved_config.json').write_text(json.dumps(cfg,indent=2)+'\n')
    source_refs=[p.binding(Path(__file__)),p.binding(args.evaluation_request),req['parent'],cp['resolved_config']]
    source_dir=out/'source_reference';source_dir.mkdir()
    for rel in ['scripts/rsl_rl/spring_run_v13/environment.py','scripts/rsl_rl/spring_run_v13/protocol.py',
        'source/RedRhex/RedRhex/tasks/direct/redrhex/redrhex_spring_run_v2_env.py',
        'source/RedRhex/RedRhex/tasks/direct/redrhex/redrhex_env.py',
        'source/RedRhex/RedRhex/tasks/direct/redrhex/spring_run_v2_objective.py']:
        src=ROOT/rel;dest=source_dir/src.name;dest.write_bytes(src.read_bytes());source_refs.append(p.binding(src))
    manifest={'schema':metadata['schema'],'model':p.binding(graph),'checkpoint':req['parent'],
        'student_updates':cp['updates'],'training_hours_approx':3,'control_hz':60,
        'input':{'name':'observation','shape':[1,450],'dtype':'float32'},
        'outputs':[{'name':'actions','shape':[1,6],'range':[-1,1]},
                   {'name':'drive_velocity_rad_s','shape':[1,6],'range':[-22.5,22.5]}],
        'history':{'previous_frames':8,'frame_size':50,'order':'newest first; excludes current','reset':'zeros'},
        'normalization_embedded':True,'normalization_epsilon':.01,
        'leg_order':['RM','RF','RR','LR','LM','LF'],'joint_names':env_cfg['main_drive_joint_names'],
        'abad_joint_names':env_cfg['abad_joint_names'],'abad_rest_rad':[0.]*6,
        'main_velocity_observation_scale_rad_s':23.4,'abad_position_observation_scale_rad':env_cfg['abad_pos_scale'],
        'direction_signs':signs,'nominal_command':[.5,0.,0.],
        'native_body_frame_from_flu':'[x,y,z]_native = [x,z,-y]_FLU; verify actual sensor mounting',
        'root_initial_quaternion_wxyz':env_cfg['robot_cfg']['init_state']['rot'],
        'clock_requires':['main drive joint positions in simulator convention','six-foot contact estimate','startup/transition/governor state'],
        'hardware_ready':False,'production_acceptance_eligible':False,'nonpromotable':True,
        'blocking_unknowns':['Orin controller compatibility','linear velocity estimator','native frame and motor calibration','contact-aware gait clock reproduction','hardware readiness procedure'],
        'evaluation_limits':'Final student had no detected body-ground contact in 16 reused 20-second scenarios but all16 crossed low-height threshold; no hardware test.',
        'parity_scope':'Original CPU RSL-RL actor versus exported graph: synthetic/normalizer-distribution cases. No recorded exact policy-input stream was available.',
        'source_bindings':source_refs,'onnx_opset':17,'onnx_ir_version':graph_proto.ir_version,
        'export_versions':{'torch':torch.__version__,'onnx':onnx.__version__}}
    p.write(out/'manifest.json',manifest)
    print('EXPORTED',graph,flush=True)


if __name__=='__main__':main()

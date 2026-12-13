"""Execute archived Torch decoder methods on synthetic sequences, no simulator.

This diagnoses archived-code parity, NOT weight provenance or locomotion.
"""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import torch


def compare(root):
    import sys
    sys.path.insert(0,str(root/'src/redrhex_rl_controller'))
    from redrhex_rl_controller.action_decoder import ActionDecoder
    from redrhex_rl_controller import redrhex_contract as C
    historical=root/'docs/diagnostics/sim2real_20260911/historical/source/RedRhex/RedRhex/tasks/direct/redrhex'
    tree=ast.parse((historical/'redrhex_env.py').read_text())
    original=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RedrhexEnv')
    names={'_get_stage_value','_resolve_command_modes','_mask_actions_by_mode','_in_stance_phase','_apply_action'}
    cl=ast.ClassDef(name='ArchivedDecoder',bases=[],keywords=[],decorator_list=[],body=[n for n in original.body if isinstance(n,ast.FunctionDef) and n.name in names])
    namespace=dict(torch=torch,math=math)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[cl],type_ignores=[])),'archived-decoder','exec'),namespace)
    cfg={}
    tree=ast.parse((historical/'redrhex_env_cfg.py').read_text())
    base=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RedrhexEnvCfg')
    for node in base.body:
        if isinstance(node,(ast.Assign,ast.AnnAssign)):
            targets=node.targets if isinstance(node,ast.Assign) else [node.target]
            if node.value is None:continue
            try:value=eval(compile(ast.Expression(node.value),'archived-config','eval'),{'math':math,'__builtins__':{}},cfg)
            except (NameError,AttributeError,TypeError):continue
            for target in targets:
                if isinstance(target,ast.Name):cfg[target.id]=value
    cfg['debug_vis']=False;cfg['sim']=SimpleNamespace(dt=1/250)
    x=namespace['ArchivedDecoder']();x.cfg=SimpleNamespace(**cfg);x.num_envs=1;x.device='cpu';x._curriculum_stage=5
    x._main_drive_indices=list(range(6));x._abad_indices=list(range(6,12));x._damper_indices=list(range(12,18))
    x._direction_multiplier=torch.tensor(C.LEG_DIRECTION_MULTIPLIER)[None]
    x._main_drive_initial_pos=torch.tensor(C.INIT_MAIN_DRIVE_POS)[None]
    x._damper_initial_pos=torch.tensor(C.INIT_DAMPER_POS)[None]
    x.reference_projected_gravity=torch.tensor([[0.,-1.,0.]])
    x.projected_gravity=x.reference_projected_gravity.clone()
    x.leg_phase_offsets=torch.tensor([0,math.pi,math.pi,0,math.pi,0])
    x.stance_phase_start=-math.pi/6;x.stance_phase_end=math.pi/6
    x.stance_velocity=2*math.pi*.15;x.swing_velocity=2*math.pi*1.5
    x.external_control=False;x._mass_physical_randomized=True;x._friction_physical_randomized=True
    for name in ('_main_strength_scale_per_leg','_abad_strength_scale_per_leg'):setattr(x,name,torch.ones(1,6))
    for name in ('_mass_scale','_friction_scale'):setattr(x,name,torch.ones(1))
    for name in ('_lateral_state_time','_stand_pose_error','_lateral_gait_phase'):setattr(x,name,torch.zeros(1))
    for name in ('_lateral_fsm_state','_lateral_timeout_cooldown'):setattr(x,name,torch.zeros(1,dtype=torch.long))
    for name in ('_is_lateral_mode','_is_lateral_preparing','_lateral_ready'):setattr(x,name,torch.zeros(1,dtype=torch.bool))
    x._lateral_debug_counter=0;x._lateral_gait_freq=float(cfg.get('lateral_gait_frequency',1.))
    x.robot=SimpleNamespace(set_joint_velocity_target=lambda *a,**kw:None,set_joint_position_target=lambda *a,**kw:None)
    decoder=ActionDecoder();rows=[];rng=np.random.default_rng(42)
    for step in range(120):
        command=np.array(([0,0,0],[.1,0,0],[.22,0,0],[0,.3,0],[.3,.3,0],[0,0,.3])[(step//20)%6])
        q=np.array(C.INIT_MAIN_DRIVE_POS)+np.sin(step*.1+np.arange(6))
        a=rng.uniform(-2,2,12);phase=step*.008*2*math.pi
        x.joint_pos=torch.tensor(np.r_[q,np.zeros(12)][None],dtype=torch.float32)
        x.actions=torch.tensor(np.clip(a,-1,1)[None],dtype=torch.float32)
        x.commands=torch.tensor(command[None],dtype=torch.float32)
        x.gait_phase=torch.tensor([phase]);x.episode_length_buf=torch.tensor([step])
        x._apply_action()
        out=decoder.decode(a,q,np.zeros(6),command,np.array([0.,-1.,0.]),.008,phase)
        main=x._target_drive_vel[0].numpy();abad=x._target_abad_pos[0].numpy()
        rows.append(dict(step=step,command=command.tolist(),mode=int(x._mode_id[0]),archived_main=main.tolist(),deployment_main=out.target_main_drive_velocity.tolist(),archived_abad=abad.tolist(),deployment_abad=out.target_abad_position.tolist(),main_error=float(abs(main-out.target_main_drive_velocity).max()),abad_error=float(abs(abad-out.target_abad_position).max()),
                         semantic_main_error=float(abs(main-out.semantic_main_drive_velocity).max()),
                         semantic_abad_error=float(abs(abad-out.semantic_abad_position).max())))
    return dict(scope='synthetic_archived_stage5_code_only',weight_specific_parity='unknown',simulation_validation=False,main_max_error=max(r['main_error'] for r in rows),abad_max_error=max(r['abad_error'] for r in rows),
                semantic_main_max_error=max(r['semantic_main_error'] for r in rows),
                semantic_abad_max_error=max(r['semantic_abad_error'] for r in rows),rows=rows)

if __name__=='__main__':
    root=Path(__file__).resolve().parents[2];report=compare(root)
    (root/'docs/diagnostics/sim2real_20260911/archived-decoder-parity.json').write_text(json.dumps(report,indent=2)+'\n')
    print({k:v for k,v in report.items() if k!='rows'})

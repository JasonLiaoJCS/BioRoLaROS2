"""Closed-loop evaluation with simulator privileged metrics, never encoder odometry."""
import argparse
import json
from pathlib import Path
import numpy as np
import torch
from .assets import load_assets
from .runtime import EncoderActor


def main():
    p=argparse.ArgumentParser();p.add_argument('--assets',required=True);p.add_argument('--bundle',required=True);p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=10);p.add_argument('--trials',type=int,default=5)
    from isaaclab.app import AppLauncher
    AppLauncher.add_app_launcher_args(p);a=p.parse_args()
    asset,calibration,native,mask=load_assets(a.assets)
    bundle=Path(a.bundle);actor=EncoderActor(bundle/'policy.onnx',bundle/'manifest.json');contract=actor.contract
    app=AppLauncher(a).app
    from .isaac_env import create
    env=create(asset,calibration,native,mask,contract,1,a.device);trials=[]
    try:
        for trial in range(a.trials):
            obs,_=env.reset();env.cmd[:]=[.22,0,0]
            for _ in range(contract['history_length']+2):obs,*_=env.step(torch.zeros((1,12),device=a.device))
            initial=env.robot.data.root_pos_w[0].cpu().numpy().copy();clip=[];fell=False;trace=[]
            for t in range(int(a.seconds*contract['policy_hz'])):
                history=obs['history'].cpu().numpy().astype(np.float32);command=obs['command'].cpu().numpy().astype(np.float32)
                action=actor.infer(history,command)
                obs,reward,done,timeout,_=env.step(torch.from_numpy(action).to(a.device))
                clip.append(float(env.clip[0]));trace.append(dict(step=t,command=command.tolist(),action=action.tolist(),position_world=env.robot.data.root_pos_w[0].cpu().numpy().tolist()))
                if bool(done[0]) or bool(timeout[0]):fell=True;break
            final=env.robot.data.root_pos_w[0].cpu().numpy().copy()
            env.cmd[:]=0;env.commands[:]=0
            stop_vel=[]
            for _ in range(int(contract['policy_hz'])):
                obs,*_=env.step(torch.ones((1,12),device=a.device)) # nonzero residual cannot override stop
                stop_vel.append(float(torch.linalg.norm(env.robot.data.root_lin_vel_w[0])))
            trials.append(dict(trial=trial,displacement_world_m=(final-initial).tolist(),fell_or_timed_out=fell,mean_pwm_clip=float(np.mean(clip)) if clip else None,stop_final_speed_m_s=stop_vel[-1],trace=trace))
    finally:env.close();app.close()
    result=dict(scope='simulation_only',mask=mask.__dict__,trials=trials,motor_eligible=False,acceptance='manual review required: signed forward projection/frame, repeatability, no falls, saturation and stop vs scenario criteria')
    Path(a.output).write_text(json.dumps(result,indent=2)+'\n')

if __name__=='__main__':main()

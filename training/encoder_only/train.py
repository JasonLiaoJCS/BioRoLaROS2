"""Train a new asymmetric PPO actor. Run on an Isaac Lab training workstation."""
import argparse
import json
from pathlib import Path
import numpy as np
import torch
from .model import ActorCritic
from .assets import load_assets
from tools.sim2real.core import sha


def update(model,optimizer,rollout,last_value,gamma=.99,lam=.95):
    advantage=torch.zeros_like(rollout['reward']);gae=torch.zeros_like(last_value)
    for t in reversed(range(len(advantage))):
        next_value=last_value if t==len(advantage)-1 else rollout['value'][t+1]
        alive=1-rollout['done'][t]
        delta=rollout['reward'][t]+gamma*next_value*alive-rollout['value'][t]
        gae=delta+gamma*lam*alive*gae;advantage[t]=gae
    returns=advantage+rollout['value']
    flat={k:v.flatten(0,1) for k,v in rollout.items()}
    adv=advantage.flatten();ret=returns.flatten();valid=flat['ready'].bool()
    if not valid.any():return None
    adv=(adv-adv[valid].mean())/(adv[valid].std(unbiased=False)+1e-8)
    indices=torch.where(valid)[0]
    for _ in range(4):
        for ids in indices[torch.randperm(len(indices),device=indices.device)].split(256):
            dist=model.distribution(flat['history'][ids],flat['command'][ids])
            logprob=dist.log_prob(flat['action'][ids]).sum(-1)
            ratio=(logprob-flat['logprob'][ids]).exp()
            actor=-torch.minimum(ratio*adv[ids],ratio.clamp(.8,1.2)*adv[ids]).mean()
            value=model.critic(flat['critic'][ids]).squeeze(-1)
            loss=actor+.5*(value-ret[ids]).square().mean()-.003*dist.entropy().sum(-1).mean()
            optimizer.zero_grad();loss.backward();torch.nn.utils.clip_grad_norm_(model.parameters(),1.);optimizer.step()
    return float(loss.detach())


def main():
    p=argparse.ArgumentParser();p.add_argument('--assets',required=True);p.add_argument('--output',required=True);p.add_argument('--iterations',type=int,default=1500);p.add_argument('--num-envs',type=int,default=16);p.add_argument('--seed',type=int,default=7)
    from isaaclab.app import AppLauncher
    AppLauncher.add_app_launcher_args(p);a=p.parse_args()
    asset,calibration,native,mask=load_assets(a.assets)
    contract=json.loads(Path(__file__).with_name('contract.json').read_text())
    for key in ('main_velocity_scale_rad_s','abad_center_rad','abad_scale_rad'):contract[key]=asset[key]
    app=AppLauncher(a).app
    from .isaac_env import create
    env=create(asset,calibration,native,mask,contract,a.num_envs,a.device)
    torch.manual_seed(a.seed);np.random.seed(a.seed)
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    model=ActorCritic(36).to(a.device);optimizer=torch.optim.Adam(model.parameters(),lr=3e-4)
    obs,_=env.reset()
    # Fit statistics on measured frames during disabled history warmup, then freeze.
    for _ in range(contract['history_length']+2):
        obs,_,_,_,_=env.step(torch.zeros((a.num_envs,12),device=a.device))
        model.actor.normalizer.update(torch.as_tensor(env.latest_frame,device=a.device))
    try:
        for iteration in range(a.iterations):
            records={k:[] for k in ('history','command','critic','ready','action','logprob','value','reward','done')}
            for _ in range(24):
                with torch.no_grad():
                    dist=model.distribution(obs['history'],obs['command']);action=dist.sample();logprob=dist.log_prob(action).sum(-1);value=model.critic(obs['critic']).squeeze(-1)
                for k in ('history','command','critic','ready'):records[k].append(obs[k].clone())
                obs,reward,terminated,truncated,_=env.step(action)
                for k,v in dict(action=action,logprob=logprob,value=value,reward=reward,done=(terminated|truncated).float()).items():records[k].append(v.clone())
            with torch.no_grad():last_value=model.critic(obs['critic']).squeeze(-1)
            loss=update(model,optimizer,{k:torch.stack(v) for k,v in records.items()},last_value)
            if iteration%10==0:print(json.dumps(dict(iteration=iteration,loss=loss,mean_reward=float(torch.stack(records['reward']).mean()),physical_validation=False)),flush=True)
            if (iteration+1)%50==0 or iteration+1==a.iterations:
                checkpoint=dict(actor=model.actor.state_dict(),model=model.state_dict(),optimizer=optimizer.state_dict(),iteration=iteration+1,contract=contract,seed=a.seed,origin='IsaacLab_encoder_only_asymmetric_PPO',assets=asset,assets_sha256=sha(a.assets),calibration_sha256=sha(asset['calibration']),site_sha256=mask.sha256,native_effective_sha256=sha(asset['native_effective']),quality='unqualified_pending_closed_loop_evaluation')
                torch.save(checkpoint,out/f'checkpoint-{iteration+1:06d}.pt')
    finally:env.close();app.close()

if __name__=='__main__':main()

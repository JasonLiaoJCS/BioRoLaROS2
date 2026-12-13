"""Isaac Lab adapter for a NEW encoder-only policy (never legacy decoder).

Launch SimulationApp before importing this module. Requires measured assets.
The exact native C++ effort function supplies main-drive PWM in simulation.
Torque/current conversion requires actuator identification; no default exists.
"""
import copy
import json
import math
from collections import deque
from pathlib import Path
import numpy as np
import torch
from isaaclab.utils.math import quat_apply_inverse
from RedRhex.tasks.direct.redrhex.redrhex_env import RedrhexEnv
from RedRhex.tasks.direct.redrhex.redrhex_env_cfg import RedrhexEnvCfg
from tools.sim2real.core import EncoderPipeline, History, Command
from .runtime import NativeTarget, decode


def create(asset,calibration,native,mask,contract,num_envs,device):
    class EncoderEnv(RedrhexEnv):
        def __init__(self,cfg):
            super().__init__(cfg)
            self.encoders=[EncoderPipeline(calibration) for _ in range(self.num_envs)]
            self.history=[History(contract['history_length'],contract['policy_hz']) for _ in range(self.num_envs)]
            self.delay=[deque(maxlen=asset['sensor_delay_steps']+1) for _ in range(self.num_envs)]
            self.epoch=np.zeros(self.num_envs,dtype=int);self.sensor_step=0
            self.sensor_now=1.;self.latest_frame=np.zeros((self.num_envs,30),dtype=np.float32)
            self.h=np.zeros((self.num_envs,contract['history_length'],30),dtype=np.float32)
            self.ready=np.zeros(self.num_envs,dtype=bool)
            self.cmd=np.zeros((self.num_envs,3),dtype=np.float32)
            self.commands=torch.zeros((self.num_envs,3),device=self.device)
            self.actions=torch.zeros((self.num_envs,12),device=self.device)
            self.actual_actions=np.zeros((self.num_envs,12))
            self.fault=np.zeros(self.num_envs,dtype=bool)
            self.current_trips=np.zeros((self.num_envs,6),dtype=int)
            self.clip=np.zeros(self.num_envs)
            self.raw_scale=np.array([c['rad_per_count']*c['sign'] for c in calibration['channels']])
            self.zero=np.array([c['zero_counts'] for c in calibration['channels']])
            self.native_params=native['parameters'][contract['native_profile']]
            self.targets=[NativeTarget(Path(__file__).with_name('libnative_target.so'),self.native_params,self.raw_scale[:6]) for _ in range(self.num_envs)]
            self.main_ids=self._main_drive_indices;self.abad_ids=self._abad_indices
            self.control_ids=list(self.main_ids)+list(self.abad_ids)
            self.mask_enabled=np.array([n not in mask.disabled for n in ('R1','R2','R3','L1','L2','L3')])
            self._last_obs_step=-1

        def _pre_physics_step(self,actions):
            self.last_actions=self.actions.clone()
            self.actions=actions.clamp(-1,1)
            self.actual_actions=self.actions.detach().cpu().numpy()

        def _apply_action(self):
            self.sensor_step+=1;self.sensor_now+=self.cfg.sim.dt
            q=self.robot.data.joint_pos[:,self.control_ids].detach().cpu().numpy()
            qdot=self.robot.data.joint_vel[:,self.control_ids].detach().cpu().numpy()
            effort=np.zeros((self.num_envs,12),dtype=np.float32)
            for i in range(self.num_envs):
                raw=(q[i]/self.raw_scale)+self.zero
                raw+=np.random.normal(0,asset['encoder_noise_std_counts'])
                for j,c in enumerate(calibration['channels']):
                    if c['counter_period_counts'] is not None:raw[j]%=c['counter_period_counts']
                self.delay[i].append(raw)
                if len(self.delay[i])<self.delay[i].maxlen:continue
                measured=self.delay[i][0]
                try:
                    ok=self.encoders[i].accept(measured,self.sensor_step,self.sensor_now,self.sensor_now,self.sensor_now,str(self.epoch[i]))
                    if not ok:continue
                    self.latest_frame[i]=self.encoders[i].frame(self.sensor_now)
                except ValueError:
                    self.fault[i]=True;continue
                command=Command(tuple(self.cmd[i]),0.,True,'')
                target=decode(self.actual_actions[i],contract,mask,command)
                counts=self.encoders[i].q[:6]/self.raw_scale[:6]
                if not self.ready[i] or self.fault[i]:
                    self.targets[i].reset(counts);continue
                pd=self.targets[i].step(counts,target['main_velocity'],self.cfg.sim.dt,target['main_enable'],any(command.values),True)
                self.clip[i]=pd['clip_fraction']
                current=np.abs(pd['pwm'])*asset['pwm_to_current_a']
                self.current_trips[i]=np.where((current>self.native_params['safety.max_current']) & self.mask_enabled,self.current_trips[i]+1,0)
                if np.any(self.current_trips[i]>=self.native_params['safety.current_trip_samples']):self.fault[i]=True;continue
                effort[i,:6]=pd['pwm']*asset['pwm_to_torque_nm']*np.sign(self.raw_scale[:6])
                # A physically disabled ABAD has zero drive torque, NOT q=0 target.
                tau=np.array(asset['abad_stiffness_nm_rad'])*(target['abad_position']-q[i,6:])-np.array(asset['abad_damping_nm_s_rad'])*qdot[i,6:]
                effort[i,6:]=np.where(target['abad_enable'],np.clip(tau,-np.array(asset['abad_torque_limit_nm']),asset['abad_torque_limit_nm']),0.)
            self.robot.set_joint_effort_target(torch.as_tensor(effort,device=self.device),joint_ids=self.control_ids)

        def _get_observations(self):
            if self._last_obs_step!=self.sensor_step:
                self._last_obs_step=self.sensor_step
                for i in range(self.num_envs):
                    if not self.encoders[i].valid:continue
                    try:
                        h=self.history[i].push(self.latest_frame[i],self.sensor_now)
                        self.ready[i]=h is not None
                        if h is not None:self.h[i]=h[0]
                    except ValueError:self.ready[i]=False
            q=self.robot.data.root_quat_w
            vel=quat_apply_inverse(q,self.robot.data.root_lin_vel_w)
            gyro=quat_apply_inverse(q,self.robot.data.root_ang_vel_w)
            gravity=quat_apply_inverse(q,self._gravity_vec_w)
            critic=torch.cat((vel,gyro,gravity,self.robot.data.joint_pos[:,self.control_ids],self.robot.data.joint_vel[:,self.control_ids],torch.as_tensor(self.cmd,device=self.device)),dim=-1)
            return dict(history=torch.as_tensor(self.h,device=self.device),command=torch.as_tensor(self.cmd,device=self.device),critic=critic,ready=torch.as_tensor(self.ready,device=self.device))

        def _get_rewards(self):
            vel=quat_apply_inverse(self.robot.data.root_quat_w,self.robot.data.root_lin_vel_w)
            desired=torch.as_tensor(self.cmd,device=self.device)
            gravity=quat_apply_inverse(self.robot.data.root_quat_w,self._gravity_vec_w)
            reference=self.reference_projected_gravity
            tilt=(1-(gravity*reference).sum(-1)).clamp(min=0)
            tracking=torch.exp(-((vel[:,:2]-desired[:,:2])**2).sum(-1)/.04)
            smooth=((self.actions-self.last_actions)**2).mean(-1)
            reward=tracking-2*tilt-.01*smooth-.05*torch.as_tensor(self.clip,device=self.device)
            return reward*torch.as_tensor(self.ready,device=self.device)

        def _get_dones(self):
            gravity=quat_apply_inverse(self.robot.data.root_quat_w,self._gravity_vec_w)
            tilt=torch.acos((gravity*self.reference_projected_gravity).sum(-1).clamp(-1,1))
            # Simulator-only fall signal is privileged evaluation data, not actor input.
            terminated=(tilt>.6)|torch.as_tensor(self.fault,device=self.device)
            return terminated,self.episode_length_buf>=self.max_episode_length-1

        def _reset_idx(self,env_ids):
            super()._reset_idx(env_ids)
            if not hasattr(self,'encoders'):return
            ids=env_ids.tolist() if env_ids is not None else range(self.num_envs)
            for i in ids:
                self.encoders[i].reset();self.history[i].reset();self.delay[i].clear()
                self.h[i]=0;self.ready[i]=False;self.fault[i]=False;self.current_trips[i]=0;self.epoch[i]+=1
                self.cmd[i]=[float(np.random.choice([0.,.22,.3])),0.,0.]
            self.commands[:]=torch.as_tensor(self.cmd,device=self.device)

        def close(self):
            for t in getattr(self,'targets',[]):t.close()
            super().close()

    cfg=RedrhexEnvCfg();cfg.scene.num_envs=num_envs;cfg.sim.device=device
    cfg.sim.dt=1/250;cfg.decimation=2
    if 1/(cfg.sim.dt*cfg.decimation)!=contract['policy_hz']:raise ValueError('train/runtime rate mismatch')
    p=native['parameters'][contract['native_profile']]
    if not p['safety.min_bus_voltage']<=asset['bus_voltage_v']<=p['safety.max_bus_voltage']:raise ValueError('simulation supply outside baseline')
    cfg.robot_cfg.spawn.usd_path=asset['usd_path']
    from isaaclab.actuators import ImplicitActuatorCfg
    # Explicit torque transport; remove archived DCMotor clipping/velocity model.
    # Per-joint physical limits come from the measured envelope, never infinity.
    for key,names,torque,velocity in (
        ('main_drive',cfg.main_drive_joint_names,np.array(asset['pwm_to_torque_nm'])*p['max_pwm'],asset['main_velocity_scale_rad_s']),
        ('abad',cfg.abad_joint_names,asset['abad_torque_limit_nm'],[c['max_abs_velocity_rad_s'] for c in calibration['channels'][6:]])):
        cfg.robot_cfg.actuators[key]=ImplicitActuatorCfg(joint_names_expr=list(names),stiffness=0.,damping=0.,
            effort_limit_sim=dict(zip(names,map(float,torque))),velocity_limit_sim=dict(zip(names,map(float,velocity))))
    for names,positions in ((cfg.main_drive_joint_names,asset['standing_main_rad']),(cfg.abad_joint_names,asset['standing_abad_rad'])):
        cfg.robot_cfg.init_state.joint_pos.update(dict(zip(names,positions)))
    return EncoderEnv(cfg)

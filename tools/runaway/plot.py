#!/usr/bin/env python3
"""Matplotlib toolbar zoom or --out. No cross-host wall clock assumption."""
from pathlib import Path
import argparse
import numpy as np
import pandas as pd
from replay import LEGS,read

def align(m,sb):
    # upper bound from sb acquisition -> Bridge ROS receipt, lower from
    # Bridge transmit -> socket receive. Constant offset only within window.
    m=m[m.source_clock.fillna('').str.startswith('acq:')].copy()
    sb=sb.copy()
    m['source_clock']=m.source_clock.str.replace(r'^(acq:[0-9]+:[0-9]+):[0-9]+$',r'\1',regex=True)
    sb['source_clock']='acq:'+sb.session.astype(str)+':'+sb.acq_ns.astype(str)
    z=m.merge(sb,left_on=['source_clock','message_seq'],right_on=['source_clock','seq'],validate='one_to_one')
    if z.empty or z.session.nunique()!=1:
        raise ValueError('no unique driver session in common; split restarts first')
    sb=sb[sb.session==z.session.iloc[0]].copy()
    if sb.seq.duplicated().any():
        raise ValueError('duplicate sb sequence, split run first')
    lower=sb[(sb.rx_ns>0)&(sb.request_wall_ns>0)&(sb.updated==1)]
    if lower.empty:
        raise ValueError('no command timestamps to bound offset')
    lo=int((lower.request_wall_ns.astype('int64')-lower.rx_ns.astype('int64')).max())
    hi=int((z.message_stamp_ns.astype('int64')-z.acq_ns.astype('int64')).min())
    if hi<lo:
        raise ValueError('inconsistent clock bounds, possible drift/step; split time window')
    print('offset ns',lo,hi,'half-width ms',(hi-lo)/2e6,'matched packets',len(z))
    sb['aligned']=(sb.acq_ns.astype('int64')+(lo+hi)//2)/1e9
    return z,sb

def plot(args):
    import matplotlib.pyplot as plt
    path=args.run
    c,q,p,s=[read(path/(n+'.csv')) for n in ['controller_samples','commands','power_samples','summary']]
    m=read(path/'motor_samples.csv') if (path/'motor_samples.csv').exists() else None
    def clock(d):
        return d.message_stamp_ns/1e9
    epoch=clock(c).iloc[0]
    print('t=0 ROS epoch',epoch)
    fig,axs=plt.subplots(6,2,figsize=(17,14),sharex=True,constrained_layout=True)
    axs=axs.ravel()
    for ax,title in zip(axs,['Raw encoder (counts)','Target (Tripod counts)','Raw velocity (counts/s)',
        'Reference velocity (counts/s)','Signed controller PWM','Position error (counts)','Voltage (V)',
        'Current (A)','T-ratio','Age (ms)','Sequence (separate domains)','sbRIO minus Orin encoder (counts)']):
        ax.set_title(title,fontsize=10)
        ax.grid(alpha=.25)
    for leg in LEGS:
        axs[0].plot(clock(m)-epoch if m is not None else s.ros_time_s-epoch,
                    (m if m is not None else s)['motor_pos_raw_'+leg],label=leg)
        for ax,key in zip(axs[1:6],['target_pos','actual_vel','target_vel','limited_pwm','pos_error']):
            ax.plot(clock(c)-epoch,c['ctrl_'+key+'_'+leg],lw=.75)
    for i in range(8):
        for ax,k in zip(axs[6:8],['v_','i_']):
            ax.plot(clock(p)-epoch,p[k+str(i)],label=k+str(i),lw=.7)
    axs[8].plot(clock(c)-epoch,c.ctrl_ratio)
    for k in ['motor_state','power_state','controller_debug','forwarded']:
        axs[9].plot(s.ros_time_s-epoch,s['age_'+k+'_s']*1000,label=k)
    axs[10].plot(clock(c)-epoch,c.message_seq,label='controller')
    if m is not None:
        axs[10].plot(clock(m)-epoch,m.message_seq,label='motor source')
    else:
        axs[10].plot(clock(p)-epoch,p.message_seq,label='power source only')
    f,plots=plt.subplots(3,2,sharex=True,figsize=(16,9),constrained_layout=True)
    for ax,leg in zip(plots.ravel(),LEGS):
        for source in ['requested','forwarded']:
            v=q[q.source==source]
            ax.plot(clock(v)-epoch,v['cmd_voltage_'+leg]*(2*v['cmd_dir_'+leg]-1),label=source,lw=1)
        ax.grid(alpha=.25)
        ax.set_title(leg+' signed by wire direction')
    if args.sb:
        if m is None:
            raise ValueError('legacy run: no motor source sequence, cannot align')
        z,sb=align(m,read(args.sb))
        axs[10].plot(sb.aligned-epoch,sb.seq,label='sbRIO')
        axs[9].plot(sb.aligned-epoch,sb.command_age_ns/1e6,label='sb command')
        reg=sb[(sb.register_ns>0)&(sb.register_status==0)].drop_duplicates('register_ns')
        for leg,ax in zip(LEGS,plots.ravel()):
            if not reg.empty:
                ax.scatter(reg.aligned-epoch+(reg.register_ns-reg.acq_ns.astype('int64'))/1e9,
                           reg['reg_input_'+leg]*(2*reg['reg_dir_'+leg]-1),s=7,label='control register')
            axs[11].plot(clock(z)-epoch,z['enc_'+leg]-z['motor_pos_raw_'+leg],label=leg)
            direction=2*sb['direction_'+leg]-1
            for key,label in [('received_','received (accepted)'),('pwm_','NI write succeeded')]:
                mask=sb.updated.eq(1)
                if key=='pwm_':
                    mask &= sb['write_status_'+leg].ge(0)
                ax.scatter(sb.aligned[mask]-epoch,(sb[key+leg]*direction)[mask],s=3,label=label)
    else:
        axs[11].text(.5,.5,'No paired sbRIO acquisition',ha='center',transform=axs[11].transAxes)
    for ax in [axs[0],axs[6],axs[7],axs[9],axs[10],plots[0,0]]:
        ax.legend(fontsize=7,ncol=3)
    for ax in [axs[-1],plots[-1,-1]]:
        ax.set_xlabel('seconds since first controller stamp')
        if args.window: ax.set_xlim(*args.window)
    f.suptitle('Wire command magnitude x direction (enable separate in CSV). No physical output readback.')
    if args.out:
        fig.savefig(str(args.out)+'-state.png',dpi=130)
        f.savefig(str(args.out)+'-wire.png',dpi=130)
    else:
        plt.show()

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('run',type=Path)
    ap.add_argument('--sb',type=Path)
    ap.add_argument('--window',nargs=2,type=float)
    ap.add_argument('--out',type=Path)
    plot(ap.parse_args())

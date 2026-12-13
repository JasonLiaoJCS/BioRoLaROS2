"""Separate the 16:03:40 R3 reversals from the later run. All times CST."""
from pathlib import Path
import sys
import pandas as pd
import numpy as np
from replay import read

for name in sys.argv[1:]:
    run=Path(name)
    c,s,q=[read(run/(k+'.csv')) for k in ['controller_samples','summary','commands']]
    zero=1797148800
    t=c.message_stamp_ns/1e9-zero
    r=s.ros_time_s-zero
    runmask=c.ctrl_state.eq('RUNNING')
    ss=s[s.ctrl_state=='RUNNING']
    print('age med/max/last 1s',ss.age_motor_state_s.median(),ss.age_motor_state_s.max(),
          ss[ss.ros_time_s>ss.ros_time_s.max()-1].age_motor_state_s.max())
    req=q[q.source=='requested']
    fwd=q[q.source=='forwarded']
    for a,b in [(244,244.85),(244.85,245.50)]:
        mask=(t>=a)&(t<=b)&runmask
        if not mask.any():
            continue
        start=c[mask & (c.ctrl_pos_error_r3>500)].index[0]
        imax=c[mask].ctrl_pos_error_r3.idxmax()
        j=c[mask & (c.ctrl_limited_pwm_r3>=3299)].index[0]
        sm=s[(r>=a)&(r<=b)]
        print('window',a,'first e>500,saturated,peak',t[start],t[j],t[imax],
              'peak error',c.ctrl_pos_error_r3[imax],'max age',sm.age_motor_state_s.max(),
              'i6 & i1..6 peak',sm.i_6.abs().max(),sm[['i_'+str(i) for i in range(1,7)]].abs().max().values,
              'Hall flips',(sm.motor_hall_r3.diff().abs()==1).sum())
        imaxpos=c[mask & (t<t[imax])].ctrl_actual_pos_r3.idxmax()
        iminpos=c[mask & (t>=t[imaxpos])].ctrl_actual_pos_r3.idxmin()
        print('reversal',t[imaxpos],t[iminpos],c.ctrl_actual_pos_r3[imaxpos],c.ctrl_actual_pos_r3[iminpos],
              'target change',c.ctrl_target_pos_r3[iminpos]-c.ctrl_target_pos_r3[imaxpos])
        for df in [req,fwd]:
            qtime=df.message_stamp_ns/1e9-zero
            z=df[(qtime>=t[imaxpos])&(qtime<t[iminpos])]
            print(z.source.iloc[0],len(z),z.cmd_dir_r3.value_counts().to_dict(),z.cmd_reset_r3.max(),z.cmd_voltage_r3.min(),z.cmd_voltage_r3.max())
    stamp=q.message_stamp_ns/1e9-zero
    for part in [req,fwd]:
        subset=part[(stamp.loc[part.index]>=t.min())&(stamp.loc[part.index]<=t.max())]
        print('commands within controller time span',part.source.iloc[0],len(subset))

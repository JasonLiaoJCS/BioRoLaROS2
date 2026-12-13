"""Read only complete rows. Compare the tripod_safety recording with its own sample clock."""
import io
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/rinbo_control"))
from rinbo_control.main_encoder import COUNTS_PER_TURN
import numpy as np
import pandas as pd

LEGS='l1 l2 l3 r1 r2 r3'.split()

def read(path):
    data=path.read_bytes()
    end=data.rfind(b'\n')+1
    df=pd.read_csv(io.BytesIO(data[:end]),low_memory=False)
    print(path.name,len(df),'uncommitted tail bytes',len(data)-end,'last',df.iloc[-1,0])
    return df

def replay(folder):
    print(folder.name)
    c,q,p,s=[read(folder/(name+'.csv')) for name in ['controller_samples','commands','power_samples','summary']]
    k=['message_seq','message_stamp_ns']
    r,f=[q[q.source==t].set_index(k).iloc[:,2:] for t in ['requested','forwarded']]
    ix=r.index.intersection(f.index)
    print('req fwd matched diff req-only fwd-only',len(r),len(f),len(ix),(r.loc[ix]!=f.loc[ix]).any(axis=1).sum(),len(r)-len(ix),len(f)-len(ix))
    t=c.message_stamp_ns.values/1e9
    within=ix[(ix.get_level_values(1)>=c.message_stamp_ns.min())&(ix.get_level_values(1)<=c.message_stamp_ns.max())]
    print('paired in controller window',len(within),'diff',(r.loc[within]!=f.loc[within]).any(axis=1).sum())
    print('controller samples/s',(len(t)-1)/(t[-1]-t[0]))
    print("bus leg",c.ctrl_min_bus_voltage.min(),c.ctrl_max_current.max())
    hall=s.loc[s.motor_hall_r3.diff()==-1,"motor_pos_raw_r3"]
    print("hall",len(hall),hall.diff().abs().mean())
    print('transitions',[(round(t[i],6),c.ctrl_state[i],c.ctrl_group_b_active[i]) for i in c.index[c.ctrl_state.ne(c.ctrl_state.shift())|c.ctrl_group_b_active.ne(c.ctrl_group_b_active.shift())]][:10])
    print('controller gaps',(c.message_seq.diff().dropna()!=1).sum(),'dt ms',np.percentile(np.diff(t)*1000,[0,50,99,100]),'age max motor,power',s.age_motor_state_s.max(),s.age_power_state_s.max(),'bus min, amps peak',p.min_bus_voltage.min(),p.max_abs_current.max())
    print('last summary',s.iloc[-1][['age_motor_state_s','age_power_state_s','ctrl_ratio','safety_last_reason','age_safety_event_s']].to_dict())
    def cols(name):
        return c[['ctrl_'+name+'_'+leg for leg in LEGS]].to_numpy()
    x,v,goal,vg,e,u,y=map(cols,['actual_pos','actual_vel','target_pos','target_vel','pos_error','raw_pwm','limited_pwm'])
    # Approximate filter with debug message timestamps (not the callback validation clock).
    vf=v.copy()
    for i,dt in enumerate(np.diff(t),1):
        if 0<dt<=.25:
            vf[i]=vf[i-1]+dt/(dt+.005)*(v[i]-vf[i-1])
    active=c.ctrl_state.eq('RUNNING').values
    print('RUN revolutions',np.round(np.ptp(x[active],axis=0)/COUNTS_PER_TURN,3),'T end',c.ctrl_ratio[active].iloc[-1])
    print('RUN abs peak e,pwm,delta pwm,raw v,filtered v,velocity err (estimated)')
    for z in (e,u,np.diff(y,axis=0,prepend=y[:1]),v,vf,vg-vf):
        print(np.round(np.abs(z[active]).max(axis=0),1))
    for low,high in [(6,8.01),(5.3,6),(4,5.3),(3.06,4),(1,3.06)]:
        mask=active&(c.ctrl_ratio.values>=low)&(c.ctrl_ratio.values<high)&c.ctrl_group_b_active.eq(1).values
        if mask.any():
            print('band',low,high,mask.sum(),'peak abs error / pwm R3,all',*[round(np.abs(z[mask]).max(),2) for z in (e[:,5],e,u[:,5],u)])
    # Valid for the recorded December tripod profile. Validate only once both groups run.
    both=active & c.ctrl_group_b_active.eq(1).to_numpy()
    pred=.38*e+.003*(vg-vf)+.005*vg
    if both.any():
        print('profile check: abs raw PWM residual median/p99/max',np.percentile(np.abs(pred-u)[both],[50,99,100]))
    ids=np.flatnonzero(active)
    if not ids.size:
        return c,q,p,s
    for i in sorted(set([ids[np.argmax(np.abs(v[active,5]))],ids[np.argmax(np.abs(v[active,5])*(c.ctrl_ratio.values[active]>6))]])):
        j=np.searchsorted(t,t[i]-.05)
        print('R3 peak t,delta,implied us,raw,50ms,est.filter,est.D,error,PWM',*[round(a,4) for a in (t[i],x[i,5]-x[i-1,5],1e6*(x[i,5]-x[i-1,5])/v[i,5],v[i,5],(x[i,5]-x[j,5])/(t[i]-t[j]),vf[i,5],.003*(vg[i,5]-vf[i,5]),e[i,5],u[i,5])])
    return c,q,p,s

if __name__=='__main__':
    for arg in __import__('sys').argv[1:]:
        replay(Path(arg))

"""Offline R-Slip closed-loop comparison. Reads two dual captures, never runs ROS."""
from pathlib import Path
import argparse
import sys
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/rinbo_control'), str(ROOT/'src/redrhex_lowlevel_bridge')]
from rinbo_control.main_encoder import COUNTS_PER_TURN
from redrhex_lowlevel_bridge.power_channels import LEG_CURRENT_CHANNEL_BY_NAME

LEGS = [s.lower() for s in LEG_CURRENT_CHANNEL_BY_NAME]


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def load(path):
    c = pd.read_csv(path/'controller_samples.csv')
    w = c[(c.ctrl_state == 'RUNNING') & (c.ctrl_ratio == 1)]
    require(len(w) and w.index[-1]-w.index[0]+1 == len(w), 'Need one continuous ratio 1 section')
    lo, hi = w.message_stamp_ns.iloc[[0,-1]]
    require(hi-lo > 5e9 and w.message_stamp_ns.is_monotonic_increasing, 'Invalid controller time range')
    # Select the driver's requests with Orin stamp. All relative timing below uses sbRIO only.
    raw = ['enable', 'reset', 'enc', 'ep_status', 'hall', 'hall_status', 'pwm',
           'pwm_write_ns', 'direction', 'fast_status', 'fast_input', 'fast_dir', 'fast_read_ns']
    use = ['session', 'seq', 'acq_ns', 'request_wall_ns', 'valid_motor', 'command_lock', 'updated']
    use += [f'{key}_{leg}' for key in raw for leg in LEGS]
    use += ['i_'+str(i) for i in LEG_CURRENT_CHANNEL_BY_NAME.values()]
    board = pd.read_csv(path/'sbrio/driver.csv', usecols=use, dtype={'session':str})
    b = board[board.request_wall_ns.between(lo,hi)].copy()
    require(len(b)>1000 and b.session.nunique()==1 and b.seq.diff().iloc[1:].eq(1).all()
            and b.valid_motor.eq(1).all() and b.command_lock.isna().all() and b.updated.isin([0,1]).all(), 'Incomplete or locked driver data')
    t = (b.acq_ns-b.acq_ns.iloc[0]).to_numpy()/1e6
    require((np.diff(t)>0).all() and np.diff(t).max()<10 and abs(t[-1]-(hi-lo)/1e6)<100,
            'Driver clock gaps or span mismatch')
    return w, b, t


def signals(b, t, leg):
    col = lambda name: b[name+'_'+leg].to_numpy()
    sign = 1 if leg.startswith('l') else -1
    require((col('enable')==1).all() and (col('reset')==0).all()
            and (col('ep_status')==0).all() and (col('hall_status')==0).all(), 'Invalid feedback '+leg)
    require((col('fast_status')==0).all() and (col('fast_read_ns')>0).all()
            and (col('fast_input')==col('pwm')).all() and (col('fast_dir')==col('direction')).all(),
            'Register mismatch '+leg)
    pos = sign*col('enc').astype(float)
    edges = np.flatnonzero((col('hall')[:-1]==1) & (col('hall')[1:]==0))+1
    mid = (pos[edges-1]+pos[edges])/2
    turns = np.diff(mid)
    # A crossing lies between two encoder reads. Report bounds, do not recalibrate.
    lo = pos[edges[1:]-1]-pos[edges[:-1]]
    hi = pos[edges[1:]]-pos[edges[:-1]-1]
    turns_outside = (lo>COUNTS_PER_TURN)|(hi<COUNTS_PER_TURN)
    stats = dict(turns=len(turns), hall_mean=np.mean(turns) if turns.size else np.nan,
                 hall_min=turns.min() if turns.size else np.nan,
                 hall_max=turns.max() if turns.size else np.nan, outside=int(turns_outside.sum()),
                 back_deg=(np.maximum.accumulate(pos)-pos).max()*360/COUNTS_PER_TURN)
    # Interpolate encoder position, but hold each actual signed command until its next write.
    written = b.updated.eq(1).to_numpy()
    require(np.array_equal(col('pwm_write_ns')>0, written) and written[0], 'Missing initial command')
    ts = (col('pwm_write_ns')[written]-b.acq_ns.iloc[0])/1e6
    require((np.diff(ts)>0).all() and np.all((ts>=t[written])&(ts-t[written]<10)), 'Invalid PWM clock '+leg)
    grid = np.arange(5.,t[-1]-5.,1.)
    vel = (np.interp(grid+2.5,t,pos)-np.interp(grid-2.5,t,pos))*200/COUNTS_PER_TURN
    pwm = np.where(col('direction')==int(sign>0),1.,-1.)*col('pwm')
    require(not np.any((np.diff(pwm)!=0) & ~written[1:]), 'Command changed without a write')
    u = pwm[written][np.searchsorted(ts,grid+.5,side='right')-1]
    require(np.isfinite(vel).all() and np.isfinite(u).all(), 'Invalid model sample')
    return vel, u, stats


def design(v, u, delay):
    # Ten-ms response given the measured input history. Not an autonomous forecast.
    i = np.arange(20,len(v)-10,10)
    start = i-delay
    csum = np.r_[0.,np.cumsum(u)]
    avg = (csum[start+10]-csum[start])/10
    return np.column_stack([v[i],avg/1000,np.ones(len(i))]), v[i+10]


def identify(train, test):
    candidates = []
    for lag in range(21):
        x,y = design(*train,lag)
        coef = np.linalg.lstsq(x,y,rcond=None)[0]
        candidates.append((float(np.mean((x@coef-y)**2)),lag,coef))
    _,lag,coef = min(candidates,key=lambda item:item[0])
    x,y = design(*test,lag)
    pred = x@coef
    return dict(lag_ms=lag,a=coef[0],b_per_1000=coef[1],offset=coef[2],
                rmse_rps=np.mean((pred-y)**2)**.5,hold_rmse_rps=np.mean((x[:,0]-y)**2)**.5,
                residual_p99_rps=np.quantile(abs(pred-y),.99),
                blocks=len(y))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path,nargs=2)
    parser.add_argument('--out',required=True,type=Path)
    args=parser.parse_args()
    require(args.run[0].resolve()!=args.run[1].resolve(),'Two different recordings required')
    results=[]; models=[]; data=[]
    for path in args.run:
        w,b,t=load(path)
        subset={}
        dt=w.message_stamp_ns.diff()/1e6
        for leg in LEGS:
            v,u,stats=signals(b,t,leg)
            subset[leg]=(v,u)
            channel=LEG_CURRENT_CHANNEL_BY_NAME[leg.upper()]
            error=abs(w['ctrl_pos_error_'+leg])*360/COUNTS_PER_TURN
            results.append(dict(run=path.name,leg=leg,channel=channel,driver_rows=len(t),
                gaps_gt10ms=int((dt>10).sum()),max_gap_ms=dt.max(),mean_abs_error_deg=error.mean(),
                p95_error_deg=error.quantile(.95),peak_error_deg=error.max(),
                mean_abs_current_a=b['i_'+str(channel)].abs().mean(),**stats))
        data.append(subset)
    for i in (0,1):
        for leg in LEGS:
            models.append(dict(train=args.run[i].name,test=args.run[1-i].name,leg=leg,
                               **identify(data[i][leg],data[1-i][leg])))
    args.out.mkdir(parents=True,exist_ok=True)
    for rows,name in [(results,'feedback'),(models,'models')]:
        frame=pd.DataFrame(rows)
        frame.to_csv(args.out/(name+'.csv'),index=False)
        print(frame.drop(columns=['run','train','test'],errors='ignore').round(4).to_string(index=False))


if __name__ == '__main__':
    main()

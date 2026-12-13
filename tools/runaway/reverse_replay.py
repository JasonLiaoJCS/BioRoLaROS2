"""Audit archived controller feedback with the C++ direction detector, offline.

Old recordings lack the sbRIO acquisition stamp. Results use controller debug
time, not actual stopping latency. Subsequent alerts show what is present on
disk, not what a robot would do after the first stop.
"""
import argparse
import csv
import io
from pathlib import Path
import subprocess
import tempfile

import numpy as np
import pandas as pd

LEGS = 'l1 l2 l3 r1 r2 r3'.split()
FIELDS = ['message_stamp_ns','message_seq','ctrl_ratio'] + [
    'ctrl_'+field+'_'+leg for leg in LEGS
    for field in ('actual_pos','target_pos','target_vel','limited_pwm')]


def replay(folder, exe, output):
    f = folder/'controller_samples.csv'
    raw = f.read_bytes()
    end = raw.rfind(b'\n') + 1
    data = pd.read_csv(io.BytesIO(raw[:end]), usecols=FIELDS+['ctrl_state'],
                       dtype={'message_stamp_ns':'Int64', 'message_seq':'Int64'})
    keep = data.ctrl_state.eq('RUNNING') & data[FIELDS].notna().all(axis=1)
    samples = data.loc[keep, FIELDS]
    if samples.empty:
        return 0, 0
    # Split both sides of incomplete rows and discontinuous sample numbers.
    ts = samples.message_stamp_ns.to_numpy(dtype=np.int64)
    seq = samples.message_seq.to_numpy(dtype=np.int64)
    breaks = np.flatnonzero((np.diff(samples.index)!=1) | (np.diff(ts)<=0) |
                            (np.diff(seq)%2**32!=1))+1
    events = 0
    for left,right in zip(np.r_[0,breaks], np.r_[breaks,len(ts)]):
        if right-left<5:
            continue
        block = samples.iloc[left:right]
        text = block.to_csv(index=False,header=False,sep=' ')
        proc = subprocess.run([exe],input=text,text=True,capture_output=True,check=True)
        for line in proc.stdout.splitlines():
            i,peak,trigger,n,ratio,back,advance,pwm = line.split()
            leg = LEGS[int(i)]
            a = left + np.searchsorted(ts[left:right], int(peak))
            b = left + np.searchsorted(ts[left:right], int(trigger))
            assert int(ts[a])==int(peak) and int(ts[b])==int(trigger)
            assert int(seq[b])==int(n)
            output.writerow([folder.name,leg,peak,trigger,n,ratio,back,advance,pwm,
                             round((int(trigger)-int(peak))/1e6,3),events==0])
            events += 1
    return len(samples),events


def main():
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument('folders',nargs='+',type=Path)
    arg.add_argument('--out',required=True,type=Path)
    opts=arg.parse_args()
    here=Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory() as tmp, opts.out.open('x') as stream:
        exe=Path(tmp)/'replay'
        subprocess.run(['g++','-O2','-std=c++17','-I',here.parents[1]/'src/rinbo_fsm/src',
                        here/'reverse_replay.cpp','-o',exe],check=True)
        writer=csv.writer(stream)
        writer.writerow(['recording','leg','peak_ns','trigger_ns','seq','ratio',
                         'retreat','goal_advance','pwm','ms_from_peak','first_in_run'])
        for d in opts.folders:
            n,k=replay(d,exe,writer)
            print(d.name[:15],n,k,flush=True)


if __name__=='__main__':
    main()

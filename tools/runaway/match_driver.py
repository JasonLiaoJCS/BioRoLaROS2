"""Corroborate near-1000th sample servo patterns without treating them as primary feedback."""
from pathlib import Path
import sys,re
import pandas as pd
import numpy as np
from replay import read
lines=re.findall(rb'Set encoder: (\d+, \d+, \d+, \d+, \d+, \d+)',Path(sys.argv[1]).read_bytes())
print('total groups',len(lines))
run=Path(sys.argv[2])
s=read(run/'summary.csv')
p=read(run/'power_samples.csv')
cols=['servo_pos_s'+k for k in 'l1 l2 l3 r1 r2 r3'.split()]
for k in range(743,788):
    idx=(p.message_seq-(k*1000-1)).abs().idxmin()
    if abs(p.message_seq[idx]-k*1000)>5:continue
    r=(s.ros_time_s-p.receipt_ros_s[idx]).abs()
    values=s[cols].to_numpy()
    target=np.array(list(map(int,lines[k-1].split(b','))))
    print(k,'nearest max diff',abs(values[r.idxmin()]-target).max(),'min L1 +/-20 ms',abs(values[r<.02]-target).sum(axis=1).min())

"""Strict replay validation of a candidate encoder actor; no motor publishers."""
import argparse
import json
from pathlib import Path
import numpy as np
from .runtime import EncoderActor

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--bundle',required=True);p.add_argument('--replay',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    bundle=Path(a.bundle);runner=EncoderActor(bundle/'policy.onnx',bundle/'manifest.json')
    data=np.load(a.replay,allow_pickle=False)
    histories,commands=data['encoder_history'],data['command']
    if histories.shape[1:]!=(runner.h,30) or commands.shape!=(len(histories),3) or histories.dtype!=np.float32 or commands.dtype!=np.float32:raise ValueError('replay shape/dtype mismatch')
    out=np.concatenate([runner.infer(h[None],c[None]) for h,c in zip(histories,commands)])
    np.savez(a.output,actions=out)
    print(json.dumps(dict(frames=len(out),max_abs=float(np.abs(out).max()),raw_clip_fraction=float((abs(out)>1).mean()),physical_validation=False,motor_eligible=False)))

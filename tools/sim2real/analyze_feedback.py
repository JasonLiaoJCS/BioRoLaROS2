"""Report raw encoder evidence without confusing changing counts with walking."""
import argparse
import json
from pathlib import Path
import numpy as np
from .core import FIELDS


def analyze(path):
    rows=[json.loads(line) for line in Path(path).read_text().splitlines()]
    accepted=[r for r in rows if r.get('kind')=='sample' and r.get('transport_sample_valid')]
    channels=[]
    for i,name in enumerate(FIELDS):
        values=[r['raw'][i] for r in accepted if r['raw'][i] is not None]
        channels.append(dict(field=name,samples=len(values),minimum=min(values) if values else None,maximum=max(values) if values else None,changed=len(set(values))>1,
            health='requires per-channel hardware check; unchanged can mean stationary or stale sensor'))
    return dict(channels=channels,accepted_aggregate_samples=len(accepted),hardware_motion_verified=False,base_forward_verified=False,
                note='Changes prove only reported encoder movement. Validate direction/scale physically; chassis motion requires video/ruler/external tracking.')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('recording');p.add_argument('--output');a=p.parse_args();r=analyze(a.recording)
    text=json.dumps(r,indent=2)
    if a.output:Path(a.output).write_text(text+'\n')
    print(text)

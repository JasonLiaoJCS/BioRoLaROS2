"""Export ONLY a matching encoder-only checkpoint; never certify locomotion."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import torch
from .model import Actor
from .runtime import EncoderActor
from tools.sim2real.core import sha


def export(checkpoint,output):
    cp=torch.load(checkpoint,map_location='cpu',weights_only=False)
    if cp.get('origin')!='IsaacLab_encoder_only_asymmetric_PPO' or cp.get('iteration',0)<=0:raise ValueError('real encoder-only training checkpoint required')
    contract=cp['contract'];h=contract['history_length']
    if contract['contract_id']!='redrhex.encoder-only.history30.v1-candidate':raise ValueError('wrong checkpoint contract')
    actor=Actor().eval();actor.load_state_dict(cp['actor'],strict=True)
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    model=out/'policy.onnx'
    torch.onnx.export(actor,(torch.zeros(1,h,30),torch.zeros(1,3)),str(model),input_names=['encoder_history','command'],output_names=['actions'],opset_version=17,do_constant_folding=True)
    import onnx
    graph=onnx.load(model);onnx.checker.check_model(graph,full_check=True)
    for key,value in {'contract_id':contract['contract_id'],'artifact_status':'unqualified','normalizer':'embedded','checkpoint_sha256':sha(checkpoint),'site_sha256':cp['site_sha256']}.items():
        entry=graph.metadata_props.add();entry.key=key;entry.value=value
    onnx.save(graph,model)
    manifest=dict(schema='redrhex.encoder-only.bundle.v1',sha256=sha(model),contract=contract,checkpoint_sha256=sha(checkpoint),training_origin=cp['origin'],iteration=cp['iteration'],assets_sha256=cp['assets_sha256'],site_sha256=cp['site_sha256'],native_effective_sha256=cp['native_effective_sha256'],calibration_sha256=cp['calibration_sha256'],quality='unqualified_pending_closed_loop_evaluation',motor_eligible=False)
    sidecar=out/'manifest.json';sidecar.write_text(json.dumps(manifest,indent=2)+'\n')
    runtime=EncoderActor(model,sidecar);rng=np.random.default_rng(4);error=0.
    for _ in range(50):
        history=rng.normal(size=(1,h,30)).astype(np.float32);command=np.array([[.22,0,0]],dtype=np.float32)
        with torch.no_grad():expected=actor(torch.from_numpy(history),torch.from_numpy(command)).numpy()
        actual=runtime.infer(history,command);error=max(error,float(np.max(abs(expected-actual))))
        np.testing.assert_allclose(actual,expected,rtol=1e-4,atol=1e-5)
    manifest['torch_onnx_synthetic_parity']=dict(samples=50,max_abs_error=error,physical_state_validation=False)
    sidecar.write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--checkpoint',required=True);p.add_argument('--output',required=True);a=p.parse_args();print(json.dumps(export(a.checkpoint,a.output),indent=2))

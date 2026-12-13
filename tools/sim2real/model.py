"""Pinned legacy model diagnosis. Numerical success never authorizes motors."""
import json
import platform
import time
from pathlib import Path
import numpy as np
from .core import MODEL, MODEL_SHA, MaskSnapshot, sha, legacy56, Command


def session(path=MODEL):
    import onnxruntime as ort
    if sha(path) != MODEL_SHA or Path(path).stat().st_size != 66933:
        raise ValueError('pinned legacy model hash/size mismatch')
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    s = ort.InferenceSession(str(path), sess_options=options, providers=['CPUExecutionProvider'])
    if [(x.name,x.type,x.shape) for x in s.get_inputs()] != [('obs','tensor(float)',[1,56])]:
        raise ValueError('legacy input contract mismatch')
    if [(x.name,x.type,x.shape) for x in s.get_outputs()] != [('actions','tensor(float)',[1,12])]:
        raise ValueError('legacy output contract mismatch')
    return s


def run(s, obs):
    if obs.shape != (1,56) or obs.dtype != np.float32 or not np.isfinite(obs).all():
        raise ValueError('obs must be finite float32 [1,56]; no reshape or normalizer added')
    out = s.run(['actions'], {'obs': obs})[0]
    if out.shape != (1,12) or out.dtype != np.float32 or not np.isfinite(out).all():
        raise ValueError('invalid model output')
    return out


def inspect(path=MODEL, site=None):
    import onnx
    import onnxruntime as ort
    from onnx import numpy_helper
    m = onnx.load(path)
    onnx.checker.check_model(m, full_check=True)
    s = session(path)
    tensors = {i.name:numpy_helper.to_array(i) for i in m.graph.initializer}
    mean = tensors['normalizer._mean']
    divisor = tensors['onnx::Div_20']
    if mean.shape != (1,56) or divisor.shape != (1,56) or not np.isfinite(mean).all() or not np.isfinite(divisor).all() or not (divisor>0).all():
        raise ValueError('invalid embedded normalizer')
    cases = {}
    q = np.array([np.pi/4]*3+[-np.pi/4]*3+[0.]*6)
    for frame in ('upright_negative_z','upright_negative_y'):
        for vx in (0., .1, .2, .22):
            obs = legacy56(q,np.zeros(12),Command((vx,0.,0.),0.,True,''),0.,np.zeros(12),frame)
            raw = run(s,obs)
            cases[f'{frame}/vx={vx}'] = dict(raw=raw.tolist(),max_abs=float(abs(raw).max()),clip_fraction=float((abs(raw)>1).mean()))
    raw = run(s,mean.astype(np.float32))
    cases['normalizer_mean_nonphysical'] = dict(raw=raw.tolist(),max_abs=float(abs(raw).max()),clip_fraction=float((abs(raw)>1).mean()))
    times=[]
    for _ in range(220):
        t=time.perf_counter_ns();run(s,mean.astype(np.float32));times.append((time.perf_counter_ns()-t)/1e6)
    mask=MaskSnapshot.read() if site is None else MaskSnapshot.read(site)
    try: jetpack=Path('/etc/nv_tegra_release').read_text().strip()
    except OSError: jetpack='unknown'
    return dict(schema='redrhex.legacy-diagnostic.v1',model_path=str(path),sha256=sha(path),bytes=Path(path).stat().st_size,
        source=dict(repository='https://github.com/Big-Hero-Hex/RedRHex',commit='fbcde81f97c999140718f4f7e215bf61ba6826dc',training_commit='unknown',checkpoint='unknown',training_time='unknown'),
        environment=dict(python=platform.python_version(),machine=platform.machine(),platform=platform.platform(),l4t=jetpack,onnx=onnx.__version__,onnxruntime=ort.__version__,numpy=np.__version__,providers=s.get_providers()),
        io=dict(inputs=[dict(name=x.name,shape=x.shape,dtype=x.type) for x in s.get_inputs()],outputs=[dict(name=x.name,shape=x.shape,dtype=x.type) for x in s.get_outputs()]),
        graph=dict(ir=m.ir_version,opset=[dict(domain=o.domain,version=o.version) for o in m.opset_import],producer=m.producer_name,producer_version=m.producer_version,operators=[n.op_type for n in m.graph.node],metadata=s.get_modelmeta().custom_metadata_map),
        normalization=dict(kind='embedded_Sub_Div',mean=mean.tolist(),divisor=divisor.tolist(),external_running_normalizer=False),
        contract=dict(observation='legacy-single56; weight-specific parity unknown',decoder='actor-only; archived default stage5 available, weight-specific stage unknown',frame='archived cfg +90deg X => negative Y gravity; weight-specific frame and hardware mounting unknown',rate_hz='unknown; archived env default125 versus YAML50',calibration='unknown',baseline='standard_20260909_r15',mask=mask.__dict__),
        diagnostics=cases,latency_ms=dict(zip(('p50','p95','p99','max'),[float(np.percentile(times[20:],p)) for p in (50,95,99,100)])),
        verdict=dict(loadable=True,provenance_recovered=False,sensor_compatible=False,simulation_passed=False,hardware_verified=False,motor_eligible=False),
        blockers=['checkpoint/training params missing','base state 0:9 unavailable with encoders only','raw action saturation','calibrated 12-channel conversion unknown','per-leg ABAD disable absent from native message API','native RL target transport/handoff not commissioned'])

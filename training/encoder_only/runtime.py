"""Explicit encoder-only ONNX adapter + shared native effort library wrapper."""
import ctypes
import json
from pathlib import Path
import numpy as np


class NativeTarget:
    def __init__(self, library, native_params, rad_per_count):
        self.lib=ctypes.CDLL(str(Path(library).resolve()))
        dp=ctypes.POINTER(ctypes.c_double);ip=ctypes.POINTER(ctypes.c_int)
        self.lib.target_create.argtypes=[ctypes.c_double]*7+[dp];self.lib.target_create.restype=ctypes.c_void_p
        self.lib.target_reset.argtypes=[ctypes.c_void_p,dp]
        self.lib.target_step.argtypes=[ctypes.c_void_p,dp,dp,ctypes.c_double,ip,ctypes.c_int,ctypes.c_int,dp,dp]
        self.lib.target_destroy.argtypes=[ctypes.c_void_p]
        self.rpc=np.array(rad_per_count,dtype=np.float64)
        if self.rpc.shape!=(6,) or not np.isfinite(self.rpc).all() or (self.rpc==0).any():raise ValueError('six measured signed rad/count required')
        self.dp=dp;self.ip=ip
        p=native_params
        if p.get('safety.enable_pwm_slew_limit',False):raise ValueError('this candidate supports native Tripod extra-slew-off only')
        self.handle=self.lib.target_create(*[p[k] for k in ['kp','kd','k_ff','friction_pwm','friction_velocity_counts_s','max_pwm','velocity_filter_time_constant_s']],self.rpc.ctypes.data_as(dp))
        if not self.handle:raise ValueError('invalid native effort')

    def reset(self,counts):
        q=np.asarray(counts,dtype=np.float64)
        if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('invalid target reset counts')
        self.lib.target_reset(self.handle,q.ctypes.data_as(self.dp))

    def step(self,counts,velocity,dt,enabled,deadman,authority):
        q=np.ascontiguousarray(counts,dtype=np.float64);v=np.ascontiguousarray(velocity,dtype=np.float64);e=np.ascontiguousarray(enabled,dtype=np.int32)
        if q.shape!=(6,) or v.shape!=(6,) or e.shape!=(6,):raise ValueError('native target requires six channels')
        raw=np.zeros(6);pwm=np.zeros(6)
        code=self.lib.target_step(self.handle,q.ctypes.data_as(self.dp),v.ctypes.data_as(self.dp),dt,e.ctypes.data_as(self.ip),deadman,authority,raw.ctypes.data_as(self.dp),pwm.ctypes.data_as(self.dp))
        if code<0:raise ValueError('invalid native target feedback/dt')
        return dict(enabled=bool(code),raw_pwm=raw,pwm=pwm,clip_fraction=float((raw!=pwm).mean()))

    def close(self):
        if self.handle:self.lib.target_destroy(self.handle);self.handle=None


class EncoderActor:
    def __init__(self, model, manifest):
        import hashlib
        import onnxruntime as ort
        m=json.loads(Path(manifest).read_text());self.contract=m['contract']
        if m['sha256']!=hashlib.sha256(Path(model).read_bytes()).hexdigest():raise ValueError('encoder actor hash mismatch')
        if self.contract['contract_id']!='redrhex.encoder-only.history30.v1-candidate':raise ValueError('wrong actor contract')
        self.h=self.contract['history_length']
        self.session=ort.InferenceSession(str(model),providers=['CPUExecutionProvider'])
        if [(x.name,x.type,x.shape) for x in self.session.get_inputs()]!=[('encoder_history','tensor(float)',[1,self.h,30]),('command','tensor(float)',[1,3])]:raise ValueError('encoder-only input mismatch')
        if [(x.name,x.type,x.shape) for x in self.session.get_outputs()]!=[('actions','tensor(float)',[1,12])]:raise ValueError('encoder-only output mismatch')

    def infer(self,history,command):
        if history.shape!=(1,self.h,30) or history.dtype!=np.float32 or command.shape!=(1,3) or command.dtype!=np.float32 or not np.isfinite(history).all() or not np.isfinite(command).all():raise ValueError('invalid encoder actor input')
        actions=self.session.run(['actions'],dict(encoder_history=history,command=command))[0]
        if actions.shape!=(1,12) or not np.isfinite(actions).all():raise ValueError('invalid encoder action')
        return actions


def decode(actions,contract,mask,command):
    """New model semantics; never use this decoder with the legacy weights."""
    a=np.asarray(actions)
    if a.shape!=(12,) or not np.isfinite(a).all():raise ValueError('invalid action')
    values=[]
    for k in ('main_velocity_scale_rad_s','abad_center_rad','abad_scale_rad'):
        v=np.asarray(contract[k],dtype=float)
        if v.shape!=(6,) or not np.isfinite(v).all():raise ValueError('measured action mapping missing: '+k)
        values.append(v)
    drive,center,scale=values
    if (drive<=0).any() or (scale<=0).any():raise ValueError('invalid measured action envelope')
    safe=np.clip(a,-1,1)
    main,abad,main_enable,abad_enable=mask.apply(safe[:6]*drive,center+safe[6:]*scale)
    # Zero/expired command is an external stop gate, even with nonzero residual.
    if not command.valid or not any(command.values):
        main[:]=0;main_enable[:]=False;abad_enable[:]=False
    return dict(main_velocity=main,abad_position=abad,main_enable=main_enable,abad_enable=abad_enable,raw_clip_fraction=float((abs(a)>1).mean()),physical_servo_disable='requires transport capability; unavailable on current native API')

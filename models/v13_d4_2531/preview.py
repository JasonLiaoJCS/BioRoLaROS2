"""V13 CPU inference/packing example. No ROS, motor transport, or enable operation."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


def vector(value, size, name):
    a=np.asarray(value,dtype=np.float32)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'{name} requires {size} finite float32 values')
    return a


def native_from_flu(value):
    """Only after IMU/estimator data have been calibrated to robot FLU axes."""
    x,y,z=vector(value,3,'FLU vector')
    return np.array([x,z,-y],dtype=np.float32)


def pack_frame(*, linear_velocity_native, angular_velocity_native, gravity_native,
               drive_angle_rad, drive_velocity_rad_s, abad_angle_rad, abad_velocity_rad_s,
               command, clock_sin_cos, previous_actions):
    """Exact current50 layout; clock is supplied by a separately verified adapter."""
    q=vector(drive_angle_rad,6,'drive angle')
    clock=vector(clock_sin_cos,2,'contact-aware clock sin/cos')
    if abs(float(clock@clock)-1)>1e-3:raise ValueError('Clock pair must be sin/cos of one phase')
    g=vector(gravity_native,3,'unit projected gravity')
    if abs(float(g@g)-1)>1e-2:raise ValueError('Gravity must be a unit direction, not acceleration in m/s^2')
    prev=vector(previous_actions,6,'previous clipped policy actions')
    if np.max(abs(prev))>1+1e-6:raise ValueError('Previous actions are clipped network actions, not motor rad/s')
    cmd=vector(command,3,'command')
    if not np.allclose(cmd,[.5,0,0],atol=1e-6,rtol=0):
        raise ValueError('This handoff only covers the trained command [0.5,0,0]')
    frame=np.concatenate([
        np.clip(vector(linear_velocity_native,3,'base linear velocity'),-10,10),
        np.clip(vector(angular_velocity_native,3,'base angular velocity'),-10,10),g,
        np.sin(q),np.cos(q),vector(drive_velocity_rad_s,6,'drive velocity')/23.4,
        vector(abad_angle_rad,6,'ABAD rest-relative angle')/(np.pi/6),
        vector(abad_velocity_rad_s,6,'ABAD velocity'),cmd,clock,prev])
    assert frame.shape==(50,)
    return np.clip(frame,-100,100).astype(np.float32)


class StudentPreview:
    """Keeps previous eight frames and prior actions; call exactly once per control tick."""
    def __init__(self, bundle):
        import onnxruntime as ort
        self.bundle=Path(bundle)
        self.manifest=json.loads((self.bundle/'manifest.json').read_text())
        path=self.bundle/Path(self.manifest['model']['path']).name
        if hashlib.sha256(path.read_bytes()).hexdigest()!=self.manifest['model']['sha256']:
            raise ValueError('ONNX hash mismatch')
        options=ort.SessionOptions();options.intra_op_num_threads=1
        self.session=ort.InferenceSession(str(path),sess_options=options,providers=['CPUExecutionProvider'])
        inputs=self.session.get_inputs();outputs=self.session.get_outputs()
        if [(i.name,i.shape,i.type) for i in inputs] != [('observation',[1,450],'tensor(float)')]:
            raise ValueError('Wrong V13 input contract')
        if [(i.name,i.shape,i.type) for i in outputs] != [('actions',[1,6],'tensor(float)'),('drive_velocity_rad_s',[1,6],'tensor(float)')]:
            raise ValueError('Wrong V13 output contract')
        self.reset()

    def reset(self):
        self.history=np.zeros((8,50),dtype=np.float32)
        self.previous_actions=np.zeros(6,dtype=np.float32)

    def infer_frame(self, frame):
        frame=vector(frame,50,'current frame')
        if np.max(abs(frame))>100:raise ValueError('Frame must be clipped to [-100,100]')
        if not np.array_equal(frame[44:50],self.previous_actions):
            raise ValueError('Previous-action field does not match this inference session')
        observation=np.concatenate([frame,self.history.reshape(-1)])[None,:]
        actions,drive=self.session.run(['actions','drive_velocity_rad_s'],{'observation':observation})
        if not np.isfinite(actions).all() or not np.isfinite(drive).all():raise RuntimeError('Nonfinite inference')
        self.history[1:]=self.history[:-1].copy();self.history[0]=frame
        self.previous_actions=actions[0].copy()
        return {'actions':actions[0],'drive_velocity_rad_s':drive[0],'observation':observation}


def self_test(bundle):
    preview=StudentPreview(bundle)
    vectors=np.load(Path(bundle)/'parity_vectors.npz',allow_pickle=False)
    errors={name:0. for name in ['actions','drive_velocity_rad_s']}
    for i,x in enumerate(vectors['observation']):
        values=preview.session.run(list(errors),{'observation':x[None,:]})
        for name,y in zip(errors,values):
            expected=vectors[name][i:i+1]
            np.testing.assert_allclose(y,expected,atol=1e-4,rtol=1e-5)
            errors[name]=max(errors[name],float(np.max(abs(y-expected))))
    # Causal history order and previous-action placement across more than one window.
    frames=[]
    for i in range(12):
        f=np.zeros(50,dtype=np.float32);f[0]=i/100;f[44:]=preview.previous_actions
        result=preview.infer_frame(f)
        expected=np.zeros((8,50),dtype=np.float32)
        for j,old in enumerate(frames[-8:][::-1]):expected[j]=old
        np.testing.assert_array_equal(result['observation'][0,50:].reshape(8,50),expected)
        frames.append(f.copy())
    preview.reset();assert not preview.history.any() and not preview.previous_actions.any()
    np.testing.assert_array_equal(native_from_flu([0,0,-1]),[0,-1,0])
    fixture=dict(linear_velocity_native=[.5,0,0],angular_velocity_native=[0,0,0],
        gravity_native=[0,-1,0],drive_angle_rad=[0]*6,drive_velocity_rad_s=[23.4]*6,
        abad_angle_rad=[np.pi/6]*6,abad_velocity_rad_s=[.25]*6,command=[.5,0,0],
        clock_sin_cos=[0,1],previous_actions=[0]*6)
    packed=pack_frame(**fixture)
    np.testing.assert_allclose(packed[9:15],0,atol=1e-6)
    np.testing.assert_allclose(packed[15:33],1,atol=1e-6)
    np.testing.assert_allclose(packed[33:39],.25,atol=1e-6)
    np.testing.assert_array_equal(packed[39:44],[.5,0,0,0,1])
    for key,value in [('command',[0,0,0]),('gravity_native',[0,0,-9.81]),('clock_sin_cos',[0,0]),('previous_actions',[2]*6)]:
        try:pack_frame(**{**fixture,key:value})
        except ValueError:pass
        else:raise AssertionError('Invalid packed field accepted: '+key)
    for bad in [np.zeros(49),np.full(50,np.nan),np.full(50,np.inf)]:
        try:preview.infer_frame(bad)
        except ValueError:pass
        else:raise AssertionError('Invalid frame accepted')
    report={'passed':True,'cases':len(vectors['observation']),'max_abs_error':errors,
            'history_and_input_checks_passed':True,'provider':'CPUExecutionProvider',
            'hardware_tested':False,'hardware_ready':False}
    (Path(bundle)/'onnx_validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle',type=Path,default=Path(__file__).resolve().parent)
    parser.add_argument('--self-test',action='store_true',required=True)
    args=parser.parse_args();self_test(args.bundle)

"""V13 450-D offline adapter. No ROS, transport, or motor enable operations.

Packing follows models/v13_d4_2531/preview.py (exporter reference).
Inputs must already be calibrated in the simulator frame and joint order.
The contact-aware clock is an external input, not a fixed-frequency substitute.
"""
from __future__ import annotations
import hashlib
import json
from pathlib import Path
import numpy as np

DEFAULT_BUNDLE = Path(__file__).resolve().parents[2] / 'models/v13_d4_2531'
SCHEMA = 'redrhex.v13.student-handoff.v1'
MODEL_SHA256 = 'e10135365ca40d895adb09ee469621f82a8862d399b77e28df4382637a7b9d90'
LEG_ORDER = ('RM', 'RF', 'RR', 'LR', 'LM', 'LF')
CONTROL_DT = 1 / 60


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


class V13Policy:
    """One inference per 60 Hz sample; named outputs are already decoded.

    This class owns causal history and previous actions. It deliberately has
    no encoder-count mapping: that requires measured hardware calibration.
    Invalid samples/outputs invalidate history until an explicit reset.
    """

    def __init__(self, bundle=DEFAULT_BUNDLE):
        import onnxruntime as ort

        self.bundle = Path(bundle)
        self.manifest = json.loads((self.bundle / 'manifest.json').read_text())
        expected = dict(schema=SCHEMA, control_hz=60, leg_order=list(LEG_ORDER),
                        normalization_embedded=True, hardware_ready=False,
                        nonpromotable=True, production_acceptance_eligible=False,
                        nominal_command=[.5, 0, 0],
                        history=dict(frame_size=50, previous_frames=8,
                                     order='newest first; excludes current', reset='zeros'))
        for key, value in expected.items():
            if self.manifest.get(key) != value:
                raise ValueError(f'Unsupported V13 manifest field: {key}')
        if self.manifest['model']['sha256'] != MODEL_SHA256:
            raise ValueError('Unsupported V13 model SHA256; a new export needs contract review')
        data = (self.bundle / Path(self.manifest['model']['path']).name).read_bytes()
        if hashlib.sha256(data).hexdigest() != MODEL_SHA256:
            raise ValueError('V13 ONNX hash mismatch')
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(data, sess_options=options,
                                            providers=['CPUExecutionProvider'])
        inputs = [(i.name, i.shape, i.type) for i in self.session.get_inputs()]
        outputs = {i.name: (i.shape, i.type) for i in self.session.get_outputs()}
        if inputs != [('observation', [1, 450], 'tensor(float)')]:
            raise ValueError('Wrong V13 input contract')
        if len(self.session.get_outputs()) != 2 or outputs != {
                'actions': ([1, 6], 'tensor(float)'),
                'drive_velocity_rad_s': ([1, 6], 'tensor(float)')}:
            raise ValueError('Wrong V13 named output contract')
        self.reset()

    def reset(self):
        self.history = np.zeros((8, 50), dtype=np.float32)
        self.previous_actions = np.zeros(6, dtype=np.float32)
        self.faulted = False

    def infer(self, **sensors):
        """Pack calibrated sensor fields; previous_actions is session-owned."""
        try:
            return self.infer_frame(pack_frame(**sensors, previous_actions=self.previous_actions))
        except Exception:
            self.faulted = True
            raise

    def infer_frame(self, frame):
        if self.faulted:
            raise ValueError('V13 session invalidated; reset after resolving missing/invalid data')
        try:
            frame = vector(frame, 50, 'current frame').copy()
            if np.max(abs(frame)) > 100 or np.max(abs(frame[:6])) > 10:
                raise ValueError('Frame exceeds V13 clipping limits')
            if abs(float(frame[6:9] @ frame[6:9]) - 1) > 1e-2:
                raise ValueError('Gravity must be a unit direction')
            if abs(float(frame[42:44] @ frame[42:44]) - 1) > 1e-3:
                raise ValueError('Clock pair must be sin/cos of one phase')
            if not np.allclose(frame[39:42], [.5, 0, 0], atol=1e-6, rtol=0):
                raise ValueError('This handoff only covers command [0.5,0,0]')
            if not np.array_equal(frame[44:50], self.previous_actions):
                raise ValueError('Previous actions do not match this inference session')
            observation = np.concatenate([frame, self.history.reshape(-1)])[None, :]
            actions, drive = self.session.run(
                ['actions', 'drive_velocity_rad_s'], {'observation': observation})
            for name, value in [('actions', actions), ('drive_velocity_rad_s', drive)]:
                if value.shape != (1, 6) or value.dtype != np.float32 or not np.isfinite(value).all():
                    raise ValueError(f'Invalid V13 output: {name}')
            if np.max(abs(actions)) > 1 or np.max(abs(drive)) > 22.5 + 1e-5:
                raise ValueError('V13 output exceeds export contract')
            self.history[1:] = self.history[:-1].copy()
            self.history[0] = frame
            self.previous_actions = actions[0].copy()
            return dict(actions=actions[0].copy(), drive_velocity_rad_s=drive[0].copy(),
                        observation=observation)
        except Exception:
            self.faulted = True
            raise


def self_test(bundle=DEFAULT_BUNDLE):
    """Compare original actor reference vectors; never modifies the bundle."""
    policy = V13Policy(bundle)
    bundle = Path(bundle)
    for line in (bundle / 'SHA256SUMS').read_text().splitlines():
        digest, name = line.split(maxsplit=1)
        path = (bundle / name).resolve()
        if not path.is_relative_to(bundle.resolve()):
            raise ValueError('Unsafe checksum path')
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f'Bundle checksum mismatch: {name}')
    errors = dict(actions=0., drive_velocity_rad_s=0.)
    with np.load(bundle / 'parity_vectors.npz', allow_pickle=False) as vectors:
        count = len(vectors['observation'])
        if count != 323 or vectors['observation'].shape != (count, 450):
            raise ValueError('Wrong V13 parity vector shape/count')
        for i, observation in enumerate(vectors['observation']):
            outputs = policy.session.run(list(errors), {'observation': observation[None, :]})
            for name, output in zip(errors, outputs):
                expected = vectors[name][i:i+1]
                np.testing.assert_allclose(output, expected, atol=1e-4, rtol=1e-5)
                errors[name] = max(errors[name], float(np.max(abs(output - expected))))
    return dict(passed=True, cases=count, max_abs_error=errors,
                model_sha256=MODEL_SHA256, input_shape=[1, 450], control_hz=60,
                leg_order=list(LEG_ORDER), provider='CPUExecutionProvider',
                hardware_ready=False, motor_command_sent=False,
                scope='synthetic/normalizer-distribution parity, not hardware validation',
                blocking_unknowns=policy.manifest['blocking_unknowns'])


def replay(input_path, output_path, bundle=DEFAULT_BUNDLE):
    """JSONL of calibrated sensor fields at recorded 60 Hz policy ticks.

    Each row has timestamp_s, leg_order and the pack_frame keyword fields
    except previous_actions. Optional reset=true starts a new history window.
    No interpolation, zero filling, frame conversion or clock substitution.
    """
    import math

    policy = V13Policy(bundle)
    previous_stamp = None
    count = 0
    # Exclusive creation prevents replacing a recording or existing result.
    with Path(input_path).open() as source, Path(output_path).open('x') as destination:
        for line in source:
            row = json.loads(line)
            stamp = row.pop('timestamp_s')
            reset = row.pop('reset', False)
            if type(reset) is not bool:
                raise ValueError('reset must be a boolean')
            if row.pop('leg_order') != list(LEG_ORDER):
                raise ValueError('Expected V13 leg_order RM,RF,RR,LR,LM,LF')
            if type(stamp) not in (int, float) or not math.isfinite(stamp):
                raise ValueError('timestamp_s must be finite')
            if previous_stamp is not None:
                if stamp <= previous_stamp:
                    raise ValueError('Duplicate/out-of-order policy timestamp')
                if not reset and abs(stamp - previous_stamp - CONTROL_DT) > 1e-4:
                    raise ValueError('Expected 60 Hz policy ticks; reset required after a gap')
            if reset:
                policy.reset()
            result = policy.infer(**row)
            destination.write(json.dumps(dict(timestamp_s=stamp, leg_order=list(LEG_ORDER),
                **{k: v.tolist() for k, v in result.items()}), allow_nan=False) + '\n')
            previous_stamp = stamp
            count += 1
    if not count:
        raise ValueError('Empty V13 recording')
    return dict(passed=True, frames=count, output=str(output_path),
                hardware_ready=False, motor_command_sent=False)

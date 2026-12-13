"""Shared training/deployment encoder contract. No ROS or motor publishers."""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
from collections import deque
import hashlib
import json
import math
import numpy as np
import yaml

LEG_ORDER = ('R1', 'R2', 'R3', 'L1', 'L2', 'L3')
FIELDS = ('r1', 'r2', 'r3', 'l1', 'l2', 'l3', 'sr1', 'sr2', 'sr3', 'sl1', 'sl2', 'sl3')
CONTRACT = 'redrhex.encoder-only.history30.v1-candidate'
MODEL_SHA = '972cbaaefaa7213f38aeff5ea88e20a18b028bda1d025cb84d5e2b75e312b9bf'
SITE = Path('/home/jetson/redrhex_site/rinbo_fsm_disabled_leg.yaml')
MODEL = Path('/home/jetson/redrhex_models/legacy-20260618-fbcde81/policy.onnx')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass(frozen=True)
class MaskSnapshot:
    path: str
    revision: int
    sha256: str
    disabled: tuple[str, ...]

    @classmethod
    def read(cls, path=SITE):
        raw = Path(path).read_bytes()
        value = yaml.safe_load(raw)
        names = value['disabled_legs']  # native canonical disk schema, not ROS override
        if (not isinstance(names, list) or any(n not in LEG_ORDER for n in names)
                or len(set(names)) != len(names) or type(value['revision']) is not int):
            raise ValueError('invalid native mask; enable-all fallback is prohibited')
        return cls(str(path), value['revision'], hashlib.sha256(raw).hexdigest(), tuple(names))

    def assert_current(self):
        if self != self.read(self.path):
            raise ValueError('native site/mask changed: discard history, targets and prepare again')

    def apply(self, main, abad):
        """Offline enable mask, never pretend ABAD target=0 means physical disable."""
        enabled = np.array([n not in self.disabled for n in LEG_ORDER])
        return np.where(enabled, main, 0.), np.asarray(abad).copy(), enabled, enabled.copy()


@dataclass(frozen=True)
class Command:
    values: tuple[float, float, float]
    age_s: float | None
    valid: bool
    reason: str


class Deadman:
    def __init__(self, timeout_s=.25):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('invalid command timeout')
        self.timeout_s = timeout_s
        self.last = None

    def update(self, values, now):
        v = np.asarray(values, dtype=float)
        if v.shape != (3,) or not np.isfinite(v).all() or not math.isfinite(now):
            self.last = None
            raise ValueError('invalid command')
        self.last = (tuple(v.tolist()), now)

    def snapshot(self, now):
        if self.last is None:
            return Command((0., 0., 0.), None, False, 'command_unavailable')
        values, stamp = self.last
        age = now-stamp
        if not math.isfinite(age) or age < 0 or age >= self.timeout_s:
            return Command((0., 0., 0.), age, False, 'command_expired')
        return Command(values, age, True, '')


class EncoderPipeline:
    """Atomic 12-channel samples; first/reset/stale samples cannot enable motion.

    Calibration explicitly specifies raw counter wrap and physical rad/count.
    Receipt age and source age are separate. Differencing uses source time.
    Same sample repeated never refreshes age. Output mask never changes sensors.
    """
    def __init__(self, calibration):
        self.calibration = calibration
        channels = calibration['channels']
        if [c['field'] for c in channels] != list(FIELDS):
            raise ValueError('channel order must match canonical policy order')
        if not calibration.get('evidence') or not calibration.get('revision'):
            raise ValueError('calibration needs evidence and revision')
        for c in channels:
            for key in ('zero_counts', 'rad_per_count', 'sign', 'max_abs_velocity_rad_s'):
                if type(c.get(key)) not in (int, float) or not math.isfinite(c[key]):
                    raise ValueError('unverified calibration: '+c['field']+'.'+key)
            if c['sign'] not in (-1, 1) or c['rad_per_count'] <= 0 or c['max_abs_velocity_rad_s'] <= 0:
                raise ValueError('invalid calibrated scale/sign/velocity')
            wrap = c['counter_period_counts']
            if wrap is not None and (not math.isfinite(wrap) or wrap <= 0):
                raise ValueError('invalid counter wrap')
        self.channels = channels
        self.tau = float(calibration['velocity_filter_s'])
        self.max_dt = float(calibration['max_sample_gap_s'])
        self.max_source_age = float(calibration['max_source_age_s'])
        if not all(math.isfinite(v) for v in (self.tau, self.max_dt, self.max_source_age)) or self.tau < 0 or min(self.max_dt, self.max_source_age) <= 0:
            raise ValueError('invalid preprocessing timing')
        self.reset()

    def reset(self):
        self.previous = None
        self.q = self.velocity = None
        self.valid = False
        self.reason = 'first_sample'
        self.receipt_s = None

    def accept(self, raw, seq, source_s, receipt_s, wall_s, epoch):
        self.valid = False
        if type(seq) is not int or not 0 <= seq < 2**32 or not epoch:
            raise ValueError('missing sequence/epoch')
        raw = np.asarray(raw, dtype=float)
        if raw.shape != (12,) or not np.isfinite(raw).all():
            self.reset(); raise ValueError('invalid 12 encoder sample')
        if not all(math.isfinite(x) for x in (source_s, receipt_s, wall_s)) or source_s <= 0 or not 0 <= wall_s-source_s <= self.max_source_age:
            self.reset(); raise ValueError('source timestamp stale/future/unknown')
        scale = np.array([c['rad_per_count']*c['sign'] for c in self.channels])
        offset = raw-np.array([c['zero_counts'] for c in self.channels])
        for i,c in enumerate(self.channels):
            period=c['counter_period_counts']
            if period is not None:offset[i]=(offset[i]+period/2)%period-period/2
        q_absolute = offset*scale
        previous = self.previous
        if previous and previous[3] == epoch:
            old_raw, old_seq, old_s, _ = previous
            delta_seq = (seq-old_seq) % 2**32
            if not 0 < delta_seq < 2**31:
                self.reason = 'duplicate_or_reordered'; return False
            dt = source_s-old_s
            if dt <= 0 or dt > self.max_dt:
                self.reset(); previous = None
            else:
                delta = raw-old_raw
                for i,c in enumerate(self.channels):
                    period = c['counter_period_counts']
                    if period is not None:
                        delta[i] = (delta[i]+period/2)%period-period/2
                velocity = delta*scale/dt
                if np.any(np.abs(velocity) > [c['max_abs_velocity_rad_s'] for c in self.channels]):
                    self.reset(); raise ValueError('encoder jump/reset or ambiguous wrap; new calibration epoch required')
                self.q = self.q + delta*scale
                alpha = 1. if self.tau == 0 else dt/(self.tau+dt)
                self.velocity += alpha*(velocity-self.velocity)
                self.valid = True
        else:
            previous = None
        if previous is None:
            self.q = q_absolute
            self.velocity = np.zeros(12)
            self.reason = 'first_sample_or_reset'
        else:
            self.reason = ''
        self.previous = (raw.copy(), seq, source_s, epoch)
        self.receipt_s = receipt_s
        return self.valid

    def frame(self, now):
        if not self.valid or self.receipt_s is None or not 0 <= now-self.receipt_s <= self.max_dt:
            raise ValueError(self.reason or 'encoder_stale')
        return frame30(self.q, self.velocity)


def frame30(q, velocity):
    q, velocity = np.asarray(q), np.asarray(velocity)
    if q.shape != (12,) or velocity.shape != (12,) or not np.isfinite(q).all() or not np.isfinite(velocity).all():
        raise ValueError('frame requires measured finite 12 positions and velocities')
    return np.concatenate((np.sin(q[:6]), np.cos(q[:6]), velocity[:6]/(2*math.pi), q[6:]/.61096, velocity[6:])).astype(np.float32)


class History:
    def __init__(self, length=32, rate_hz=125.):
        if type(length) is not int or length <= 0 or not math.isfinite(rate_hz) or rate_hz <= 0:
            raise ValueError('invalid history contract')
        self.length, self.period = length, 1/rate_hz
        self.frames = deque(maxlen=length)
        self.last_s = None

    def reset(self):
        self.frames.clear(); self.last_s = None

    def push(self, frame, sample_s):
        frame = np.asarray(frame)
        if frame.shape != (30,) or not np.isfinite(frame).all() or not math.isfinite(sample_s):
            self.reset(); raise ValueError('invalid history frame')
        if self.last_s is not None:
            dt = sample_s-self.last_s
            if dt < self.period*.999:
                raise ValueError('duplicate/too-fast policy sample')
            if dt > self.period*1.5:
                self.reset()  # Do not manufacture missed samples from newest reading.
        self.frames.append(frame.astype(np.float32).copy()); self.last_s = sample_s
        if len(self.frames) < self.length:
            return None
        return np.stack(self.frames)[None]


def legacy56(q, velocity, command, phase, previous_action, assumption):
    if assumption not in ('upright_negative_y', 'upright_negative_z'):
        raise ValueError('base state unavailable; explicitly choose a named shadow-only assumption')
    f = frame30(q, velocity)
    gravity = [0., -1., 0.] if assumption.endswith('_y') else [0., 0., -1.]
    action = np.asarray(previous_action, dtype=np.float32)
    if action.shape != (12,) or not np.isfinite(action).all() or not math.isfinite(phase):
        raise ValueError('invalid previous action/phase')
    return np.concatenate(([0.]*6, gravity, f, command.values, [math.sin(phase), math.cos(phase)], action)).astype(np.float32)[None]

"""No ROS, no PWM publisher. Private socketpair worker for rinbo_policy.

Named experiment: legacy56-rig-relative. Main joint coordinates are anchored
to the just-completed native Standing pose, NOT a measured URDF/Hall alignment.
ABAD and body state are explicit fixture assumptions, never measured telemetry.
"""
import argparse
import hashlib
import json
import math
import os
import signal
from pathlib import Path
import socket
import struct
import sys
import time

import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/redrhex_rl_controller'))
sys.path.insert(0, str(ROOT/'src/rinbo_control'))
from rinbo_control.policy_models import PolicyLibrary, checked_bytes, validate_record, atomic_json
from redrhex_rl_controller.action_decoder import ActionDecoder
from redrhex_rl_controller import redrhex_contract as C

OBS = struct.Struct('=14d')
TARGET = struct.Struct('=11d')
COUNTS_PER_RAD = 54984.83/(2*math.pi)  # native Tripod; no site change
POLICY_ORDER = [3, 4, 5, 0, 1, 2]


def load_model(record=None):
    record=record or PolicyLibrary().selected()
    data=checked_bytes(record)
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(data, sess_options=options, providers=['CPUExecutionProvider'])
    ins, outs = session.get_inputs(), session.get_outputs()
    if (len(ins) != 1 or len(outs) != 1 or ins[0].shape != [1, 56] or
            outs[0].shape != [1, 12] or ins[0].type != 'tensor(float)' or outs[0].type != 'tensor(float)'):
        raise ValueError('不相容的 ONNX：本機格式需要 float32 [1,56] → [1,12]；不會自動改尺寸或套用未知控制方式。')
    metadata=session.get_modelmeta().custom_metadata_map
    from redrhex_rl_controller.policy_validation import deployment_metadata_rejection_reasons
    rejected=deployment_metadata_rejection_reasons(metadata)
    if rejected:raise ValueError('ONNX 標記不可部署：'+'; '.join(rejected))
    expected={C.ONNX_OBSERVATION_CONTRACT_KEY:C.OBSERVATION_CONTRACT_ID,
              C.ONNX_ACTION_CONTRACT_KEY:C.ACTION_DECODER_CONTRACT_ID,
              C.ONNX_INPUT_LAYOUT_KEY:C.POLICY_INPUT_LAYOUT_SINGLE,
              C.ONNX_NORMALIZER_KEY:C.NORMALIZER_EMBEDDED}
    for key,value in expected.items():
        if record.get('provenance')=='embedded_contract' and key not in metadata:
            raise ValueError('模型缺少格式說明：請由訓練端附上同名 .policy.json（範本 incoming/policy.template.json），或匯出 ONNX 內嵌格式標記。不能只憑 56→12 尺寸確認相容。')
        if key in metadata and metadata[key]!=value:
            raise ValueError(f'ONNX 內部格式與模型說明不符：{key}={metadata[key]!r}，需要 {value!r}')
    if C.ONNX_TRAINING_ACTION_CLIP_KEY in metadata:
        if float(metadata[C.ONNX_TRAINING_ACTION_CLIP_KEY])!=C.TRAINING_ACTION_CLIP:
            raise ValueError('ONNX training action clip 與本機解碼不符')
    return session


def diagnose(session, record):
    probe=RigPolicy(session, capture=True)
    fractions=[]
    actions=[]; durations=[]
    for i in range(1,33):
        sample=(i,time.monotonic(),*([float(i-1)*25]*6),*([100.]*6))
        started=time.perf_counter()
        target=probe.infer(sample,0. if i==1 else time.monotonic(),0. if i==1 else .2)
        durations.append((time.perf_counter()-started)*1000)
        if not np.isfinite(target).all():raise ValueError('模型推論產生非有限結果')
        fractions.append(target[-1])
        actions.append(probe.last_step['raw_action'])
    actions=np.asarray(actions)
    return dict(profile=record['contract']['profile'],model_id=record['id'],
                model_path=record['model_path'],model_sha256=record['sha256'],
                model_record=record,clip_fraction=max(fractions),probe_count=32,
                raw_action_min=actions.min(axis=0).tolist(),
                raw_action_max=actions.max(axis=0).tolist(),
                saturation_per_channel=(np.abs(actions)>C.TRAINING_ACTION_CLIP).mean(axis=0).tolist(),
                inference_ms=dict(p50=float(np.percentile(durations,50)),p95=float(np.percentile(durations,95)),max=max(durations)),
                warnings=(['診斷輸入有 action 超界被裁切；CPU 通過不表示學習效果正常。'] if max(fractions)>0 else []),
                scope='CPU only; format and finite inference checked, not locomotion qualification')


def command(path, session_id, previous_stamp, now):
    try:
        value = json.loads(path.read_text())
    except FileNotFoundError:
        if previous_stamp: raise ValueError('command disappeared')
        return 0., 0.
    stamp, vx = value['sent_s'], value['vx']
    if (value['session'] != session_id or type(stamp) not in (int,float) or
            type(vx) not in (int,float) or not math.isfinite(stamp) or not math.isfinite(vx) or
            stamp < previous_stamp or stamp > now or now-stamp >= .25 or
            not (vx == 0 or .1 < vx <= .45)):
        raise ValueError('invalid/expired forward command')
    return stamp, vx


class RigPolicy:
    def __init__(self, session, *, capture=False):
        self.session = session
        self.decoder = ActionDecoder()
        self.origin = None
        self.previous = np.zeros(12)
        self.pending = np.zeros(12)
        self.phase = 0.
        self.seq = 0.
        self.started = False
        # Offline audit only. The live path retains no vectors and performs no
        # additional file I/O or second policy inference in the control loop.
        self.capture = capture
        self.last_step = None

    def infer(self, observation, stamp, vx):
        a = np.asarray(observation, dtype=np.float64)
        if a.shape != (14,) or not np.isfinite(a).all() or a[0] <= self.seq:
            raise ValueError('invalid/duplicate native observation')
        self.seq = a[0]
        if self.origin is None:
            self.origin = a[2:8].copy()
        # Tripod forward: raw counts increase on L, decrease on R (see
        # tripod_reference.hpp). Training uses the same signs: L+, R-.
        # Standing's homing/half-turn direction is the opposite; it provides
        # the origin only, not the locomotion sign. Both input and output
        # coordinates must use this same positive counts-to-radians mapping.
        q = np.asarray(C.INIT_MAIN_DRIVE_POS) + ((a[2:8]-self.origin)/COUNTS_PER_RAD)[POLICY_ORDER]
        qdot = (a[8:14]/COUNTS_PER_RAD)[POLICY_ORDER]
        cmd = np.array([vx, 0., 0.])
        if not vx:
            self.decoder.reset()
            self.previous.fill(0); self.pending.fill(0); self.phase=0.
        obs = np.zeros((1,56), dtype=np.float32)
        obs[0,6:9] = [0.,-1.,0.]
        obs[0,9:15] = np.sin(q); obs[0,15:21] = np.cos(q)
        obs[0,21:27] = qdot/(2*math.pi)
        # ABAD q/qdot zero is the named fixed-ABAD fixture assumption.
        obs[0,39:42] = cmd
        obs[0,42:44] = [math.sin(self.phase), math.cos(self.phase)]
        obs[0,44:56] = self.previous
        raw = self.session.run(None, {self.session.get_inputs()[0].name: obs})[0]
        if raw.shape != (1,12) or raw.dtype != np.float32 or not np.isfinite(raw).all():
            raise ValueError('invalid policy output')
        clipped = np.clip(raw[0], -C.TRAINING_ACTION_CLIP, C.TRAINING_ACTION_CLIP)
        decoded = self.decoder.decode(clipped, q, np.zeros(6), cmd,
            np.array([0.,-1.,0.]), C.CONTROL_DT, self.phase)
        # Decoder semantics before historical deployment-only rate limiting;
        # PWM/filter/slew belong exclusively to the native envelope.
        v = decoded.semantic_main_drive_velocity
        if v is None or not np.isfinite(v).all() or np.max(np.abs(v)) > 30.:
            raise ValueError('invalid semantic main target')
        raw_velocity = np.asarray(v)[POLICY_ORDER] * COUNTS_PER_RAD if vx else np.zeros(6)
        if self.capture:
            self.last_step = dict(policy_input=obs[0].copy(), raw_action=raw[0].copy(),
                clipped_action=clipped.copy(), main_position_rad=q.copy(),
                semantic_velocity_rad_s=np.asarray(v).copy(),
                raw_target_counts_s=raw_velocity.copy(), phase=self.phase)
        if vx:
            self.previous = self.pending.copy(); self.pending = clipped.copy()
            self.phase = (self.phase + 2*math.pi*self.decoder.base_gait_frequency_hz*C.CONTROL_DT) % (2*math.pi)
        else:
            self.decoder.reset()
            self.previous.fill(0); self.pending.fill(0)
        return (*a[:2], stamp, vx, *raw_velocity, float(np.mean(np.abs(raw[0]) > 1)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--fd', type=int)
    parser.add_argument('--session')
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--record-json', help='CPU-only immutable model descriptor')
    parser.add_argument('--library-root', type=Path, default=None, help=argparse.SUPPRESS)
    parser.add_argument('--state-dir', type=Path, default=None, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.record_json and not args.check:
        raise ValueError('--record-json is CPU-check only; live selection comes from the model library')
    record=validate_record(json.loads(args.record_json)) if args.record_json else (PolicyLibrary(args.library_root) if args.library_root else PolicyLibrary()).selected()
    session=load_model(record)
    diagnostic=diagnose(session,record)
    if args.check:
        print(json.dumps(diagnostic))
        return
    runner=RigPolicy(session)
    if args.fd is None or not args.session or len(args.session)!=32 or any(c not in '0123456789abcdef' for c in args.session):
        raise ValueError('native private session required')
    # Snapshot the identity actually loaded into RAM. Selection changes after
    # this point affect only a later worker, never this motor session.
    state_dir=args.state_dir or Path.home()/'.local/state/rinbo_control'
    atomic_json(state_dir/'rl'/f'{args.session}.model.json',
                dict(session=args.session,model=record,diagnostic=diagnostic))
    channel = socket.socket(fileno=args.fd)
    # Native owner alone handles normal-stop braking. Group SIGINT must not
    # turn a requested normal stop into a producer crash.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    channel.settimeout(30)
    print('POLICY MODEL '+json.dumps(dict(session=args.session,model_id=record['id'],
          model_path=record['model_path'],model_sha256=record['sha256'])),flush=True)
    channel.sendall(b'RLPREADY')
    path = state_dir/'rl'/f'{args.session}.command.json'
    stamp=0.
    while True:
        packet = channel.recv(OBS.size+1)
        if not packet: return
        if len(packet) != OBS.size: raise ValueError('native packet size mismatch')
        observation = OBS.unpack(packet)
        now=time.monotonic()
        if observation[1]>now or now-observation[1]>=.1:
            raise ValueError('stale native observation')
        stamp,vx=command(path,args.session,stamp,now)
        channel.sendall(TARGET.pack(*runner.infer(observation,stamp,vx)))


if __name__ == '__main__':
    try: main()
    except Exception as exc:
        # The C++ owner detects EOF and publishes disabled before reporting its
        # fatal marker. Do not let the panel signal normal-stop ahead of that.
        print(f'[POLICY WORKER ERROR] {exc}', file=sys.stderr, flush=True)
        sys.exit(1)

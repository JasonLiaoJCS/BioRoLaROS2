"""Pure V13 control, evaluation and artifact contracts (no Isaac imports)."""
from __future__ import annotations
import hashlib
import json
import math
import os
from pathlib import Path
import numpy as np

SCHEMA = 'redrhex.spring-run-v13-research.v1'
TASK = 'RedRhex-SpringRun-V13-Research-v0'
LIMIT = 22.5
DT = 1 / 60
WINDOW = 84
TARGET = .50
ARMS = ('A', 'B', 'C', 'D')
ROOT = Path(__file__).resolve().parents[3]
BANK = ROOT / 'logs/spring_run_v2/recovery/v12_seed42_qualification_20260905_r01/dev_banks/teacher_efficiency.dev-bank.json'
FREEZE = BANK.parent.parent / 'campaign_freeze.json'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def binding(path):
    return {'path': str(Path(path).resolve()), 'sha256': sha(path)}


def verify(ref):
    path = Path(ref['path'])
    if sha(path) != ref['sha256']:
        raise ValueError(f'artifact changed: {path}')
    return path


def write(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    with tmp.open('w') as stream:
        json.dump(data, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.flush(); os.fsync(stream.fileno())
    os.replace(tmp, path)


def schedule(stage, arm, updates):
    if stage not in ('D1', 'D2', 'D3') or arm not in ARMS or updates < 0:
        raise ValueError('invalid schedule identity')
    progress = min(updates / 200, 1.)
    if stage == 'D1':
        return {'alpha': .15, 'independent': 0., 'energy_weight': 0.}
    if stage == 'D2':
        return {'alpha': .15 + .25 * progress, 'independent': 0., 'energy_weight': 0.}
    return {'alpha': .4 if arm == 'A' else .4 + .6 * progress,
            'independent': progress if arm in ('C', 'D') else 0.,
            'energy_weight': 0. if arm == 'D' else 3.}


def target_velocity(actions, reference, *, alpha, independent):
    """Same six-action meaning throughout training; forward motors only.

    Clamp has a straight-through derivative for executed-space distillation.
    Forward values exactly match the physical clip, including saturation.
    """
    import torch
    if actions.ndim != 2 or actions.shape[1] != 6 or reference.shape != actions.shape:
        raise ValueError('expected matching N x 6 actions/reference')
    if not (0 <= alpha <= 1 and 0 <= independent <= 1):
        raise ValueError('blend outside unit interval')
    bounded = actions + (actions.clamp(-1, 1) - actions).detach()
    a = bounded[:, [1, 2, 4]].mean(1)
    b = bounded[:, [0, 3, 5]].mean(1)
    projected = torch.stack((b, a, a, b, a, b), dim=1)
    policy = .5 * LIMIT * (1 + (1 - independent) * projected + independent * bounded)
    # Bypass reference entirely: even a stale reference must have no authority.
    if alpha == 1:
        return policy
    return (1 - alpha) * reference.clamp(0, LIMIT) + alpha * policy


def speed_score(speed, sigma=.04):
    return ((speed - TARGET) / sigma).square().neg().exp()


def energy_cost(energy, distance, tracking, healthy):
    import torch
    valid = healthy & torch.isfinite(energy) & torch.isfinite(distance) & torch.isfinite(tracking)
    valid &= (energy >= 0) & (distance > .001) & (tracking >= .8)
    cost = energy / (12. * 9.81 * distance.clamp(min=.001))
    return torch.where(valid, cost.clamp(0, 5), torch.full_like(cost, 5))


def flight(a):
    a = np.asarray(a, dtype=bool)
    if a.shape != (1200,):
        raise ValueError('flight needs 1200 samples')
    longest = streak = 0
    for airborne in a:
        streak = streak + 1 if airborne else 0
        longest = max(streak, longest)
    events, streak, grounded = [], 0, False
    for i, airborne in enumerate(a[300:]):
        if airborne:
            streak += 1
        else:
            if grounded and streak * DT >= .025: events.append(i)
            grounded, streak = True, 0
    age = (899 - events[-1]) * DT if events else None
    fraction = float(a[300:].mean())
    passed = bool(.03 <= fraction <= .35 and a.mean() <= .35 and longest * DT <= .2 + 1e-9
                  and any(i < 450 for i in events) and any(i >= 450 for i in events)
                  and age is not None and age <= 1.)
    return {'passed': passed, 'fraction': fraction, 'landings': len(events), 'last_landing_age_s': age}


def summarize(trace, *, states):
    """Safety is whole-rollout; fitness uses (5,20]s, independent of seed clock."""
    required = ('vx', 'airborne', 'unsafe', 'reset', 'energy_j')
    n = len(states)
    for key in required:
        if trace[key].shape != (1200, n) or not np.isfinite(trace[key]).all():
            raise ValueError(f'invalid {key} evidence')
    rows = []
    for i, state in enumerate(states):
        v = trace['vx'][300:, i]
        safe = not bool(trace['unsafe'][:, i].any() or trace['reset'][:, i].any())
        mean = float(v.mean())
        halves = [float(v[:450].mean()), float(v[450:].mean())]
        speed = np.exp(-((np.convolve(v, np.ones(WINDOW)/WINDOW, 'valid') - TARGET)/.08)**2)
        speed_pass = bool(np.mean(speed >= .8) >= .8 and math.exp(-((mean-TARGET)/.08)**2) >= .8)
        f = flight(trace['airborne'][:, i])
        distance = float(v.sum() * DT)
        energy = float(trace['energy_j'][-1, i] - trace['energy_j'][299, i])
        cot = energy / (12 * 9.81 * distance) if safe and distance > .001 and energy >= 0 else None
        eligible = bool(safe and mean >= .25 and min(halves) > 0)
        rows.append({'state': state, 'safe': safe, 'mean_speed_m_s': mean, 'half_speeds_m_s': halves,
            'research_eligible': eligible, 'flight': f, 'speed_pass': speed_pass,
            'quality_pass': bool(eligible and speed_pass and f['passed']),
            'speed_error_m_s': abs(mean-TARGET), 'motor_cot': cot})
    return {'scenarios': rows, 'research_eligible': all(r['research_eligible'] for r in rows),
            'quality_pass_count': sum(r['quality_pass'] for r in rows),
            'mean_speed_error_m_s': float(np.mean([r['speed_error_m_s'] for r in rows])),
            'mean_motor_cot': float(np.mean([r['motor_cot'] for r in rows])) if all(r['motor_cot'] is not None for r in rows) else None}


def select_teacher(results):
    eligible = [(arm, results[arm]) for arm in ('A', 'B', 'C')
                if arm in results and results[arm]['research_eligible']]
    return min(eligible, key=lambda x: (-x[1]['quality_pass_count'], x[1]['mean_speed_error_m_s'],
               x[1]['mean_motor_cot'], x[0]))[0] if eligible else None

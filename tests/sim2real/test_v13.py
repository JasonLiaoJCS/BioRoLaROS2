"""Actual V13 export and independent handoff reference; entirely offline."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from tools.sim2real.v13 import (
    DEFAULT_BUNDLE, LEG_ORDER, V13Policy, native_from_flu, pack_frame, replay, self_test,
)


def sensors():
    return dict(linear_velocity_native=[.5, -.1, .2], angular_velocity_native=[.1, .2, .3],
                gravity_native=[0, -1, 0], drive_angle_rad=np.arange(6) / 10,
                drive_velocity_rad_s=np.arange(6) - 3., abad_angle_rad=np.arange(6) / 20,
                abad_velocity_rad_s=np.arange(6) / 30, command=[.5, 0, 0],
                clock_sin_cos=[0, 1])


def test_actual_actor_parity_all_323_cases():
    result = self_test()
    assert result['passed'] and result['cases'] == 323
    assert result['max_abs_error']['actions'] < 1e-4
    assert result['max_abs_error']['drive_velocity_rad_s'] < 1e-4
    assert not result['hardware_ready'] and not result['motor_command_sent']


def test_layout_scaling_and_flu_rotation():
    s = sensors()
    frame = pack_frame(**s, previous_actions=np.arange(6) / 10)
    expected = np.concatenate([s['linear_velocity_native'], s['angular_velocity_native'],
        s['gravity_native'], np.sin(s['drive_angle_rad']), np.cos(s['drive_angle_rad']),
        s['drive_velocity_rad_s'] / 23.4, s['abad_angle_rad'] * 6 / np.pi,
        s['abad_velocity_rad_s'], [.5, 0, 0, 0, 1], np.arange(6) / 10])
    np.testing.assert_allclose(frame, expected, atol=1e-7)
    np.testing.assert_array_equal(native_from_flu([1, 2, 3]), [1, 3, -2])
    assert frame.dtype == np.float32


def test_actual_reference_history_actions_decoder_and_reset():
    spec = importlib.util.spec_from_file_location('handoff_preview', DEFAULT_BUNDLE / 'preview.py')
    reference = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(reference)
    oracle = reference.StudentPreview(DEFAULT_BUNDLE)
    policy = V13Policy()
    frames = []
    for i in range(23):
        if i == 12:
            policy.reset()
            oracle.reset()
            frames = []
        s = sensors()
        s['drive_angle_rad'] += i / 100
        frame = reference.pack_frame(**s, previous_actions=oracle.previous_actions)
        expected = oracle.infer_frame(frame)
        actual = policy.infer(**s)
        for key in expected:
            np.testing.assert_allclose(actual[key], expected[key], atol=1e-7)
        history = actual['observation'][0, 50:].reshape(8, 50)
        for j in range(8):
            np.testing.assert_array_equal(history[j], frames[-1-j] if j < len(frames) else np.zeros(50))
        a = actual['actions']
        group_a = np.mean(a[[1, 2, 4]])
        group_b = np.mean(a[[0, 3, 5]])
        velocity = np.array([-1, -1, -1, 1, 1, 1]) * 11.25 * (
            1 + np.array([group_b, group_a, group_a, group_b, group_a, group_b]))
        np.testing.assert_allclose(actual['drive_velocity_rad_s'], velocity, atol=5e-6)
        frames.append(frame.copy())


@pytest.mark.parametrize('field,value', [
    ('gravity_native', [0, 0, -9.81]), ('clock_sin_cos', [0, 0]),
    ('command', [0, 0, 0]), ('drive_angle_rad', [0] * 5),
    ('linear_velocity_native', [np.nan, 0, 0]), ('abad_velocity_rad_s', [np.inf] * 6),
])
def test_invalid_sensor_faults_session_until_reset(field, value):
    policy = V13Policy()
    policy.infer(**sensors())
    before = policy.history.copy()
    with pytest.raises(ValueError):
        policy.infer(**{**sensors(), field: value})
    np.testing.assert_array_equal(policy.history, before)
    with pytest.raises(ValueError, match='reset'):
        policy.infer(**sensors())
    policy.reset()
    result = policy.infer(**sensors())
    assert not result['observation'][0, 50:].any()


def test_missing_sensors_and_wrong_previous_actions_rejected():
    policy = V13Policy()
    s = sensors()
    del s['linear_velocity_native']
    with pytest.raises(TypeError):
        policy.infer(**s)
    assert policy.faulted
    policy.reset()
    with pytest.raises(ValueError, match='Previous actions'):
        policy.infer_frame(pack_frame(**sensors(), previous_actions=[.5] * 6))


@pytest.mark.parametrize('bad', ['shape', 'dtype', 'nan', 'action_range', 'velocity_range'])
def test_bad_output_does_not_advance_history(bad):
    policy = V13Policy()
    class BrokenSession:
        def run(self, names, values):
            assert names == ['actions', 'drive_velocity_rad_s']
            assert values['observation'].shape == (1, 450)
            actions = np.zeros((1, 6), dtype=np.float32)
            drive = np.zeros((1, 6), dtype=np.float32)
            if bad == 'shape': actions = actions[0]
            if bad == 'dtype': actions = actions.astype(np.float64)
            if bad == 'nan': drive[0, 0] = np.nan
            if bad == 'action_range': actions[0, 0] = 2
            if bad == 'velocity_range': drive[0, 0] = 23
            return actions, drive
    policy.session = BrokenSession()
    with pytest.raises(ValueError):
        policy.infer(**sensors())
    assert policy.faulted and not policy.history.any() and not policy.previous_actions.any()


def write_recording(path, timestamps, **extra):
    rows = []
    for stamp in timestamps:
        row = {k: np.asarray(v).tolist() for k, v in sensors().items()}
        rows.append(dict(timestamp_s=stamp, leg_order=list(LEG_ORDER), **row, **extra))
    path.write_text(''.join(json.dumps(row) + '\n' for row in rows))


def test_replay_logs_named_outputs_and_prevents_overwrite(tmp_path):
    src, dst = tmp_path / 'sensors.jsonl', tmp_path / 'result.jsonl'
    write_recording(src, [1 + i / 60 for i in range(12)])
    result = replay(src, dst)
    assert result['frames'] == 12 and not result['motor_command_sent']
    rows = [json.loads(line) for line in dst.read_text().splitlines()]
    assert len(rows[0]['observation'][0]) == 450
    assert len(rows[-1]['actions']) == len(rows[-1]['drive_velocity_rad_s']) == 6
    with pytest.raises(FileExistsError): replay(src, dst)


@pytest.mark.parametrize('timestamps', [[1, 1], [1, .5], [1, 1.1]])
def test_replay_rejects_duplicates_out_of_order_and_gaps(tmp_path, timestamps):
    src = tmp_path / 'sensors.jsonl'
    write_recording(src, timestamps)
    with pytest.raises(ValueError): replay(src, tmp_path / 'out.jsonl')


def test_explicit_replay_reset_clears_history_after_gap(tmp_path):
    src, dst = tmp_path / 'sensors.jsonl', tmp_path / 'out.jsonl'
    write_recording(src, [1, 2], reset=True)
    replay(src, dst)
    rows = [json.loads(line) for line in dst.read_text().splitlines()]
    assert not np.asarray(rows[-1]['observation'])[0, 50:].any()


def test_changed_model_bytes_rejected(tmp_path):
    manifest = json.loads((DEFAULT_BUNDLE / 'manifest.json').read_text())
    (tmp_path / 'manifest.json').write_text(json.dumps(manifest))
    (tmp_path / Path(manifest['model']['path']).name).write_bytes(b'wrong model')
    with pytest.raises(ValueError, match='hash mismatch'): V13Policy(tmp_path)


def test_v13_does_not_bypass_native_legacy_admission():
    import sys
    root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(root / 'src/rinbo_control'))
    from rinbo_control.policy_models import validate_contract
    with pytest.raises(ValueError):
        validate_contract(json.loads((DEFAULT_BUNDLE / 'manifest.json').read_text()))

"""One-step preparation, inline recording choice, leg check and clearer failures."""
import builtins
import csv
from datetime import datetime

import pytest

from rinbo_control import legcheck, panel_menu
from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_view import command_catalog, native_dashboard
from rinbo_control.plans import friendly_error
from rinbo_control.recording_history import Recording


class Panel(DemoPanelRuntime):
    """Records each request; sensors are only valid after PowerOn, as on the robot."""
    fail = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sent, self.recorded = [], []

    def panel_status(self):
        value = super().panel_status()
        return value and dict(value, sensor_valid=self.sensors)

    def run_action(self, action, data=None, **kwargs):
        self.sent.append(action)
        if action == self.fail:
            raise RuntimeError('CALIBRATION SAFETY STOP: opposite encoder travel: L3 start=-27357')
        if action in ('Calibration', 'Standing'):
            self.recorded.append(self.choose_recording(action))
        chooser, self.choose_recording = self.choose_recording, None
        try:
            return super().run_action(action, **dict(kwargs, data=data) if data else kwargs)
        finally:
            self.choose_recording = chooser


def drive(runtime, tmp_path, monkeypatch, commands):
    commands = iter(commands)
    monkeypatch.setattr(builtins, 'input', lambda _: next(commands))
    monkeypatch.setattr(panel_menu.time, 'sleep', lambda _: None)
    menu(runtime, {}, tmp_path/'settings.json', demo=True)


@pytest.mark.parametrize('answer,recording', [('d', 'dual'), ('y', True), ('n', False)])
def test_ready_runs_four_steps_in_order_with_one_question(tmp_path, monkeypatch, capsys, answer, recording):
    r = Panel(tmp_path)
    drive(r, tmp_path, monkeypatch, ['ready', answer, 'b'])
    assert r.connected and r.sent == ['PowerOn', 'Calibration', 'Standing']
    assert r.recorded == [recording, recording]
    assert '一鍵準備完成，站立保持中' in capsys.readouterr().out


@pytest.mark.parametrize('answer', ['', 'q', '1', 'yes'])
def test_ready_starts_nothing_without_an_explicit_choice(tmp_path, monkeypatch, answer):
    r = Panel(tmp_path)
    drive(r, tmp_path, monkeypatch, ['準備', answer, 'b'])
    assert r.sent == [] and not r.connected


@pytest.mark.parametrize('answer,stop', [('e', 'EmergencyStop'), ('x', 'Stop'), ('s', 'StopMotion')])
def test_stop_keys_work_at_the_ready_prompt(tmp_path, monkeypatch, answer, stop):
    r = Panel(tmp_path)
    drive(r, tmp_path, monkeypatch, ['ready', answer, 'b'])
    assert r.sent == [stop]


@pytest.mark.parametrize('failed,sent', [
    ('PowerOn', ['PowerOn']),
    ('Calibration', ['PowerOn', 'Calibration']),
    ('Standing', ['PowerOn', 'Calibration', 'Standing'])])
def test_ready_ends_at_the_first_failure_and_never_retries(tmp_path, monkeypatch, capsys, failed, sent):
    r = Panel(tmp_path)
    r.fail = failed
    drive(r, tmp_path, monkeypatch, ['ready', 'n', '', 'b'])
    assert r.sent == sent
    text = capsys.readouterr().out
    assert '未完成：停在第' in text and 'L3 的編碼器回讀' in text and '沒有自動重試' in text


def test_ready_rejects_an_unexpected_status(tmp_path, monkeypatch, capsys):
    r = Panel(tmp_path)
    original = r.run_action
    monkeypatch.setattr(r, 'run_action', lambda action, *a, **k: dict(
        original(action, *a, **k), **(dict(status='stopped') if action == 'Calibration' else {})))
    drive(r, tmp_path, monkeypatch, ['ready', 'n', '', 'b'])
    assert r.sent == ['PowerOn', 'Calibration'] and '停在第 3 步' in capsys.readouterr().out


def test_ready_does_not_move_on_stale_sensors(tmp_path, monkeypatch, capsys):
    r = Panel(tmp_path)
    status = r.panel_status
    monkeypatch.setattr(r, 'panel_status', lambda: (value := status()) and dict(value, sensor_valid=False))
    clock = iter(range(10**6))
    monkeypatch.setattr(panel_menu.time, 'monotonic', lambda: next(clock))
    drive(r, tmp_path, monkeypatch, ['ready', 'n', '', 'b'])
    assert r.sent == ['PowerOn'] and '等不到穩定的感測回讀' in capsys.readouterr().out


def test_stop_key_between_steps_powers_off_before_the_next_motion(tmp_path, monkeypatch):
    r = Panel(tmp_path)
    r.cancel = lambda: 'Calibration' in r.sent
    drive(r, tmp_path, monkeypatch, ['ready', 'n', 'b'])
    assert r.sent == ['PowerOn', 'Calibration', 'Stop'] and not r.relay


def test_ctrl_c_between_steps_powers_off(tmp_path, monkeypatch):
    r = Panel(tmp_path)
    def cancel():
        if 'Calibration' in r.sent and 'Stop' not in r.sent:
            raise KeyboardInterrupt
        return False
    r.cancel = cancel
    drive(r, tmp_path, monkeypatch, ['ready', 'n', 'b'])
    assert r.sent == ['PowerOn', 'Calibration', 'Stop']


def test_ready_refuses_while_stopped_by_emergency_or_walking(tmp_path, monkeypatch):
    r = Panel(tmp_path)
    r.connected = r.emergency = True
    drive(r, tmp_path, monkeypatch, ['ready', 'b'])
    assert r.sent == []
    r = Panel(tmp_path)
    drive(r, tmp_path, monkeypatch, ['1', '2', '3', '4', '5', 'ready', 'b'])
    assert r.sent == ['PowerOn', 'Calibration', 'Standing', 'Tripod']


def test_inline_recording_choice_applies_once(tmp_path, monkeypatch):
    r = Panel(tmp_path)
    drive(r, tmp_path, monkeypatch, ['1', '2', '3 d', '4 y', '3', 'b'])
    assert r.sent == ['PowerOn', 'Calibration', 'Standing', 'Calibration']
    # Without a terminal the ordinary question answers "no recording".
    assert r.recorded == ['dual', True, False]


@pytest.mark.parametrize('page', ['w', 'y', 'u'])
def test_inline_choice_never_starts_motion_where_digits_mean_something_else(tmp_path, monkeypatch, page):
    r = Panel(tmp_path)
    drive(r, tmp_path, monkeypatch, ['1', '2', page, '3 d', 'b'])
    assert r.sent == ['PowerOn']


def trace(folder, rows, events=()):
    folder.mkdir(parents=True)
    (folder/'driver-run.json').write_text('{}')
    (folder/'power_samples.csv').write_text('x\n')
    raw = folder/'sbrio'
    raw.mkdir()
    names = ['start_ns']+[f'{name}_{leg.lower()}' for name in ('enable', 'pwm', 'direction', 'enc', 'reset')
                          for leg in legcheck.LEGS]
    with (raw/'driver.csv').open('w', newline='') as stream:
        out = csv.DictWriter(stream, names, restval=0)
        out.writeheader()
        out.writerows(rows)
    (raw/'report.txt').write_text('ok\n')
    (raw/'direction_events.csv').write_text('leg,event\n'+''.join(f'{leg},held\n' for leg in events))


def moving(leg, direction, counts):
    return [{'start_ns': i*10**9, 'enable_'+leg: 1, 'pwm_'+leg: 90, 'direction_'+leg: direction,
             'enc_'+leg: count} for i, count in enumerate(counts)]


NAME = '20261222_160721_{}-'+'a'*32+'_7928'


@pytest.mark.parametrize('leg,direction,good,bad', [
    ('r2', 1, [0, 500, 1000], [0, 9000, -7056]),
    ('l2', 0, [0, -500, -1000], [0, -9000, 7056])])
def test_leg_check_finds_travel_against_the_command_on_both_sides(tmp_path, leg, direction, good, bad):
    trace(tmp_path/NAME.format('Standing'), moving(leg, direction, bad), events=['r1'])
    text = legcheck.report(tmp_path, tmp_path)
    assert f'{leg.upper()}　! 倒轉 105°　發生在錄製第 2.0 秒' in text
    assert f'結論：{leg.upper()} 曾在' in text and '換向保護暫停 1 次' in text
    legs, _ = legcheck.scan(tmp_path/NAME.format('Standing')/'sbrio/driver.csv')
    assert [name for name in legs if legs[name]['lost']] == [leg.upper()]
    trace(tmp_path/NAME.format('Calibration').replace('1607', '1608'), moving(leg, direction, good))
    text = legcheck.report(tmp_path, tmp_path)
    assert '校正' in text and '都沒有倒轉' in text and '沒有出力，無法判斷' in text


def test_leg_check_ignores_commanded_reversal_zeroing_and_partial_rows(tmp_path):
    folder = tmp_path/NAME.format('Calibration')
    rows = moving('r1', 1, [0, 5000])
    rows += [dict(row, start_ns=10**10) for row in moving('r1', 0, [5000, 0])]
    rows += [dict(moving('r1', 1, [0])[0], reset_r1=1, enc_r1=-9000), dict(moving('r1', 1, [0])[0], enc_r1=-9000)]
    trace(folder, rows)
    with (folder/'sbrio/driver.csv').open('a') as stream:
        stream.write('123,1')
    legs, _ = legcheck.scan(folder/'sbrio/driver.csv')
    assert legs['R1']['lost'] == 0


def test_leg_check_explains_missing_data_and_includes_gaits(tmp_path):
    assert '還沒有可以檢查的錄製' in legcheck.report(tmp_path, tmp_path)
    earlier = tmp_path/NAME.format('Tripod').replace('_160721_', '_150000_')
    trace(earlier, moving('r1', 1, [0, 1]))
    assert 'Tripod' in legcheck.report(tmp_path, tmp_path)
    folder = tmp_path/NAME.format('Standing')
    trace(folder, moving('r1', 1, [0, 1]))
    (folder/'sbrio/report.txt').unlink()
    assert '還在取回' in legcheck.report(tmp_path, tmp_path)


def test_leg_check_conclusion_when_nothing_was_driven(tmp_path):
    run = Recording(tmp_path/NAME.format('Standing'), datetime(2026, 12, 22), 'Standing')
    idle = {leg: dict(lost=0., at=None, driven=0) for leg in legcheck.LEGS}
    assert '看不出有沒有倒轉' in legcheck.render(run, idle, 3, dict.fromkeys(legcheck.LEGS, 0))


def test_failed_step_shows_cause_and_next_command_not_a_log_timestamp():
    row = dict(action='Calibration', status='failed', controller_epoch='a',
               reason='[ERROR] [1797926659.858102042] [rinbo_cali]: CALIBRATION SAFETY STOP: opposite encoder travel: L3 start=-1')
    state = dict(motor_fresh=True, power_fresh=True, relay_on=True, voltage=23.7, controller_epoch='a', operations=[row])
    for page in ('main', 'gait'):
        text = native_dashboard(dict(disabled_legs=['L3']), state, '', page=page, width=79)
        assert '! 校正 L3 的編碼器' in text and '→ 腳的方向或零點不對：3 d' in text
        assert '1797926659' not in text and len(text.splitlines()) <= 23


@pytest.mark.parametrize('raw,shown', [
    ('ACK timeout (3.0s): stage=relay; relay state UNKNOWN', '動力沒有接通'),
    ('STANDING SAFETY STOP: motor arbiter Bridge boot/latch epoch changed from a', '重新啟動'),
    ('calibration interrupted before completion', '這次不算數'),
    ('感測器回讀中斷，不能沿用已上電狀態', '馬達沒有動')])
def test_common_failures_are_explained(raw, shown):
    assert shown in friendly_error(raw)


def test_new_commands_are_listed():
    catalog = command_catalog()
    assert all(word in catalog for word in ('ready', 'legcheck', '3 d'))

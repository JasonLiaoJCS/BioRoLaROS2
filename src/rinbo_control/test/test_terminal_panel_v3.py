"""Exercise navigation and command routing without connecting to hardware."""
import builtins
import copy
import socket
import subprocess

from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_view import next_hint, resolve_command


def test_navigation_and_blank_input_never_issue_actions_or_save_preferences(tmp_path, monkeypatch, capsys):
    runtime = DemoPanelRuntime(tmp_path)
    def forbidden(*args, **kwargs):
        raise AssertionError('navigation must not actuate, start processes, or connect')
    monkeypatch.setattr(runtime, 'run_action', forbidden)
    monkeypatch.setattr(runtime, 'safe_off', forbidden)
    monkeypatch.setattr(runtime, 'reconnect', forbidden)
    monkeypatch.setattr(socket, 'socket', forbidden)
    monkeypatch.setattr(subprocess, 'run', forbidden)
    monkeypatch.setattr(subprocess, 'Popen', forbidden)
    settings = {}
    original = copy.deepcopy(settings)
    choices = iter(['m', 'p', 'logs', 'g', 'more', 'w', '3', 'v', 'main', '', 'a', 'a', 'help', 'help-manual', 'models', 'detach'])
    monkeypatch.setattr(builtins, 'input', lambda _: next(choices))
    menu(runtime, settings, tmp_path/'settings.json', demo=True)
    output = capsys.readouterr().out
    for page in ('首頁', '整機操作', '更多功能', '接線快測', '逐腳調機', 'RL / Policy'):
        assert f'Rinbo  /  {page}' in output
    assert '【本終端最近訊息】' in output
    assert settings == original and not (tmp_path/'settings.json').exists()


def test_named_commands_route_once_like_numbers_across_pages(tmp_path, monkeypatch):
    runtime = DemoPanelRuntime(tmp_path)
    actions = []
    original = runtime.run_action
    def record(action, **kwargs):
        actions.append(action)
        return original(action, **kwargs)
    monkeypatch.setattr(runtime, 'run_action', record)
    choices = iter(['connect', 'on', 'cali', 'm', 'stand', 'p', 'tripod',
                    'logs', 'stopmotion', 'main', 'check-policy', 'policy-status', 'detach'])
    monkeypatch.setattr(builtins, 'input', lambda _: next(choices))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)
    assert actions == ['PowerOn', 'Calibration', 'Standing', 'Tripod', 'StopMotion', 'RLPrepare', 'RLStatus']
    assert runtime.relay and runtime.motion is None


def test_commands_are_exact_and_stop_meanings_do_not_depend_on_page():
    assert resolve_command('  CALI ') == '17'
    assert resolve_command('stop') == resolve_command('off') == '4'
    assert resolve_command('stopmotion') == '20'
    assert resolve_command('estop') == '21'
    assert resolve_command('policy') == 'p'  # navigation, not model loading
    assert resolve_command('forward') == '29'
    for typo in ('cal', 'stand now', '17 18', 'on;tripod', 'forward now'):
        assert resolve_command(typo) == typo


def test_guidance_never_reuses_historical_holding_as_live_authority():
    holding = dict(action='Standing', status='holding', request_id='s', controller_epoch='old')
    state = dict(controller_epoch='new', active_operation='s', operations=[holding],
                 motor_fresh=True, power_fresh=True, relay_on=True)
    assert '原生 Standing 保持中' not in next_hint(state)
    holding['controller_epoch'] = 'new'
    state['active_operation'] = None
    assert '原生 Standing 保持中' not in next_hint(state)
    state['active_operation'] = 's'
    assert '原生 Standing 保持中' in next_hint(state)
    state['emergency_latched'] = True
    assert '急停鎖定' in next_hint(state)


def test_pending_record_after_worker_release_does_not_suggest_new_motion():
    state = dict(controller_epoch='new', active_operation=None,
                 operations=[dict(action='Calibration', status='running', controller_epoch='new')],
                 motor_fresh=True, power_fresh=True, relay_on=True)
    assert 'log 確認進度' in next_hint(state)
    assert '18 站立 →' not in next_hint(state)


def test_typo_or_pasted_sequence_does_not_execute(tmp_path, monkeypatch):
    runtime = DemoPanelRuntime(tmp_path)
    def forbidden(*args, **kwargs):
        raise AssertionError('unknown command caused an action')
    monkeypatch.setattr(runtime, 'run_action', forbidden)
    monkeypatch.setattr(runtime, 'reconnect', forbidden)
    choices = iter(['cal', '17 18', 'on;tripod', 'forward now', 'b'])
    monkeypatch.setattr(builtins, 'input', lambda _: next(choices))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)
    assert not (tmp_path/'settings.json').exists()

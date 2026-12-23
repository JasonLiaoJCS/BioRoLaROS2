import builtins
import copy
import json

import pytest

from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.library import save_library
from rinbo_control.panel_view import cell_width, native_dashboard
from rinbo_control.plans import default_plan


def drive(runtime, tmp_path, monkeypatch, commands):
    commands = iter(commands)
    monkeypatch.setattr(builtins, 'input', lambda _: next(commands))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)


def test_wiring_select_once_repeat_and_then_change_leg(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    actions = []
    original = r.wiring_action
    def send(action, data=None):
        actions.append((action, data['leg'], data['kind'], data['value']))
        return original(action, data)
    monkeypatch.setattr(r, 'wiring_action', send)
    drive(r, tmp_path, monkeypatch, ['1', 'w', '1', '', 'j', 'ok', 'k', '看到 SL3',
                                     'R2', 'v', 'a -10', 'w', 'j L3', 'k R3', '接線結果', 'b'])
    assert actions == [('WireTest', 'L1', 'main', 5), ('WireTest', 'L1', 'delta', 20),
                       ('WireTest', 'R2', 'delta', -10), ('WireTest', 'L3', 'main', 5),
                       ('WireTest', 'R3', 'delta', 20)]
    text = capsys.readouterr().out
    assert '目視與回讀相符' in text and '目視不符（sl3）' in text
    assert not (tmp_path/'settings.json').exists()


def test_ephemeral_execution_keeps_saved_plan(tmp_path, monkeypatch):
    r = DemoPanelRuntime(tmp_path)
    calls = []
    monkeypatch.setattr(r, 'needs_calibration', lambda _:False)
    monkeypatch.setattr(r, 'execute', lambda path,*args:calls.append(json.loads(path.read_text())))
    saved = default_plan()
    other = copy.deepcopy(saved)
    other['legs'] = {'R3': dict(mode='relative', move_deg=-5)}
    save_library(tmp_path/'motions.json', {'右後測試':other})
    drive(r, tmp_path, monkeypatch, ['go L1 v 10', 'fav', '1', 'm2', '1', 'b'])
    assert calls[0]['legs'] == {'L1': dict(mode='velocity', speed_deg_s=10)}
    assert calls[1:] == [other,saved]
    assert not (tmp_path/'settings.json').exists()


@pytest.mark.parametrize('width', [37, 47, 63, 79])
def test_narrow_screens_keep_choices_and_stop_keys(width):
    state = dict(motor_fresh=True, power_fresh=True, relay_on=True, voltage=23.72)
    for page in ('main','gait','single','trajectory','data','wire','wire_more','more','manual','policy','settings','logs'):
        text = native_dashboard(dict(disabled_legs=['L3']), state, '', width=width, page=page, wire_leg='R2')
        assert max(map(cell_width, text.splitlines())) <= width
        for value in ('23.72 V', '[s]', '[x]', '[e]'):
            assert value in text


def test_task_shortcuts_and_preview_do_not_start_motion(tmp_path,monkeypatch,capsys):
    runtime = DemoPanelRuntime(tmp_path)
    def no_motion(*args, **kwargs):
        pytest.fail('navigation started a motion')
    monkeypatch.setattr(runtime, 'run_action', no_motion)
    drive(runtime, tmp_path, monkeypatch, ['i','c','回','g','u','2','回','y','1','v','回','b'])
    text = capsys.readouterr().out
    for expected in ('[z] 打包最近一場', '[L2] 左中', '請選腳名', '473 筆', '整機操作'):
        assert expected in text


def test_up_goes_back_one_level_like_chinese_key(tmp_path,monkeypatch,capsys):
    runtime = DemoPanelRuntime(tmp_path)
    monkeypatch.setattr(runtime, 'run_action', lambda *a, **k: pytest.fail('navigation started a motion'))
    drive(runtime, tmp_path, monkeypatch, ['g','u','up','y','up','b'])
    text = capsys.readouterr().out
    assert '[up] 上一層' in text and '[回]' not in text and '整機操作' in text


def test_wiring_results_auto_saved_per_session(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    drive(r, tmp_path, monkeypatch, ['1', 'w', 'wire-status', '1', 'j', 'ok', 'k', '看到 SL3', '接線結果', 'b'])
    files = list((tmp_path/'wiring').glob('wiring_*.txt'))
    assert len(files) == 1 and files[0].name[7:22].replace('_', '').isdecimal()
    report = files[0].read_text(encoding='utf-8')
    assert 'L1　主腳 目視與回讀相符　側擺 目視不符（sl3）' in report
    assert 'R1　主腳 未測　側擺 未測' in report
    assert '更新時間' in report and r.site()['hash'] in report
    assert not list((tmp_path/'wiring').glob('.wiring-*'))
    text = capsys.readouterr().out
    assert '尚無結果' in text and f'已自動存檔：{files[0]}' in text


def test_wiring_save_failure_warns_without_crashing(tmp_path, monkeypatch, capsys):
    from rinbo_control import wiring
    r = DemoPanelRuntime(tmp_path)
    def broken(*_args):
        raise OSError('disk full')
    monkeypatch.setattr(wiring, 'save_results', broken)
    actions = []
    original = r.wiring_action
    monkeypatch.setattr(r, 'wiring_action', lambda a, d=None: (actions.append(a), original(a, d))[1])
    drive(r, tmp_path, monkeypatch, ['1', 'w', '1', 'j', 'ok', 'wire-status', 'b'])
    assert actions == ['WireTest']
    text = capsys.readouterr().out
    assert '接線紀錄未能自動存檔（disk full）' in text and '目視與回讀相符' in text
    assert not (tmp_path/'wiring').exists()


@pytest.mark.parametrize('key,answer', [('q', 'y'), ('0', 'yes'), ('q', '是'), ('0', 'Y')])
def test_quit_powers_off_only_after_confirmation(tmp_path, monkeypatch, key, answer):
    r = DemoPanelRuntime(tmp_path)
    prompts, offs = [], []
    monkeypatch.setattr(r, 'safe_off', lambda: offs.append(1) or True)
    commands = iter([key, answer])
    def reply(prompt):
        prompts.append(prompt)
        return next(commands)
    monkeypatch.setattr(builtins, 'input', reply)
    menu(r, {}, tmp_path/'settings.json', demo=True)
    assert offs == [1]
    assert any('確定要關電並離開' in p for p in prompts)


@pytest.mark.parametrize('answer', ['', 'n', 'q', '否', 'b'])
def test_quit_cancel_keeps_power_and_stays_in_panel(tmp_path, monkeypatch, capsys, answer):
    r = DemoPanelRuntime(tmp_path)
    offs = []
    monkeypatch.setattr(r, 'safe_off', lambda: offs.append(1) or True)
    drive(r, tmp_path, monkeypatch, ['q', answer, 'b'])
    assert offs == []
    assert '已取消離開，未關電' in capsys.readouterr().out


def test_b_exits_without_power_off_prompt(tmp_path, monkeypatch):
    r = DemoPanelRuntime(tmp_path)
    monkeypatch.setattr(r, 'safe_off', lambda: pytest.fail('b must not power off'))
    drive(r, tmp_path, monkeypatch, ['b'])


def test_stop_keys_at_quit_confirmation_still_act(tmp_path, monkeypatch):
    r = DemoPanelRuntime(tmp_path)
    drive(r, tmp_path, monkeypatch, ['q', 'e', 'b'])
    assert r.emergency

import builtins

from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime


def drive(runtime, tmp_path, monkeypatch, commands):
    commands = iter(commands)
    monkeypatch.setattr(builtins, 'input', lambda _: next(commands))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)


def record(runtime, monkeypatch):
    actions = []
    original = runtime.wiring_action
    def send(action, data=None):
        actions.append((action, data['leg'], data['kind'], data['value']))
        return original(action, data)
    monkeypatch.setattr(runtime, 'wiring_action', send)
    return actions


def test_wire_all_walks_every_joint_main_then_abad(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    actions = record(r, monkeypatch)
    steps = []
    for leg in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3'):
        steps += ['', 'ok', '', 'saw S'+leg]
    steps[1:2] = ['what', 'ok']  # invalid observation is asked again
    drive(r, tmp_path, monkeypatch, ['1', 'w', 'wire-all']+steps+['b'])
    assert actions == [('WireTest', leg, kind, value) for leg in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3')
                       for kind, value in (('main', 5), ('delta', 20))]
    text = capsys.readouterr().out
    assert '引導檢查完成' in text and '輸入實際動的通道' in text
    report = next((tmp_path/'wiring').glob('wiring_*.txt')).read_text(encoding='utf-8')
    assert 'R3　主腳 目視與回讀相符　側擺 目視與回讀相符' in report


def test_wire_all_needs_enter_skip_and_chinese_alias(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    actions = record(r, monkeypatch)
    # Anything but Enter/skip/q is refused before a move.
    drive(r, tmp_path, monkeypatch, ['1', 'w', '全部接線', 'go', 'skip', '', 'bad', '跳過', 'q', 'b'])
    assert actions == [('WireTest', 'L1', 'delta', 20)]
    text = capsys.readouterr().out
    assert '請按 Enter 試動' in text and '左前 L1 主腳 +5° 已跳過' in text
    assert '左中 L2 主腳 +5° 已跳過' in text and '已中止引導檢查' in text
    assert 'L1　主腳 未測　側擺 目視不符（異常）' in text


def test_wire_all_abort_after_move_and_stop_key(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    actions = record(r, monkeypatch)
    stops = []
    original = r.run_action
    monkeypatch.setattr(r, 'run_action', lambda a, **k: (stops.append(a), original(a, **k))[1])
    drive(r, tmp_path, monkeypatch, ['1', 'w', 'wire-all', '', 'stop', 'wire-all', 's', 'b'])
    assert actions == [('WireTest', 'L1', 'main', 5)]
    assert stops[-1] == 'StopMotion'
    text = capsys.readouterr().out
    assert 'L1　主腳 回讀到位，待目視' in text and '已送出停止要求' in text


def test_wire_all_skips_abad_with_masked_leg(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path, disabled_legs=['L3'])
    actions = record(r, monkeypatch)
    drive(r, tmp_path, monkeypatch, ['1', 'w', 'wire-all']+['', 'ok']*5+['b'])
    assert actions == [('WireTest', leg, 'main', 5) for leg in ('L1', 'L2', 'R1', 'R2', 'R3')]
    text = capsys.readouterr().out
    assert '略過全部側擺' in text and '引導檢查完成' in text


def test_wire_all_trial_error_aborts_and_needs_link(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    drive(r, tmp_path, monkeypatch, ['w', 'wire-all', 'b'])
    assert '通訊未就緒' in capsys.readouterr().out
    def broken(action, data=None):
        raise RuntimeError('bridge lost')
    monkeypatch.setattr(r, 'wiring_action', broken)
    drive(r, tmp_path, monkeypatch, ['1', 'w', 'wire-all', '', 'b'])
    text = capsys.readouterr().out
    assert '試動未完成，引導檢查已中止：bridge lost' in text

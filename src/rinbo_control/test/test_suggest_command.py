import builtins

from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control import wiring
from rinbo_control.panel_view import suggest_command


def drive(runtime, tmp_path, monkeypatch, commands):
    commands = iter(commands)
    monkeypatch.setattr(builtins, 'input', lambda _: next(commands))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)


def test_suggests_close_english_commands_keeping_arguments():
    assert suggest_command('coutns', extra=wiring.COMMANDS) == '看不懂「coutns」。你是不是要輸入 counts？'
    assert suggest_command('stnad').endswith('stand？')
    assert suggest_command('jgo L2 +5', extra=wiring.COMMANDS).endswith('jog L2 +5？')
    assert suggest_command('wirestatus', extra=('wire-status',)).endswith('wire-status？')
    assert suggest_command('senk', wire=True).endswith('senc？')
    assert suggest_command('senk') is None


def test_no_suggestion_for_short_unrelated_or_exact_words():
    for text in ('', 'zz', 'qqqqqqqq', '急停錯', 'counts', 'L2'):
        assert suggest_command(text, extra=wiring.COMMANDS) is None


def test_panel_shows_hint_without_executing(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    actions = []
    monkeypatch.setattr(r, 'wiring_action', lambda *a, **k: actions.append(a))
    monkeypatch.setattr(r, 'run_action', lambda *a, **k: actions.append(a))
    drive(r, tmp_path, monkeypatch, ['coutns', 'w', 'stnad', 'b'])
    text = capsys.readouterr().out
    assert '看不懂「coutns」。你是不是要輸入 counts？' in text
    assert '看不懂「stnad」。你是不是要輸入 stand？' in text
    assert actions == []
    assert not (tmp_path/'settings.json').exists()


def test_unmatched_input_keeps_original_error(tmp_path, monkeypatch, capsys):
    r = DemoPanelRuntime(tmp_path)
    drive(r, tmp_path, monkeypatch, ['qqqqqqqq', 'b'])
    text = capsys.readouterr().out
    assert '請選選單項目' in text and '看不懂' not in text

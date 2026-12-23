"""Task navigation must remain read-only; compact views retain every command."""
import builtins
import io
import socket
import subprocess
import unicodedata

from rinbo_control.panel_menu import menu
from rinbo_control.screen import clear_panel
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_view import native_dashboard, command_catalog, resolve_command
from rinbo_control.plans import default_plan


def test_all_new_views_are_read_only(tmp_path,monkeypatch,capsys):
    runtime=DemoPanelRuntime(tmp_path)
    def forbidden(*args,**kwargs):raise AssertionError('view caused an action or external process')
    for name in ['run_action','safe_off','reconnect','execute','save_plan','change_legs']:
        monkeypatch.setattr(runtime,name,forbidden)
    monkeypatch.setattr(socket,'socket',forbidden)
    monkeypatch.setattr(subprocess,'run',forbidden)
    monkeypatch.setattr(subprocess,'Popen',forbidden)
    choices=iter(['mmore','pmore','all','plan','last','h','h1','h2','h3','h4','h5',
                  '/關電', '／校正', '/找不到這個字', '', 'b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(choices))
    menu(runtime,{},tmp_path/'settings.json',demo=True)
    text=capsys.readouterr().out
    for word in ['逐腳調機','RL 工具','全部功能','完整逐腳計畫','第一次使用','換 Policy']:
        assert word in text
    assert '可用腳 6/6' in text and '【指令搜尋】校正' in text
    assert 'x 停止並關電' in command_catalog('關電')
    assert '找不到相符指令' in text
    assert not (tmp_path/'settings.json').exists()


def test_detail_replaces_menu_and_does_not_hide_full_terminal_error(tmp_path,monkeypatch,capsys):
    runtime=DemoPanelRuntime(tmp_path)
    error='測試錯誤'*60+' END_OF_ERROR'
    monkeypatch.setattr(runtime,'reconnect',lambda *a:(_ for _ in ()).throw(RuntimeError(error)))
    choices=iter(['1','last','h1','b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(choices))
    menu(runtime,{},tmp_path/'settings.json',demo=True)
    text=capsys.readouterr().out
    last=text.split('【本終端最近訊息】',1)[1].split('Rinbo  /  ',1)[0]
    assert 'END_OF_ERROR' in last and 'Enter 返回' in last
    # Only initial and post-error main dashboards; detail pages have no menu.
    assert text.count('想做什麼？')==2


def test_common_pages_fit_80_by_24_terminal_with_long_results():
    site=dict(disabled_legs=['L3'],revision=18)
    state=dict(motor_fresh=True,power_fresh=True,relay_on=True,voltage=23.7)
    for page in ['main','manual','manual_more','policy','policy_more','settings','logs']:
        text=native_dashboard(site,state,'很長的操作結果'*100,plan=default_plan(),workshop=True,page=page,demo=True)
        assert len(text.splitlines())<=23
        for line in text.splitlines():
            width=sum(2 if unicodedata.east_asian_width(c) in ('W','F') else 1 for c in line)
            assert width<=80,(page,line,width)
        assert '[e] 急停' in text and '現場模式開啟' in text


def test_command_catalog_keeps_every_original_feature():
    catalog=command_catalog()
    for key in ['1','2','3','4','5','6','7','s','x','e','reset',
                'm0','m1','m2','m3','m4','m5','m6','m7','m8','m9',
                'c1','c2','c3','models','check','ps','measure','stop-rl',
                'd','log','hist','help-manual']:
        assert key in catalog
    assert resolve_command('4')=='18' and resolve_command('x')=='4'


def test_clear_screen_only_for_interactive_terminal_and_preserves_scrollback(monkeypatch):
    import sys
    class TTY(io.StringIO):
        def isatty(self):return True
    stream=TTY();monkeypatch.setattr(sys,'stdout',stream)
    monkeypatch.setenv('TERM','xterm-256color')
    clear_panel()
    assert stream.getvalue()=='\033[H\033[2J'
    assert '\033[3J' not in stream.getvalue()
    plain=io.StringIO();monkeypatch.setattr(sys,'stdout',plain)
    clear_panel();assert plain.getvalue()==''


def test_emergency_and_stop_block_remain_visible_on_details():
    for state,word in [(dict(emergency_latched=True),'急停鎖定'),
                       (dict(stop_blocked=True),'停止尚未確認')]:
        assert word in native_dashboard(None,state,'',detail=True)


def test_current_native_failure_is_not_hidden_by_old_terminal_success():
    state=dict(controller_epoch='current',operations=[dict(controller_epoch='current',
        action='Tripod',status='failed',reason='motor feedback stale')])
    text=native_dashboard(None,state,'站立就緒')
    assert 'motor feedback stale' in text and '[log] 詳情' in text
    assert '站立就緒' not in text

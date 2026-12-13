"""Check public command migration against actual offline menu dispatch."""
import builtins
import copy
import pytest
from rinbo_control.console import menu
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_view import native_dashboard, native_message, resolve_command


@pytest.mark.parametrize('page',['main','m','p','a','logs'])
def test_global_sequence_and_stop_are_independent_of_page(tmp_path,monkeypatch,page):
    runtime=DemoPanelRuntime(tmp_path)
    calls=[]
    original=runtime.run_action
    def record(action,**kwargs):
        calls.append(action)
        return original(action,**kwargs)
    monkeypatch.setattr(runtime,'run_action',record)
    off_calls=[]
    old_off=runtime.safe_off
    def off():
        off_calls.append(True)
        return old_off()
    monkeypatch.setattr(runtime,'safe_off',off)
    commands=iter(['1',page,'2','3','4','5','s','e','reset','x','b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(commands))
    menu(runtime,{},tmp_path/'settings.json',demo=True)
    assert calls==['PowerOn','Calibration','Standing','Tripod','StopMotion','EmergencyStop','ResetEmergency']
    assert not runtime.relay and len(off_calls)==3


def test_retired_numbers_never_fall_through_to_old_actions(tmp_path,monkeypatch):
    runtime=DemoPanelRuntime(tmp_path)
    def forbidden(*a,**kw):pytest.fail('retired number performed an action or edited settings')
    for method in ['run_action','safe_off','reconnect','change_legs','tune_limits','execute','save_plan']:
        monkeypatch.setattr(runtime,method,forbidden)
    commands=iter([str(n) for n in range(8,31)]+['b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(commands))
    menu(runtime,{},tmp_path/'settings.json',demo=True)
    assert not (tmp_path/'settings.json').exists()


def test_all_original_entries_have_unambiguous_new_routes():
    # Expected legacy dispatcher IDs: ensures no feature disappears in redesign.
    expected={'1':'1','m1':'2','m2':'3','x':'4','d':'5','c1':'6','m9':'7',
              'c2':'8','m3':'9','m4':'10','m5':'11','m6':'12','m7':'13',
              'm8':'14','c3':'15','2':'16','3':'17','4':'18','5':'19',
              's':'20','e':'21','reset':'22','check':'23','ps':'24','log':'25',
              'hist':'26','measure':'27','6':'28','7':'29','stop-rl':'30', 'm0':'r'}
    assert {key:resolve_command(key) for key in expected}==expected
    assert resolve_command('4')!=resolve_command('off')
    for old in range(8,31):
        with pytest.raises(ValueError):resolve_command(str(old))


def test_pages_show_every_tool_without_overloading_home():
    pages={page:native_dashboard(None,{},'',page=page) for page in ['main','manual','manual_more','policy','policy_more','settings','logs']}
    assert len(pages['main'].splitlines())<=20
    assert 'm1' not in pages['main'] and 'c3' not in pages['main']
    for command in ['m0','m1','m2','m3','m4','m5','m6','m7','m8','m9']:
        assert command in pages['manual']+pages['manual_more']
    assert 'mmore' in pages['manual'] and 'pmore' in pages['policy']
    for command in ['c1','c2','c3']:assert command in pages['settings']
    for command in ['check','ps','measure']:assert command in pages['policy']+pages['policy_more']
    for command in ['log','hist','d']:assert command in pages['logs']
    for text in pages.values():
        assert '[s] 停動作，保留動力' in text and '[x] 停止並關電' in text and '[e] 急停' in text


def test_old_native_hints_display_valid_names_without_mutating_receipts():
    receipt={'operator_message':'Policy 已接管，按 29 送前進命令；不需再次按 28。',
             'data':{'vx':.20,'counts':18,'pwm':3300}}
    before=copy.deepcopy(receipt)
    assert '按 forward' in native_message(receipt['operator_message'])
    assert '按 takeover' in native_message(receipt['operator_message'])
    assert native_message('vx=0.20，3300 PWM')=='vx=0.20，3300 PWM'
    measurements = '電壓 24 V，PWM 18，長按 20 秒，位置 -28 counts。'
    assert native_message(measurements) == measurements
    assert native_message('30 正常停 RL，4 停止並關電。') == 'stop-rl 正常停 RL，off 停止並關電。'
    assert native_message('先按 4 站立，再按 6 接管。') == '先按 4 站立，再按 6 接管。'
    assert receipt==before

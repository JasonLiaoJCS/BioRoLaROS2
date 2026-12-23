import builtins
import json
import socket
import subprocess

from rinbo_control.local_panel import PanelRuntime
from rinbo_control.panel_view import native_dashboard, operation_detail, report_text
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_menu import menu


def op(action='Calibration',status='started',rid='a'*32,epoch='current'):
    return dict(action=action,status=status,request_id=rid,controller_epoch=epoch,exit_code=0,reason='')


def test_ssh_home_does_not_present_old_calibration_as_current():
    state=dict(controller_epoch='current',controller_version='fixture',operations=[op(status='completed',epoch='old')])
    text=native_dashboard(dict(disabled_legs=['R2'],revision=44),state,'')
    assert '屏蔽 R2' in text and '已完成' not in text
    assert '[6] RL 接管' in native_dashboard(None,{},'',page='gait') and '[e] 急停' in text
    assert '[c3] 到位與追蹤限制' in native_dashboard(None,{},'',page='settings')


def test_standing_waits_until_holding_not_just_running(tmp_path,monkeypatch):
    requests=[];current=None;polls=0
    def transport(req,**kwargs):
        nonlocal current,polls
        requests.append(req['action'])
        if req['action']=='Standing':
            current=req['request_id'];return op('Standing','started',current)
        if current is None:return dict(controller_epoch='current',operations=[],events=[],exit_code=0)
        polls+=1
        return dict(controller_epoch='current',events=[],exit_code=0,
                    operations=[op('Standing','running' if polls==1 else 'holding',current)])
    monkeypatch.setattr('rinbo_control.local_panel.time.sleep',lambda _:None)
    r=PanelRuntime(tmp_path,lambda _:None,transport=transport)
    assert r.run_action('Standing')['status']=='holding'
    assert polls==2 and requests.count('Standing')==1
    assert set(requests)=={'Standing','ReadLogs'}


def test_tripod_returns_to_menu_when_running_to_keep_stop_accessible(tmp_path):
    current=None
    def transport(req,**kwargs):
        nonlocal current
        if req['action']=='Tripod':current=req['request_id'];return op('Tripod','started',current)
        return dict(controller_epoch='current',events=[],exit_code=0,
                    operations=[op('Tripod','running',current)] if current else [])
    assert PanelRuntime(tmp_path,lambda _:None,transport=transport).run_action('Tripod')['status']=='running'


def test_own_calibration_progress_does_not_print_other_operations_or_trace(tmp_path):
    output=[];r=PanelRuntime(tmp_path,output.append,transport=lambda *_:None)
    r.pending=op();r.event_epoch='current'
    events=[dict(sequence=1,kind='Tripod',line='OTHER SAFETY STOP'),
            dict(sequence=2,kind='Calibration',line='CALIBRATION TRACE huge raw payload'),
            dict(sequence=3,kind='Calibration',line='L2: RESETTING (waiting for zero feedback)'),
            dict(sequence=4,kind='Calibration',line='CALIBRATION SAFETY STOP: real fault')]
    r.show_events(dict(controller_epoch='current',events=events))
    assert not any('OTHER' in row or 'TRACE' in row for row in output)
    assert any('等待位置歸零回讀' in row for row in output)
    assert any('real fault' in row for row in output)
    assert r.cursor==4


def test_correlated_hall_note_and_history_do_not_fake_current_success():
    def marker(seq,status):return dict(sequence=seq,kind='GUI',line='RSLIP_ACTION_STATUS='+json.dumps(op(status=status)))
    events=[marker(1,'started'),marker(2,'running'),
            dict(sequence=3,kind='Calibration',line='State: DC_SPINNING'),
            dict(sequence=4,kind='Calibration',line='R2: Hall detected!'),
            dict(sequence=5,kind='Calibration',line='DC_SPINNING | t: 0.00'),marker(6,'completed')]
    detail=operation_detail(op(status='completed'),events)
    assert 'R2' in detail['calibration_note'] and '可能' in detail['calibration_note']
    assert operation_detail(op(rid='b'*32),events)['scope']=='unavailable'
    logs=dict(controller_epoch='current',events=events,operations=[op(status='completed'),op(epoch='old')])
    assert '第一原因' not in report_text(logs)
    assert '另有 1 筆' in report_text(logs,history=True)


def test_entire_terminal_flow_and_rl_queries_remain_offline_in_demo(tmp_path,monkeypatch,capsys):
    def forbidden(*_,**__):raise AssertionError('demo contacted hardware/process')
    monkeypatch.setattr(subprocess,'run',forbidden)
    monkeypatch.setattr(subprocess,'Popen',forbidden)
    monkeypatch.setattr(socket,'socket',forbidden)
    choices=iter(['1','2','3','4','5','s','3','4','check','ps','log','hist','a','main','h','b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(choices))
    runtime=DemoPanelRuntime(tmp_path)
    menu(runtime,{},tmp_path/'settings.json',demo=True)
    output=capsys.readouterr().out
    assert 'Rinbo  /  首頁' in output and 'DEMO：未載入實體 ONNX' in output
    assert '馬達控制權：False' in output and '未驗證落地行走' in output
    assert runtime.motion=='Standing' and runtime.relay
    assert not list(tmp_path.rglob('*.calibration.json'))

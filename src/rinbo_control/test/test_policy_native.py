"""Offline native-owner admission, command leases and current-session status."""
import json
import threading
import time
from types import SimpleNamespace
import uuid
import pytest
from rinbo_control.panel_native import Native, NativeFailure
from rinbo_control.panel_protocol import validate, URGENT, MOTION
from rinbo_control.panel_server import Controller


def request(action, data=None):
    req=dict(protocol=1,request_id=uuid.uuid4().hex,action=action,sbrio_ip='192.168.30.254',
             orin_ip='192.168.30.8',ros_domain_id=99)
    if data is not None:req['data']=data
    return req


def ready_native(tmp_path):
    n=Native(tmp_path,lambda *a:None)
    n.rl_session='a'*32;n.motion_kind='RLStart';n.motion_ready=True
    n.motion=SimpleNamespace(process=SimpleNamespace(poll=lambda:None))
    (tmp_path/'rl').mkdir()
    (tmp_path/'rl'/f'{n.rl_session}.status.json').write_text(json.dumps(dict(session=n.rl_session,
        updated_s=time.monotonic(),state='ready',motor_authority=True,policy_computing=True)))
    return n


def test_protocol_is_bounded_and_native_motion_registered():
    assert 'RLStart' in MOTION and 'RLNormalStop' in URGENT
    for vx in (.1,-.2,.46,float('nan'),True):
        with pytest.raises(ValueError):
            validate(request('RLCommand',dict(session='a'*32,vx=vx,sent_s=time.monotonic())))
    validate(request('RLCommand',dict(session='a'*32,vx=.2,sent_s=time.monotonic())))


def test_command_keeps_original_issue_time_and_rejects_replay(tmp_path):
    n=ready_native(tmp_path);stamp=time.monotonic()
    r=request('RLCommand',dict(session=n.rl_session,vx=.2,sent_s=stamp))
    assert n.rl_command(r)['vx']==.2
    saved=json.loads((tmp_path/'rl'/f'{n.rl_session}.command.json').read_text())
    assert saved['sent_s']==stamp
    with pytest.raises(NativeFailure,match='stale/replayed'):n.rl_command(r)
    for bad in (stamp-1,time.monotonic()+10):
        with pytest.raises(NativeFailure):n.rl_command(request('RLCommand',dict(session=n.rl_session,vx=.2,sent_s=bad)))


def test_old_session_dead_process_and_stale_status_never_have_authority(tmp_path):
    n=ready_native(tmp_path)
    with pytest.raises(NativeFailure):
        n.rl_command(request('RLCommand',dict(session='b'*32,vx=.2,sent_s=time.monotonic())))
    n.motion.process.poll=lambda:1
    assert not n.rl_status()['motor_authority']
    n.motion.process.poll=lambda:None
    path=tmp_path/'rl'/f'{n.rl_session}.status.json'
    value=json.loads(path.read_text());value['updated_s']-=1;path.write_text(json.dumps(value))
    assert not n.rl_status()['motor_authority']


def test_rlstart_routes_to_native_launch_after_standing_release(tmp_path,monkeypatch):
    from rinbo_control import rl_operations
    n=Native(tmp_path,lambda *a:None);events=[]
    n.motion_kind='Standing';n.motion_ready=True
    n.runtime.site=lambda:dict(disabled_legs=['L3'])
    n.runtime.probe=lambda:SimpleNamespace(wait_power_ready=lambda *a:events.append('feedback'))
    n.stop_motion=lambda:events.append('release-standing')
    n.runtime._start=lambda *a:events.append(a) or SimpleNamespace()
    monkeypatch.setattr(rl_operations,'prepare',lambda *a:events.append('prepare'))
    monkeypatch.setattr(rl_operations,'workspace_root',lambda:tmp_path)
    r=request('RLStart');value=n.execute(r)
    assert events==['prepare','release-standing','feedback',('rinbo_fsm','rinbo_policy','--session',r['request_id'])]
    assert value['completion']=='not_yet_confirmed' and not n.motion_ready
    assert not (tmp_path/'rl'/f"{r['request_id']}.command.json").exists()


def test_normalstop_uses_verified_disable_without_poweroff(tmp_path):
    n=Native(tmp_path,lambda *a:None);n.motion_kind='RLStart'
    n.stop_motion=lambda **kw:dict(verified=True,power_action='none')
    n.urgent_off=lambda *a,**k:pytest.fail('normal RL stop must not power off')
    assert n.execute(request('RLNormalStop'))['verified']


def test_rl_stop_preemption_never_calls_power_tool(tmp_path):
    c=object.__new__(Controller)
    c.native=SimpleNamespace(urgent_off=lambda *a,**k:pytest.fail('normal stop powered off'))
    c.emit=lambda *a:None
    c.jobs=__import__('queue').PriorityQueue()
    c.lock=threading.RLock()
    # Actual preempt lane must enqueue normal RL stop without an Off request.
    c.preempt(request('RLNormalStop'))
    assert not c.jobs.empty()


def test_terminal_rl_menu_completes_demo_without_connectors(tmp_path,monkeypatch):
    import builtins,socket,subprocess
    from rinbo_control.panel_menu import menu
    from rinbo_control.demo import DemoPanelRuntime
    def forbidden(*a,**k):pytest.fail('demo used external process/socket')
    monkeypatch.setattr(socket,'socket',forbidden)
    monkeypatch.setattr(subprocess,'run',forbidden)
    monkeypatch.setattr(subprocess,'Popen',forbidden)
    answers=iter(['1','2','3','4','6','7','.20','10','b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(answers))
    n=DemoPanelRuntime(tmp_path)
    menu(n,{},tmp_path/'settings.json',demo=True)
    assert [r['action'] for r in n.operations][-2:]==['RLStart','RLNormalStop']
    assert n.motion is None and n.relay


@pytest.mark.parametrize('state',['ready','forward'])
def test_repeated_takeover_keeps_same_live_owner_without_prepare_or_stop(tmp_path,monkeypatch,state):
    from rinbo_control import rl_operations
    n=ready_native(tmp_path);n.motion_id='original-owner';owner=n.motion
    path=tmp_path/'rl'/f'{n.rl_session}.status.json'
    value=json.loads(path.read_text());value['state']=state;path.write_text(json.dumps(value))
    def forbidden(*a,**k):pytest.fail('repeat takeover changed native lifecycle')
    monkeypatch.setattr(rl_operations,'prepare',forbidden)
    n.stop_motion=n.runtime._start=forbidden
    result=n.execute(request('RLStart'))
    assert result['status']=='already_satisfied' and result['session']=='a'*32
    assert n.motion is owner and n.motion_id=='original-owner'
    assert '29' in result['operator_hint'] if state=='ready' else '30' in result['operator_hint']


def test_repeat_takeover_does_not_approve_stale_authority(tmp_path):
    n=ready_native(tmp_path);n.motion.process.poll=lambda:1
    with pytest.raises(NativeFailure,match='readiness is not confirmed'):
        n.execute(request('RLStart'))


def test_client_repeat_takeover_only_reads_current_native_status(tmp_path):
    from rinbo_control.local_panel import PanelRuntime
    calls=[]
    def transport(req,**kwargs):
        calls.append(req['action'])
        assert req['action']=='RLStatus'
        return dict(action='RLStatus',request_id=req['request_id'],status='completed',exit_code=0,
                    data=dict(session='a'*32,motor_authority=True,state='ready',native_state={'readiness':'ready'}))
    result=PanelRuntime(tmp_path,lambda _:None,transport=transport).run_action('RLStart')
    assert calls==['RLStatus'] and result['observation_only']
    assert result['data']['new_motion_started'] is False
    assert 'forward' in result['operator_message']


def test_policy_trace_not_dumped_into_terminal_but_fault_stays(tmp_path):
    from rinbo_control.local_panel import PanelRuntime
    output=[];r=PanelRuntime(tmp_path,output.append);r.event_epoch='test'
    r.show_events(dict(controller_epoch='test',events=[
        dict(sequence=1,kind='RLStart',line='POLICY TRACE {lots: data}'),
        dict(sequence=2,kind='RLStart',line='POLICY READY: confirmed'),
        dict(sequence=3,kind='RLStart',line='POLICY SAFETY STOP: actual reason')]))
    assert output==['POLICY READY: confirmed','POLICY SAFETY STOP: actual reason']


def test_repeat_failure_hint_does_not_claim_historical_authority_is_live():
    from rinbo_control.panel_view import next_hint
    message=next_hint(dict(controller_epoch='now',motor_fresh=True,power_fresh=True,relay_on=True,operations=[
        dict(controller_epoch='now',action='RLStart',status='failed',reason='RLStart requires current native Standing holding; choose 18 first'),
        dict(controller_epoch='now',action='RLStart',status='ready')]))
    assert 'ps 確認' in message and '7 前進' in message and '可能' in message

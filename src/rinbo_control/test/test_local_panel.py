"""No ROS/hardware: real socket client, controller, menu, and mocked native FSM."""
import builtins
import json
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace as NS

import pytest

from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoRuntime
from rinbo_control.local_panel import PanelError, PanelRuntime, exchange
from rinbo_control.panel_native import Native, NativeFailure
from rinbo_control.panel_protocol import validate, target
from rinbo_control.panel_server import Controller, Handler, Server, VERSION
from rinbo_control.plans import default_plan
from test_panel_api import Fake, request, done


@pytest.fixture
def pair(tmp_path):
    controller = Controller(tmp_path, Fake)
    server = Server(str(tmp_path/'socket'), Handler)
    server.controller = controller
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    sent = []
    def transport(req, bootstrap=False):
        sent.append(req)
        return exchange(req, tmp_path/'socket')
    client = PanelRuntime(tmp_path/'client', lambda s: None, transport=transport)
    yield client, controller, sent, transport
    controller.native.block.set()
    controller.shutdown.set()
    controller.worker.join(4)
    server.shutdown(); server.server_close(); thread.join(2)


def test_two_terminals_share_owner_and_close_does_not_stop_it(pair, tmp_path):
    a, controller, sent, transport = pair
    a.run_action('Communications')
    b = PanelRuntime(tmp_path/'b', transport=transport)
    assert b.panel_status()['controller_version'] == VERSION
    assert 'Manual' in b.read()['capabilities']
    assert 'FpgaConsole' not in b.read()['capabilities']
    assert 'PhysicalCleanup' not in b.read()['capabilities']
    a.close(); b.close()
    assert controller.native.events == ['Communications']
    assert sum(r['action'] == 'Communications' for r in sent) == 1


def test_diagnostic_and_connection_pages_request_different_checks(pair):
    client, controller, sent, _ = pair
    client.panel_status()
    client.connection_status()
    client.panel_status()
    assert [req['action'] for req in sent] == ['DiagnosticStatus', 'CheckConnection', 'DiagnosticStatus']
    assert controller.native.events == []


def test_repeated_on_and_final_stop_complete_without_resending(pair):
    client, c, sent, _ = pair
    client.run_action('Communications')
    assert client.run_action('PowerOn')['status'] == 'completed'
    assert client.run_action('PowerOn')['status'] == 'already_satisfied'
    client.safe_off()
    assert client.run_action('Stop')['status'] == 'already_satisfied'
    assert not c.latched
    mutations = [r for r in sent if r['action'] not in ('CheckConnection','ReadLogs')]
    assert len({r['request_id'] for r in mutations}) == len(mutations)


def test_ready_connection_reused_without_reconnect_or_off(pair):
    client, c, sent, _ = pair
    client.run_action('Communications')
    before = list(c.native.events)
    client.ensure_connected('192.168.30.254', 50051, '192.168.30.8')
    assert c.native.events == before


def test_stale_stop_recovery_and_emergency_reset_are_different(pair):
    client, c, _, _ = pair
    client.run_action('Communications')
    c.set_latch(True, reason='old stop timed out')
    client.ensure_connected('192.168.30.254', 50051, '192.168.30.8')
    assert not c.latched
    client.run_action('EmergencyStop', cancellable=False)
    with pytest.raises(PanelError):
        client.run_action('Communications')
    client.run_action('ResetEmergency')
    assert not c.emergency_context


def test_q_sends_one_stop_while_long_request_is_blocked(pair):
    client, c, sent, _ = pair
    c.native.block.clear()
    interrupted = threading.Event()
    old = c.native.interrupt
    def interrupt(action):
        old(action); interrupted.set(); c.native.block.set()
    c.native.interrupt = interrupt
    client.cancel = lambda: True
    from rinbo_control.runtime import Cancelled
    with pytest.raises(Cancelled):
        client.run_action('Communications')
    assert interrupted.is_set()
    assert sum(r['action'] == 'Stop' for r in sent) == 1
    assert not c.native.powered


def test_missing_service_status_and_close_never_bootstrap(tmp_path, monkeypatch):
    def forbidden(*args, **kwargs): raise AssertionError('unexpected bootstrap')
    monkeypatch.setattr('rinbo_control.local_panel.subprocess.run', forbidden)
    client = PanelRuntime(tmp_path, transport=lambda req, **kw: exchange(req, tmp_path/'absent'))
    state = client.panel_status()
    assert state['relay_on'] is None and state['bridge_count'] == 0
    assert client.close()
    assert client.read('ReadLogs')['status'] == 'not_sent'


def test_lost_reply_is_unknown_and_not_retried(tmp_path):
    listener = socket.socket(socket.AF_UNIX)
    listener.bind(str(tmp_path/'lost')); listener.listen()
    seen = []
    def lose():
        connection, _ = listener.accept()
        with connection:
            seen.append(connection.recv(8192))
    t = threading.Thread(target=lose); t.start()
    response = exchange(request('PowerOn'), tmp_path/'lost')
    t.join(2); listener.close()
    assert response['status'] == 'state_unknown' and response['command_sent']
    assert len(seen) == 1


def test_controller_epoch_change_during_wait_does_not_resend(tmp_path):
    sent = []
    def transport(req, **kwargs):
        sent.append(req['action'])
        if req['action'] == 'PowerOn':
            return dict(request_id=req['request_id'], status='started', exit_code=0, controller_epoch='old')
        return dict(exit_code=0, controller_epoch='new', events=[], operations=[])
    client = PanelRuntime(tmp_path, transport=transport)
    with pytest.raises(PanelError, match='已重載'):
        client.run_action('PowerOn')
    assert sent.count('PowerOn') == 1


def test_manual_request_uses_native_payload_and_current_settings(pair, monkeypatch):
    client, c, sent, _ = pair
    plan = default_plan()
    client.prepared_plans['path'] = plan
    client.execute('path', 'current-hash', False)
    req = next(r for r in sent if r['action'] == 'Manual')
    assert req['data'] == dict(plan=plan, site_hash='current-hash')
    assert 'calibrate' not in req['data']
    assert c.native.events == ['Manual']


def test_native_refusal_code_and_data_preserved(pair):
    client, c, _, _ = pair
    c.native.failed = NativeFailure('first native fault', 30, {'epoch':'e', 'generation':7})
    with pytest.raises(PanelError) as exc:
        client.run_action('PowerOn')
    assert exc.value.code == 30
    assert exc.value.response['data']['epoch'] == 'e'
    assert exc.value.response['data']['generation'] == 7


@pytest.mark.parametrize('action,data', [
    ('Manual', {'plan':default_plan(), 'site_hash':'h', 'calibrate':False}),
    ('PowerOn', {'command':'rm -rf /'}),
    ('TuneLimits', {'stage':'standing','updates':{'max_current':99},'dry_run':False,'revision':15}),
    ('TuneLimits', {'stage':'tripod','updates':{'max_pwm':float('nan')},'dry_run':False,'revision':15}),
    ('SetLegMask', {'operation':'shell', 'names':[]}),
])
def test_contract_does_not_accept_shell_or_extra_settings(action, data):
    with pytest.raises(ValueError): validate(request(action, data=data))


def test_custom_port_is_part_of_ownership_and_stop_identity():
    assert target(request()) == ('192.168.30.254','192.168.30.8',99)
    assert target(request(sbrio_port=50052))[-1] == 50052
    with pytest.raises(ValueError): validate(request(sbrio_port=True))


@pytest.mark.parametrize('calibrate', [True, False])
def test_native_manual_reuses_real_workflow_and_correlated_power(tmp_path, monkeypatch, calibrate):
    n = Native(tmp_path, lambda *args: None)
    r = n.runtime
    calls = []
    r.site = lambda: {'hash':'h'}
    r.save_plan = lambda plan, site: 'immutable-plan'
    r.needs_calibration = lambda path: calibrate
    n.stop_motion = lambda **kw: calls.append('stop_motion')
    r._start = lambda *args: calls.append(('start',args))
    original_start = r._start
    original_power, original_off = r.power, r.safe_off
    n.power = lambda mode, **kw: calls.append((mode,kw))
    def execute(path, digest, do_calibrate):
        assert (path,digest,do_calibrate) == ('immutable-plan','h',calibrate)
        r.power('relay')
        r._start('rinbo_fsm','rinbo_manual')
        r.power('sensors')
    r.execute = execute
    value = n.execute(request('Manual', data=dict(plan=default_plan(), site_hash='h')))
    assert value['motion'] == 'completed' and value['sensors_retained']
    assert calls[0] == 'stop_motion'
    assert calls[1][0] == 'relay' and calls[-1][0] == 'sensors'
    assert r._start is original_start and r.power == original_power and r.safe_off == original_off


def test_stop_fence_blocks_new_manual_start_but_not_off(tmp_path):
    n = Native(tmp_path, lambda *args: None); r = n.runtime
    r.site = lambda: {'hash':'h'}; r.save_plan = lambda *a:'path'
    r.needs_calibration = lambda path: False
    n.stop_motion = lambda **kw: None
    starts = []; r._start = lambda *a: starts.append(a)
    def execute(*args):
        n.cancel.set()
        # Urgent Off is still admitted after cancellation.
        r._start('redrhex_lowlevel_bridge','rinbo_power_tool','off')
        r._start('rinbo_fsm','rinbo_manual')
    r.execute = execute
    with pytest.raises(NativeFailure, match='preempted'):
        n.execute(request('Manual', data=dict(plan=default_plan(),site_hash='h')))
    assert starts == [('redrhex_lowlevel_bridge','rinbo_power_tool','off')]


def test_native_settings_are_serialized_and_do_not_bind_empty_session(tmp_path):
    n = Native(tmp_path, lambda *args: None)
    calls = []
    n.runtime.tune_limits = lambda **kw: calls.append(kw) or {'changed':False}
    data = dict(stage='standing', updates={'position_tolerance_counts':1000},dry_run=True,revision=15)
    assert n.execute(request('TuneLimits', data=data)) == {'changed':False}
    assert calls == [data] and n.target is None


def test_terminal_menu_dispatch_preserves_manual_editor_and_stop_choices(tmp_path, monkeypatch, capsys):
    runtime = DemoRuntime(tmp_path)
    runtime.shared_panel = True
    runtime.set_target = lambda *args: None
    calls = []
    def action(kind, **kw):
        calls.append(kind)
        return dict(status='running' if kind == 'Tripod' else 'completed',exit_code=0)
    runtime.run_action = action
    inputs = iter(['m1','2','1','5','3','2','3','4','5','s','e','reset','b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(inputs))
    menu(runtime, {}, tmp_path/'settings.json')
    assert calls == ['PowerOn','Calibration','Standing','Tripod','StopMotion','EmergencyStop','ResetEmergency']
    assert '動作已啟動' in capsys.readouterr().out
    assert json.loads((tmp_path/'settings.json').read_text())['plan']['legs']['L2']['move_deg'] == 5


def test_explicit_zero_stops_but_b_only_detaches(tmp_path, monkeypatch):
    runtime = DemoRuntime(tmp_path); runtime.shared_panel = True
    runtime.set_target = lambda *args: None
    calls = []; runtime.safe_off = lambda: calls.append('Stop') or True
    monkeypatch.setattr(builtins,'input',lambda _:'b')
    menu(runtime, {}, tmp_path/'settings.json')
    assert calls == []
    # 0 asks first; anything but y cancels without cutting power.
    inputs = iter(['0', 'n', 'b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(inputs))
    menu(runtime, {}, tmp_path/'settings.json')
    assert calls == []
    inputs = iter(['0', 'y'])
    monkeypatch.setattr(builtins,'input',lambda _:next(inputs))
    menu(runtime, {}, tmp_path/'settings.json')
    assert calls == ['Stop']


@pytest.mark.parametrize('reuse', [False, True])
def test_native_manual_actual_runtime_sequence_and_calibration_reuse(tmp_path, reuse):
    from test_runtime import Harness
    n = Native(tmp_path, lambda *args: None)
    r = n.runtime = Harness(tmp_path)
    r.valid = r.sensors = reuse
    if reuse: r.calibration_epoch = r.feedback.sensor_epoch
    r.save_plan = lambda *args: 'selected-plan'
    n.stop_motion = lambda **kwargs: None
    def power(mode, *args, **kwargs):
        r.events.append(mode)
        if mode == 'sequence': r.sensors = True
        r.power_touched = mode != 'off'
        return {'exit_code':0}
    n.power = power
    n.urgent_off = lambda *a, **k: power('off')
    result = n.execute(request('Manual', data=dict(plan=default_plan(),site_hash='current')))
    assert result['calibrated'] is not reuse and result['sensors_retained']
    assert r.events.count('motion') == 1
    assert r.events.count('calibration') == (0 if reuse else 1)
    assert ('sequence' in r.events) is (not reuse)
    assert r.events[-1] == 'sensors'
    assert r.power_touched  # retaining sensors is not all-off


@pytest.mark.parametrize('cancelled,stop_action,expect_off', [
    (True,'StopMotion',False), (False,'StopMotion',True),
    (True,'Stop',True), (True,'EmergencyStop',True),
])
def test_manual_cancellation_and_fault_keep_distinct_stop_semantics(tmp_path, cancelled, stop_action, expect_off):
    from test_runtime import Harness
    from rinbo_control.runtime import Cancelled
    n = Native(tmp_path, lambda *args: None); r = n.runtime = Harness(tmp_path)
    r.valid = r.sensors = True
    r.calibration_epoch = r.feedback.sensor_epoch
    r.save_plan = lambda *args:'plan'
    n.stop_motion = lambda **kwargs: None
    off = []
    def off_request(*args, **kwargs):
        off.append(kwargs); r.power_touched = False
    n.urgent_off = off_request
    n.power = lambda *args, **kwargs: setattr(r, 'power_touched', True)
    def run(*args, **kwargs):
        n.cancel.set(); n.stop_action = stop_action
        if cancelled: raise Cancelled('stop requested')
        raise RuntimeError('actual current fault')
    r._run = run
    with pytest.raises(NativeFailure):
        n.execute(request('Manual', data=dict(plan=default_plan(),site_hash='current')))
    assert bool(off) == expect_off


def test_old_controller_reports_upgrade_before_manual_mutation(tmp_path):
    sent = []
    def old(req, **kwargs):
        sent.append(req['action'])
        return dict(exit_code=0, controller_version='panel-flow-v4-20260911')
    r = PanelRuntime(tmp_path, transport=old)
    r.prepared_plans['p'] = default_plan()
    with pytest.raises(RuntimeError, match='尚未載入'):
        r.execute('p','hash',True)
    assert sent == ['CheckConnection']


def test_stale_socket_communications_bootstraps_only_once(tmp_path, monkeypatch):
    stale = socket.socket(socket.AF_UNIX); stale.bind(str(tmp_path/'stale')); stale.close()
    started = []
    server = socket.socket(socket.AF_UNIX)
    def start(*args, **kwargs):
        started.append(args)
        (tmp_path/'stale').unlink()
        server.bind(str(tmp_path/'stale')); server.listen()
        return NS(returncode=0,stderr='')
    monkeypatch.setattr('rinbo_control.local_panel.subprocess.run',start)
    def serve():
        while not started: time.sleep(.01)
        client,_ = server.accept()
        with client:
            req = json.loads(client.recv(8192))
            client.sendall((json.dumps(dict(request_id=req['request_id'],exit_code=0,status='started'))+'\n').encode())
    thread = threading.Thread(target=serve); thread.start()
    answer = exchange(request(), tmp_path/'stale', bootstrap=True)
    thread.join(2); server.close()
    assert answer['status'] == 'started' and len(started) == 1


def test_complete_new_demo_menu_never_accesses_devices(tmp_path, monkeypatch, capsys):
    from rinbo_control.demo import DemoPanelRuntime
    import subprocess
    def forbidden(*args, **kwargs): raise AssertionError('demo touched device/process/socket')
    monkeypatch.setattr(subprocess,'run',forbidden)
    monkeypatch.setattr(subprocess,'Popen',forbidden)
    monkeypatch.setattr(socket,'socket',forbidden)
    values = iter(['1','2','3','4','5','s','e','reset','x','b'])
    monkeypatch.setattr(builtins,'input',lambda _:next(values))
    runtime = DemoPanelRuntime(tmp_path)
    menu(runtime,{},tmp_path/'settings.json',demo=True)
    assert not runtime.relay and not runtime.emergency
    assert 'reset 復歸' in capsys.readouterr().out
    assert not list(tmp_path.rglob('*.calibration.json'))


def test_completion_not_observable_until_admission_is_released(pair):
    client, c, sent, _ = pair
    entered, release = threading.Event(), threading.Event()
    retire = c.retire_work
    def delayed(req):
        entered.set(); release.wait(2); retire(req)
    c.retire_work = delayed
    req = request('Communications')
    c.submit(req)
    assert entered.wait(2)
    responses = []
    waiter = threading.Thread(target=lambda: responses.append(c.submit(request('CheckConnection'))))
    waiter.start()
    try:
        time.sleep(.03)
        assert not responses  # cannot see completed with stale active_operation
    finally:
        release.set(); waiter.join(2)
    assert responses[0]['active_operation'] is None
    assert responses[0]['operations'][0]['status'] == 'completed'
    assert c.submit(request('PowerOn'))['status'] == 'started'

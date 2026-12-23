import os
import pty
import termios
import threading
import time

import pytest

from rinbo_control.panel_protocol import validate
from rinbo_control.tripod_monitor import TripodMonitor, render, stop_reason, watch
from rinbo_control.panel_server import Controller
from test_panel_api import Fake, done, request


def test_trace_fault_and_operation_history(tmp_path):
    ctl = Controller(tmp_path, Fake)
    try:
        req = request('Tripod')
        ctl.submit(req)
        assert done(ctl,req)['status']=='running'
        ctl.native.motion_id = req['request_id']
        ctl.emit('Tripod','Safety limits | max_pwm=3300 start_ratio=8.00 target_ratio=2.00')
        for stamp,ratio in [(1.1,5.0),(1.2,4.9),(2.2,4.7)]:
            ctl.emit('Tripod',f'TRIPOD_TRACE frame_s={stamp} phase=RUNNING startup_s=8 tau=1 ratio={ratio} | L1 ...')
        ctl.emit('Tripod','TRIPOD_PREFAULT frame_s=0 phase=STARTUP ratio=8.00')
        ctl.emit('Tripod','TRIPOD_POSITION_WARNING leg=L1 action=continue')
        view = ctl.submit(request('TripodStatus'))['data']
        assert view['history']==[4.9,4.7] and view['ratio']==4.7 and view['target']==2
        assert view['active'] and not view['reason']
        ctl.tripod.last -= 2
        assert '最後回報' in render(ctl.submit(request('TripodStatus'))['data'])
        raw='TRIPOD SAFETY STOP: bus undervoltage ch7=14.9535V threshold=18V'
        ctl.emit('Tripod',raw)
        ctl.finish(req['request_id'],'failed',20,raw)
        view=ctl.submit(request('TripodStatus'))['data']
        assert not view['active'] and '14.95 V' in view['reason'] and '18 V' in view['reason']
        assert '4.70' in render(view)
    finally:
        ctl.shutdown.set()
        ctl.worker.join(2)
    restored=Controller(tmp_path,Fake)
    try:
        assert restored.submit(request('TripodStatus'))['data']==view
        assert not restored.native.events
    finally:
        restored.shutdown.set()
        restored.worker.join(2)


@pytest.mark.parametrize('raw,words',[
    ('/motor/state stale for 0.271006s','0.271 秒'),
    ('motor arbiter heartbeat became stale after arming; age_s=0.255669 limit_s=0.250000','0.250 秒'),
    ('leg current limit max=6.3623A threshold=5A','6.36 A'),
    ('controlled shutdown timeout','減速停步超過時限'),
])
def test_stopping_evidence(raw,words):
    assert words in stop_reason(raw)


@pytest.mark.parametrize('value',[float('inf'),float('nan'),False,0,-2,'2'])
def test_invalid_target_ratio(value):
    with pytest.raises(ValueError):
        validate(request('SetTripodRatio',data={'target_ratio':value}))


def test_file_playback_reports_file_speed_only_while_playing():
    data = dict(selection={'cycle':'mixed606','speed':.1}, phase='起步對位',
                active=True, ratio=8, target=10, history=[8, 10])
    assert 'T ratio' not in render(data) and '播放指令' not in render(data)
    data.update(phase='行走中', ratio=20)
    text = render(data)
    assert '0.05×' in text and '0.1×' in text and '4.733 秒' in text
    assert 'T ratio' not in text and '最近變化' not in text
    data.update(active=False, phase='已停步', reason='操作者要求正常停步')
    assert '播放指令' not in render(data) and data['reason'] in render(data)


def test_slow_readback_does_not_block_estop_or_return():
    master, slave = pty.openpty()
    original = termios.tcgetattr(slave)
    started, release, sent = (threading.Event() for _ in range(3))
    class Slow:
        def read(self,action):
            assert action=='TripodStatus'
            started.set()
            release.wait(3)
            return dict(data={})
        def run_action(self,action,wait,cancellable):
            assert (action,wait,cancellable)==('EmergencyStop',False,False)
            sent.set()
            return dict(status='started')
    viewer = threading.Thread(target=watch,args=(Slow(),1,lambda _:None),kwargs=dict(fd=slave,interval=.03))
    viewer.start()
    try:
        assert started.wait(1)
        os.write(master,b'e')
        assert sent.wait(.4)
        os.write(master,b'b')
        viewer.join(.4)
        assert not viewer.is_alive() and termios.tcgetattr(slave)==original
    finally:
        release.set()
        os.close(master)
        os.close(slave)


def test_reverse_warning_is_advisory_and_local_to_each_run():
    monitor = TripodMonitor()
    monitor.begin('first', {'leg':'R3'})
    warning = ('[WARN] TRIPOD_REVERSE_WARNING leg=R3 back=1025 ms=24.619 '
               'ratio=5.541968 advance=976.6 actual=2300 pwm=1628 source_seq=15494 mode=warn_only')
    for line in (warning, warning, warning.replace('1025','nan')):
        monitor.observe(line)
    d = monitor.snapshot()
    assert d['active'] and not d['reason'] and d['reverse_count']==1
    assert '右後 R3' in render(d) and '1,025 格' in render(d) and '5.54' in render(d)
    monitor.observe(warning.replace('15494','15495'))
    monitor.finish('completed','')
    assert monitor.snapshot()['reverse_count']==2
    assert monitor.snapshot()['phase']=='已停步'
    monitor.begin('second', {'cycle':'mixed606', 'speed':1.0})
    monitor.observe(warning)
    assert not monitor.snapshot()['reverse_last']
    cycle = warning.replace('TRIPOD_', 'CYCLE_').replace('5.541968', '2')
    monitor.observe(cycle)
    monitor.observe(cycle)
    d = monitor.snapshot()
    assert d['active'] and d['reverse_count'] == 1 and not d['reason']
    assert '播放 0.5×' in render(d) and 'T ratio' not in render(d)
    monitor.begin('third')
    monitor.observe(cycle)
    assert not monitor.snapshot()['reverse_last']


def test_tracking_peaks_are_per_frame_and_mode():
    m = TripodMonitor()
    m.begin('first')
    m.observe('Safety limits | max_pwm=3300 start_ratio=8 target_ratio=1')
    line = ('TRIPOD_TRACE frame_s=10 phase=RUNNING ratio=5.55'
            ' | L2 masked=0 signed_error=-2749.2165 pwm_output=12'
            ' | R3 masked=0 signed_error=0 pwm_output=-1720'
            ' | L3 masked=1 signed_error=5000 pwm_output=3300')
    m.observe(line)
    m.observe('TRIPOD_POSITION_WARNING leg=L2 signed_error=-9300 abs_error=9300 warning_threshold=9000')
    screen = render(m.snapshot())
    assert 'L2 18.00°' in screen and 'R3 1720 / 3300' in screen and '9,300 格' in screen
    assert '停止原因' not in screen and '步態照常' not in screen
    m.observe('TRIPOD_TRACE frame_s=11 phase=RUNNING ratio=5 | L2 masked=0 signed_error=nan pwm_output=inf')
    assert not m.snapshot()['tracking']
    m.begin('second', {'leg':'R3'})
    m.observe(line)
    assert m.snapshot()['tracking']['error_leg']=='R3'
    assert not m.snapshot()['warning'] and not m.snapshot()['pwm_limit']
    m.finish('failed','TRIPOD SAFETY STOP: controlled shutdown timeout')
    screen=render(m.snapshot())
    assert '最後回報最大偏差' in screen and screen.index('停止原因') < screen.index('最大偏差')


def test_idle_stop_does_not_relabel_previous_run(tmp_path):
    ctl = Controller(tmp_path, Fake)
    try:
        req = request('Tripod')
        ctl.submit(req)
        assert done(ctl, req)['status']=='running'
        ctl.finish(req['request_id'],'failed',20,'TRIPOD SAFETY STOP: controlled shutdown timeout')
        stop = request('Stop')
        ctl.submit(stop)
        done(ctl, stop)
        view = ctl.submit(request('TripodStatus'))['data']
        assert 'stop' not in view and '減速停步超過時限' in view['reason']
    finally:
        ctl.shutdown.set()
        ctl.worker.join(2)

import csv
import json
import time

import pytest

from rinbo_control import experiment as ex
from rinbo_control.cycle_file import samples,prepare,MODEL,PERIOD
from rinbo_control.fpga_view import Dashboard
from rinbo_control.panel_server import Controller
from test_panel_api import Fake, request, done


def frame():
    return dict(protocol=3,updates=5,age_ms=1,read_status=0,power_register=[1,1,0],
                motors=[dict(id=i,pos=1000+i,servo_encoder=600+i,servo_target=900+i) for i in range(6)],
                channels=[dict(id=i,voltage=20+i,current=.2,voltage_factor=.01) for i in range(8)])


def test_fpga_full_capture_fresh_stale_disconnect(tmp_path,monkeypatch):
    def no_backend():
        pytest.fail('unexpected connection or hardware lifecycle operation')
    view=Dashboard(no_backend,tmp_path)
    monkeypatch.setattr(view,'start',lambda:None)
    view.begin()
    f=frame();view.sample(json.dumps(f))
    assert view.last['R3_pos']==1005 and view.last['power_register_signal']==1
    assert '即時' in view.report()
    assert '1005' in view.report('legs') and '右後 R3' in view.report('legs')
    assert '27.000' in view.report('power') and '整機供電' not in view.report('power')
    assert 'CH0' in view.report('power') and 'CH7' in view.report('power')
    power = view.report('power')
    assert '總電流未確認' in power and 'L1、L3 實體腳位待目視' in power
    for index, leg in enumerate(('—', '—', 'L1*', 'R1', 'L2', 'R2', 'R3', 'L3*')):
        line = next(line for line in power.splitlines() if line.startswith(f'CH{index} '))
        assert line.split()[3] == leg
    view.seen-=3
    assert '過期' in view.report()
    f.update(age_ms=2500)
    view.sample(json.dumps(f))
    view.sample('connection lost')
    assert view.rows==3 and view.last['7_voltage']==27
    view.end()
    rows=list(csv.DictReader(view.paths[0].open()))
    assert rows[0]['7_voltage_factor']=='0.01' and rows[1]['error']=='stale'
    assert rows[0]['R3_servo_encoder']=='605' and rows[0]['R3_servo_target']=='905'
    assert len(rows)==3 and rows[2]['error']
    assert json.loads(view.paths[1].read_text().splitlines()[-1])['wire']=='connection lost'


def test_automatic_recording_outlives_client_until_motion_fault(tmp_path,monkeypatch):
    actions=[]
    def recorder(action,**kw):
        actions.append((action,kw))
        return dict(status='recording',recording=True,run_dir='/data/first')
    monkeypatch.setattr(ex,'call',recorder)
    class Backend(Fake):
        def check_cancel(self): assert not self.cancel.is_set()
    c=Controller(tmp_path,Backend)
    try:
        q=request('Tripod',record=True)
        c.submit(q)
        assert done(c,q)['status']=='running' and len(actions)==1
        c.finish(q['request_id'],'failed',20,'TRIPOD SAFETY STOP: hard leg current exceeds 10A')
        c.recorder.pool.submit(lambda:None).result(2)
        assert actions[-1]==('stop',dict(expected='/data/first'))
        assert not list(tmp_path.glob('motion-record-*'))
        assert c.native.events==['Tripod']
    finally:
        c.shutdown.set()
        c.worker.join(2)
        c.recorder.pool.shutdown()


def test_manual_recording_is_not_closed_by_test(tmp_path,monkeypatch):
    calls=[]
    def recorder(action,**kw):
        calls.append(action)
        return dict(status='already_recording',recording=True,run_dir='/manual')
    monkeypatch.setattr(ex,'call',recorder)
    m=ex.MotionRecorder(tmp_path,lambda *a:None)
    q=request('WireTest')
    m.start(q);m.finished(q['request_id']);m.pool.shutdown()
    assert calls==['start']


def test_mixed606_native_standing_without_cad_measurements(tmp_path):
    rows=samples()
    assert MODEL==('LF','LM','LR','RF','RM','RR')
    assert list(rows[0][1:7])==pytest.approx([1.839572,-.496311,1.778950,-.581543,1.777244,-.442064],abs=1e-5)
    assert rows[-1][0]<PERIOD
    site=dict(hash='abc')
    plan=json.loads(prepare(tmp_path,site,.1).read_text())
    assert plan['reference']=='tripod-standing' and plan['rows']==rows
    assert plan['site_hash']=='abc' and plan['speed']==.1
    with pytest.raises(ValueError,match='實測'):
        prepare(tmp_path,site,.1,measured=True)
    legs = {leg:dict(standing_model_rad=.2,forward_rad_per_raw_count=.001)
            for leg in ('L1','L2','L3','R1','R2','R3')}
    (tmp_path/'mixed606-standing.json').write_text(json.dumps(
        dict(model='mixed606',site_hash='abc',verified=True,legs=legs)))
    assert json.loads(prepare(tmp_path,site,.1).read_text())==plan
    cad=json.loads(prepare(tmp_path,site,.1,measured=True).read_text())
    assert cad['reference']=='measured-cad' and cad['standing']==[.2]*6
    from rinbo_control.main_encoder import COUNTS_PER_RAD
    assert cad['scales']==[COUNTS_PER_RAD]*3+[-COUNTS_PER_RAD]*3


def test_download_integrity(tmp_path):
    import hashlib
    path=tmp_path/'run.tar.gz'
    path.write_bytes(b'1234')
    data=dict(recording=False,export=dict(path=str(path),bytes=4,sha256=hashlib.sha256(b'1234').hexdigest()))
    assert 'scp ' in ex.report(data)
    path.write_bytes(b'5678')
    with pytest.raises(RuntimeError,match='SHA-256'):
        ex.report(data)


def test_stop_download_targets_the_recorded_run(tmp_path, monkeypatch):
    from rinbo_control.tripod_monitor import render
    monkeypatch.setenv('SSH_CONNECTION', '192.0.2.9 12345 192.0.2.10 2222')
    directory = tmp_path/'120000_Tripod-abc_10'
    directory.mkdir()
    (tmp_path/'120100_Tripod-def_10').mkdir()
    command = ex.transfer(directory, directory=True).splitlines()[-1]
    assert command.startswith('scp -r -P 2222 ') and '@192.0.2.10:' in command
    assert str(directory) in command and command.endswith('" .')
    assert command in ex.stop_download_hint('Tripod-abc', tmp_path)
    assert 'scp ' not in ex.stop_download_hint(None, tmp_path)
    recording = dict(state='已收到開始錄製確認', path=str(directory))
    assert command not in render(dict(recording=recording))
    recording['state'] = '已確認關檔'
    assert command in render(dict(recording=recording))


def test_hall_turn_requires_dual_recording_and_exact_payload():
    from rinbo_control.panel_protocol import validate
    req = request('Calibration', data={'measure': 'hall-turn'}, record=True, dual=True)
    assert validate(req) == req
    with pytest.raises(ValueError):
        validate({k: v for k, v in req.items() if k != 'dual'})
    with pytest.raises(ValueError):
        validate(dict(req, data={'measure': 'manual'}))
    assert validate(request('Calibration'))['action'] == 'Calibration'


def test_taking_over_a_recording_cannot_deadlock_with_status_polls(tmp_path, monkeypatch):
    """Standing → Tripod while recording froze every panel request, stops included."""
    import json
    import threading
    from rinbo_control import experiment
    controller = threading.RLock()        # held by the panel server around status()
    polling, release = threading.Event(), threading.Event()
    lines = []
    def emit(kind, line):
        polling.set()
        release.wait(2)
        with controller:
            lines.append(line)
    recorder = experiment.MotionRecorder(tmp_path, emit)
    folder = tmp_path/'run'
    folder.mkdir()
    (folder/'driver-run.json').write_text('{}')
    recorder.owned['a'*32] = str(folder)
    monkeypatch.setattr(experiment, 'call', lambda *a, **k: dict(
        recording=True, run_dir=str(folder), status='already_recording'))
    monkeypatch.setattr(experiment.driver, 'lost', lambda *a: False)
    req = dict(request_id='b'*32, action='Tripod', record=True, dual=True)
    starting = threading.Thread(target=recorder.start, args=(req,), daemon=True)
    starting.start()
    assert polling.wait(2)
    def poll():
        with controller:
            release.set()
            recorder.status('b'*32)
    reader = threading.Thread(target=poll, daemon=True)
    reader.start()
    reader.join(3); starting.join(3)
    assert not reader.is_alive() and not starting.is_alive()
    assert recorder.owned == {'b'*32: str(folder)} and '接管繼續錄製' in lines[0]
    assert json.loads((tmp_path/('motion-record-'+'b'*32+'.json')).read_text())['run_dir'] == str(folder)

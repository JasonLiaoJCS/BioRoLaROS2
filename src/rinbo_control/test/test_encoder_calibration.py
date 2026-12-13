import builtins
import copy
import json
import math
import time
from types import SimpleNamespace

import pytest

from rinbo_control.encoder_calibration import FIELDS, append_point, capture, fit_points, wizard
from rinbo_control.demo import DemoPanelRuntime


def sample(counts=0., **kwargs):
    return dict(raw=dict.fromkeys(FIELDS, counts), source_ns=kwargs.get('stamp', time.time_ns()),
                source_frame=kwargs.get('frame', 'bridge'), motor_authority=False,
                power_relay_on=kwargs.get('relay', False), motor_output_enabled=False)


def draft():
    return dict(site_hash='site', channels={})


def test_fit_signed_scale_zero_and_independent_validation():
    points=[dict(counts=1000,angle_deg=0),dict(counts=800,angle_deg=20),dict(counts=600,angle_deg=39)]
    value=fit_points(points)
    assert value['sign']==-1
    assert value['zero_counts']==1000
    assert value['rad_per_count']==pytest.approx(math.pi/1800)
    assert value['validation_error_deg']==pytest.approx(1)
    assert value['validation_predicted_deg']==pytest.approx(40)


@pytest.mark.parametrize('points',[
    [dict(counts=1,angle_deg=0)]*3,
    [dict(counts=1,angle_deg=a) for a in (0,10,20)],
    [dict(counts=i,angle_deg=a) for i,a in enumerate((0,10,float('nan')))],
])
def test_missing_or_frozen_data_cannot_produce_calibration(points):
    with pytest.raises(ValueError):fit_points(points)


def test_changed_site_epoch_duplicate_or_powered_sample_rejected():
    value=draft()
    append_point(value,'r1',0,sample(stamp=10),'site')
    original=copy.deepcopy(value)
    for s,h in ((sample(stamp=20),'other'),(sample(stamp=10),'site'),
                (sample(stamp=20,frame='new'),'site'),(sample(stamp=20,relay=True),'site')):
        with pytest.raises(ValueError):append_point(value,'r1',10,s,h)
        assert value==original


def test_capture_refuses_power_without_sending_any_commands(monkeypatch):
    class FakeFeedback:
        closed=False
        def fresh(self,topic):return SimpleNamespace(power=True)
        def close(self):self.closed=True
    fb=FakeFeedback()
    monkeypatch.setattr('rinbo_control.feedback.Feedback',lambda:fb)
    with pytest.raises(ValueError,match='動力仍開啟'):capture()
    assert fb.closed


def test_capture_preserves_twelve_raw_channels_and_bridge_identity(monkeypatch):
    now=time.time_ns()
    msg=SimpleNamespace(header=SimpleNamespace(seq=42,frame_id='acq:7:90:42',
        stamp=SimpleNamespace(sec=now//10**9,nanosec=now%10**9)))
    for i,field in enumerate(FIELDS):
        setattr(msg,field,SimpleNamespace(**{'position' if i<6 else 'position_encoder':100+i}))
    class FakeFeedback:
        motor_output=(False,time.monotonic())
        previous={'/motor/state':(now,42,b'bridge-id')}
        closed=False
        def fresh(self,topic):
            return msg if topic=='/motor/state' else SimpleNamespace(power=False,digital=True,signal=True)
        def writers(self):return []
        def close(self):self.closed=True
    fb=FakeFeedback()
    monkeypatch.setattr('rinbo_control.feedback.Feedback',lambda:fb)
    value=capture()
    assert value['raw']==dict(zip(FIELDS,range(100,112)))
    assert value['source_frame']=='acq:7:42' and value['source_clock']=='acq:7:90:42'
    assert value['source_gid']==b'bridge-id'.hex()
    assert value['motor_authority'] is False and fb.closed


def test_measurement_menu_records_raw_evidence_without_actuation(tmp_path,monkeypatch,capsys):
    runtime=DemoPanelRuntime(tmp_path)
    def forbidden(*args,**kwargs):raise AssertionError('measurement must not actuate')
    monkeypatch.setattr(runtime,'safe_off',forbidden)
    monkeypatch.setattr(runtime,'run_action',forbidden)
    monkeypatch.setattr(runtime,'reconnect',forbidden)
    samples=iter([sample(1000,stamp=10),sample(800,stamp=20),sample(600,stamp=30)])
    monkeypatch.setattr(runtime,'encoder_sample',lambda:next(samples))
    entries=iter(['1','r1','0','fixture mark, clockwise positive',
                  '1','r1','20','1','r1','40','2','0'])
    wizard(runtime,tmp_path,lambda _:next(entries),print,demo=True)
    files=list(tmp_path.glob('encoder-measurements/*/measurements.json'))
    assert len(files)==1
    content=json.loads(files[0].read_text())
    assert content['demo'] is True
    assert len(content['channels']['r1']['points'])==3
    assert content['channels']['r1']['points'][0]['sample']['raw']['sr3']==1000
    assert '核對誤差 +0.000°' in capsys.readouterr().out
    assert not list(tmp_path.rglob('*.calibration.json'))

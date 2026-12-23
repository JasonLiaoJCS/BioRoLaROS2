import json
from rinbo_control.fpga_view import Dashboard
from rinbo_control.tripod_monitor import render


def test_directions_and_stale(tmp_path):
    dashboard=Dashboard(None,tmp_path)
    frame=dict(protocol=3,read_status=0,age_ms=1,updates=1,
               power_requested=[1,1,1],power_register=[1,1,1],
               motors=[dict(id=i,requested_dir=int(i<3),fast_dir=int(0<i<3),
                            enc_delta=10 if i<4 else -10,dir_age_ms=1) for i in range(6)],
               channels=[dict(id=i) for i in range(8)])
    frame['motors'][2].update(fast_dir=-1,enc_delta=None)
    frame['motors'][5]['dir_age_ms']=350
    frame['motors'][4]['dir_misses']=1
    dashboard.sample(json.dumps(frame))
    data=dict(active=True,ratio=2,directions=dashboard.directions())
    view=render(data)
    assert 'L1 +/−/+' in view and 'R1 −/−/+' in view
    assert '暫存器與要求不同　L1' in view and '回讀與出力相反　R1' in view
    assert 'L3 +/?/?' in view and 'R3 過期' in dashboard.report('legs')
    assert 'L1 +/−/+' not in render(dict(data,stale=True))
    assert '曾讀回不同或失敗　R2' in view
    dashboard.seen-=2
    assert '等待最新' in dashboard.directions()[0]


def test_transient_input_and_power_trace(tmp_path):
    dashboard=Dashboard(None,tmp_path)
    f=dict(protocol=3,read_status=0,age_ms=1,updates=10,driver_seq=17,power_seq=16,
           adc_status=0,power_requested=[1,1,1],power_register=[1,1,1],
           motors=[dict(id=i,requested_dir=1,fast_dir=1,dir_age_ms=1) for i in range(6)],
           channels=[dict(id=i,adc_i=100+i,adc_v=200+i) for i in range(8)])
    f['motors'][5].update(input_misses=2,live_changes=1,before_input=35,after_input=60)
    dashboard.sample(json.dumps(f))
    assert 'R3 2 筆' in dashboard.report('legs') and 'R3 35→60' in dashboard.report('legs')
    assert '207 / 107' in dashboard.report('power')
    assert dashboard.last['power_seq']==16 and dashboard.last['driver_seq']==17
    dashboard.sample(json.dumps(dict(f,adc_status=-1)))
    assert '過期' in dashboard.report('power')

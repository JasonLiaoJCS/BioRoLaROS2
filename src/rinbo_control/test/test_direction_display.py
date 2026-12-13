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

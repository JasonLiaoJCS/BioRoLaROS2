"""Exercise both tables without a ROS graph, a recorder or motor processes."""
import json
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rinbo_control import cycle_file as cf, experiment, panel_protocol
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_native import Native
from rinbo_control.panel_view import native_dashboard, cell_width
from rinbo_control.tripod_monitor import render
from test_task_panel import drive
from test_panel_api import request


@pytest.mark.parametrize("key,speed", [('1',.1),('2',.25),('3',1)])
@pytest.mark.parametrize("file_key,table", [('1','mixed606'),('2',cf.RSLIP)])
def test_pick_preview_and_speed(tmp_path, monkeypatch, capsys, key, speed, file_key, table):
    runtime = DemoPanelRuntime(tmp_path)
    action = Mock()
    monkeypatch.setattr(runtime, 'run_action', action)
    drive(runtime, tmp_path, monkeypatch, ['g','y',file_key,'v','up',file_key,key,'b'])
    action.assert_called_once_with('Tripod', data=dict(cycle=table,speed=speed), wait=False)
    text=capsys.readouterr().out
    assert cf.IMPORTED[table] in text and '473 筆' in text
    assert ('108.64°' if table==cf.RSLIP else '105.40°') in text
    assert cf.IMPORTED[table] in render(dict(selection=dict(cycle=table,speed=speed)))


def test_small_screens_and_recording_contract(tmp_path, monkeypatch):
    for page in ('trajectory','trajectory_ref','trajectory_mixed'):
        view=native_dashboard(None,{},'',page=page,width=37)
        assert max(map(cell_width,view.splitlines()))<=37
        assert all(k in view for k in ('[s]','[x]','[e]'))
    selection=dict(cycle=cf.RSLIP,speed=.25)
    q=request('Tripod',data=selection)
    with pytest.raises(ValueError,match='錄製'):
        panel_protocol.validate(q)
    q['record']=True
    panel_protocol.validate(q)
    assert experiment.motion_run_name(q)=='RSLIPref_x0p25-'+q['request_id']
    assert experiment.motion_run_name(request('Tripod')).startswith('Tripod-')
    for invalid in [dict(cycle='../other',speed=.1),dict(cycle=cf.RSLIP,speed=float('nan'))]:
        with pytest.raises(ValueError):
            panel_protocol.validate(dict(q,data=invalid))
    m=experiment.MotionRecorder(tmp_path, lambda *a:None)
    call=Mock(return_value=dict(status='already_recording',recording=True,run_dir='/old'))
    monkeypatch.setattr(experiment,'call',call)
    try:
        with pytest.raises(RuntimeError,match='已有錄製'):
            m.start(q)
        call.assert_called_once_with('start',name=experiment.motion_run_name(q),rid=q['request_id'])
        assert not m.owned and not list(tmp_path.glob('motion-record-*'))
    finally:
        m.pool.shutdown()
        m.downloads.shutdown()


def test_native_dispatch_uses_selected_plan_without_overwriting_mixed(tmp_path):
    site=dict(hash='offline-only',disabled_legs=[])
    old=cf.prepare(tmp_path,site,.1)
    saved=old.read_bytes()
    runtime=Mock(feedback=None)
    runtime.site.return_value=site
    fake=SimpleNamespace(root=tmp_path, runtime=runtime, bind=Mock(), target=None, cancel=Mock(),
                         motion_kind='Standing',motion_ready=True,stop_motion=Mock(),
                         check_cancel=Mock(),launch_lock=threading.Lock())
    Native.execute(fake, request('Tripod',data=dict(cycle=cf.RSLIP,speed=.25),record=True))
    package,exe,arg,path=runtime._start.call_args.args
    assert (package,exe,arg)==('rinbo_fsm','rinbo_tripod','--cycle-plan')
    assert Path(path)!=old and old.read_bytes()==saved
    plan=json.loads(Path(path).read_text())
    assert plan['reference']=='tripod-standing' and plan['speed']==.25
    assert plan['rows'][0][1:7]==[1.896145,-.423413,1.896145,-.423413,1.896145,-.423413]
    with pytest.raises(ValueError):
        cf.prepare(tmp_path,site,.1,table=cf.RSLIP,measured=True)

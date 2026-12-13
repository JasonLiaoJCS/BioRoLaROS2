from types import SimpleNamespace as NS
import pytest
from rinbo_control.feedback import command_lock, sensor_window
from rinbo_control.panel_view import native_dashboard
from rinbo_control.tripod_monitor import render
from rinbo_control.panel_native import Native, NativeFailure

@pytest.mark.parametrize('tag,text',[('wd3','100 ms'),('wd4','過期')])
def test_timeout_view(tag,text):
    m=NS(header=NS(frame_id=f'{tag}:7:555:0'))
    assert sensor_window(m) is None
    reason=command_lock(m)
    state=dict(command_lock=reason, motor_fresh=True,power_fresh=True,sensor_valid=False)
    for view in (render(state),native_dashboard(None,state,'',width=80)):
        assert text in view and '按 x' in view and '校正' in view
    assert not command_lock(NS(header=NS(frame_id='acq:7:555:500')))

@pytest.mark.parametrize('action',['WireTest','WireSense','Manual','Calibration','Standing','Tripod','RLStart','PowerOn'])
def test_lock_stops_action_before_launch(action):
    native=object.__new__(Native)
    native.runtime=NS(feedback=NS(command_lock='timeout locked'))
    native.bind=lambda req:None
    native.check_cancel=lambda:None
    with pytest.raises(NativeFailure,match='timeout locked'):
        native.execute({'action':action})

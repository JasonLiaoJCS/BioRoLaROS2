from types import SimpleNamespace as Obj
from rinbo_control.feedback import Feedback, sensor_window
from rinbo_control.plans import LEGS


def test_only_valid_windows_become_angles():
    probe = Feedback.__new__(Feedback)
    probe.spin = lambda _: None
    probe.writers = lambda: []
    probe.bridge_count = lambda: 1
    power = Obj(digital=True, signal=True, power=False, v_7=24.)
    motor = Obj(header=Obj(), **{name.lower(): Obj(position=111, hall_effect=True) for name in LEGS})
    probe.fresh = lambda topic: motor if topic == '/motor/state' else power
    for tag in ['acq:1:2:0', 'acq:1:2', '', 'acq:1:2:3', 'acq:1:2:2x', 'acq:18446744073709551616:2:2']:
        motor.header.frame_id = tag
        assert sensor_window(motor) is None
        state = probe.status()
        assert state['motor_fresh'] and not state['sensor_valid'] and not state['legs']
    motor.header.frame_id = 'acq:1:2:1'
    assert sensor_window(motor) == (1, 1)
    assert len(probe.status()['legs']) == 6
    power.signal = False
    assert not probe.status()['legs']

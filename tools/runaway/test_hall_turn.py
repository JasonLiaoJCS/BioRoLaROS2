"""Offline fixtures for the one-turn Hall measurement."""
import numpy as np
import pytest

from hall_turn import one_turn


def trace(sign=1, period=54985, offset=173):
    p = np.r_[np.arange(-500, offset), np.full(50, offset), np.arange(offset, period+250)]
    h = (p % period >= 1000).astype(int)
    z = np.zeros_like(h)
    i = 500+offset+20
    z[i] = 1
    # Simulate an arbitrary initial count, then a stationary FPGA reset.
    raw = np.where(np.arange(len(p)) < i+2, p+20000, p-offset)
    return sign*raw, h, z, sign


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("period,offset", [(54985, 173), (55296, 95), (55006, 24)])
def test_full_turn(sign, period, offset):
    result = one_turn(*trace(sign, period, offset))
    assert result["counts"] == period
    assert result["lower"] == period-1
    assert result["upper"] == period+1
    assert result["signed_reset_offset"] == 20000+offset


@pytest.mark.parametrize("fault", ["stuck", "reversed", "missing_reset", "moving_reset",
                                   "bounced", "extra_turn", "partial", "jump", "no_first_edge"])
def test_reject_bad_trace(fault):
    p, h, z, sign = trace()
    if fault == "stuck":
        p[:] = 0
    elif fault == "reversed":
        p *= -1
    elif fault == "missing_reset":
        z[:] = 0
    elif fault == "moving_reset":
        z[:] = np.roll(z, -30)
    elif fault == "bounced":
        h[520] = 1
    elif fault == "extra_turn":
        h[20000:20500] = 0
    elif fault == "partial":
        h[-600:] = 1
    elif fault == "jump":
        p[10000:] += 100
    elif fault == "no_first_edge":
        h[:500] = 0
    with pytest.raises(ValueError):
        one_turn(p, h, z, sign)


def test_shutdown_is_not_a_hall_entry():
    from hall_turn import sensor_window
    p, h, z, sign = trace()
    power = np.ones_like(h)
    power[-600:] = 0
    h[-600:] = 0
    for digital, signal in ((power, np.ones_like(h)), (np.ones_like(h), power)):
        window = sensor_window(digital, signal)
        with pytest.raises(ValueError, match="缺少"):
            one_turn(p[window], h[window], z[window], sign)
    power[-50:] = 1
    with pytest.raises(ValueError, match="不連續"):
        sensor_window(power, power)


def test_no_intermediate_reset_and_final_zero_feedback():
    raw, hall, reset, sign = trace()
    i = np.flatnonzero(reset)[0]
    raw[i+2:] += 20173
    reset[:] = 0
    reset[-100] = 1
    raw[-100:] = 0
    result = one_turn(raw, hall, reset, sign)
    assert result["counts"] == 54985
    assert result["signed_reset_offset"] == 0

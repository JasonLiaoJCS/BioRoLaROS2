from contextlib import nullcontext

import pytest

from rinbo_control.encoder_calibration import FIELDS
from rinbo_control.wiring import changes, observation, operate, parse_measurement, validate_trial


class Bench:
    def __init__(self, field):
        self.requests = []
        self.samples = 0
        self.field = field

    def site(self):
        return dict(hash='fixture', disabled_legs=[])

    def encoder_sample(self):
        self.samples += 1
        raw = dict.fromkeys(FIELDS, 2000)
        raw[self.field] += -1536 if self.samples > 1 else 0
        return dict(raw=raw, source_ns=self.samples, sequence=self.samples, source_gid='bridge', source_frame='f')

    def wiring_action(self, action, data=None):
        self.requests.append((action, data))
        return dict(measurement=dict(start=10, target=100, actual=99))


def apply(bench, text, directions, results, answer=''):
    report, pending = operate(text, bench, lambda *args: '', lambda *args: None, nullcontext(), directions, results)
    if answer:
        report += observation('看到 '+answer, pending, bench.site()['hash'], results)
    return report


def test_outside_clockwise_then_command_at_current_position():
    bench, directions, results = Bench('l3'), {}, {}
    with pytest.raises(ValueError, match='先輸入'):
        apply(bench, '試 L3 cw 90', directions, results)
    assert not bench.requests
    assert '記下' in apply(bench, '方向 L3', directions, results)
    result = apply(bench, '試 L3 順轉 90', directions, results, 'R1')
    assert bench.requests[-1] == ('WireTest', dict(kind='main', leg='L3', value=90, site_hash='fixture'))
    assert '目視不符' in result and '99°' in result
    assert '目視不符（r1）' in apply(bench, '接線結果', directions, results)


def test_wrong_encoder_and_duplicate_samples_never_teach_direction():
    bench, directions = Bench('r3'), {}
    assert 'R3' in apply(bench, '方向 L2', directions, {})
    assert not directions
    sample = bench.encoder_sample()
    with pytest.raises(ValueError):
        changes(sample, sample)
    with pytest.raises(ValueError):
        changes(sample, dict(sample, source_gid='new'))


@pytest.mark.parametrize('kind,value', [('main', 0), ('main', 91), ('main', True), ('delta', -201),
                                        ('target', -1), ('target', 65536), ('delta', 1.5)])
def test_rejects_invalid_targets(kind, value):
    with pytest.raises(ValueError):
        validate_trial(dict(leg='L1', kind=kind, value=value, site_hash='fixture'))


def test_abad_is_counts_and_only_the_named_servo_is_selected():
    bench = Bench('sl2')
    apply(bench, 'abad L2 到 2050', {}, {})
    assert bench.requests == [('WireTest', dict(leg='L2', kind='target', value=2050, site_hash='fixture'))]
    bench.site = lambda: dict(hash='fixture', disabled_legs=['R3'])
    with pytest.raises(ValueError, match='共用'):
        apply(bench, 'abad L2 +20', {}, {})
    assert len(bench.requests) == 1


def test_receipt_needs_unique_native_measurement():
    assert parse_measurement('trace\nWIRE_RESULT 145 235 234.5')['actual'] == 234.5
    for text in ('', 'WIRE_RESULT 1 2 nan', 'WIRE_RESULT 1 2 3\nWIRE_RESULT 4 5 6'):
        with pytest.raises(RuntimeError):
            parse_measurement(text)


def test_english_wiring_commands_match_chinese_ones():
    bench, directions, results = Bench('l3'), {}, {}
    assert '記下' in apply(bench, 'dir L3', directions, results)
    report, pending = operate('jog L3 cw 90', bench, lambda *args: '', lambda *args: None,
                              nullcontext(), directions, results)
    assert bench.requests[-1] == ('WireTest', dict(kind='main', leg='L3', value=90, site_hash='fixture'))
    assert '目視不符（r1）' in observation('saw R1', pending, 'fixture', results)
    assert '目視不符（異常）' in observation('bad', pending, 'fixture', results)
    assert '目視不符（r1）' not in apply(bench, 'wire-status', directions, results)
    bench = Bench('sl2')
    apply(bench, 'abad L2 to 2050', {}, {})
    assert bench.requests == [('WireTest', dict(leg='L2', kind='target', value=2050, site_hash='fixture'))]


def test_unsettled_abad_baseline_is_explained_in_chinese():
    from rinbo_control.plans import friendly_error
    one = friendly_error('MANUAL SAFETY STOP: ABAD encoder readings did not settle before wiring trial: SR3=991')
    assert 'SR3' in one and '991' in one and '馬達沒有動' in one
    dead = friendly_error('ABAD encoder readings did not settle before wiring trial: SL1=0 (all ABAD channels read 0)')
    assert '全為 0' in dead and '馬達沒有動' in dead

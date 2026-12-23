from types import SimpleNamespace
import pytest
import r3_trial as r
from rinbo_control.panel_protocol import validate


def test_narrow_protocol():
    req = dict(protocol=1, request_id='c'*32, action='WireTest', sbrio_ip='192.168.30.4',
               orin_ip='192.168.30.8', ros_domain_id=99, dual=True, record=True,
               data=dict(r.TRIAL, site_hash='v1'))
    assert validate(req)
    for update in [dict(value=-89),dict(leg='R1'),dict(value=-90.0),dict(value=90)]:
        with pytest.raises(ValueError):
            validate(dict(req,data=dict(req['data'],**update)))
    del req['dual']
    with pytest.raises(ValueError):
        validate(req)


class Fake:
    request_target = dict(sbrio_ip='192.168.30.4', orin_ip='192.168.30.8',ros_domain_id=99)
    panel_capabilities = {'DiagnosticStatus','WireTest'}
    last_response = {'exit_code':0}
    last_operation = None

    def __init__(self, fault):
        self.fault = fault
        self.ops = []

    def panel_status(self):
        s = dict(controller_epoch='e',stop_blocked=False,emergency_latched=False,
                 reason='communications_not_established',active_operation=self.fault=='busy')
        if self.ops:
            s.update(controller_target=list(r.target(self.request_target)),readiness='ready',
                     motor_fresh=True,power_fresh=True,bridge_count=1,writers=[],sensors_on=False,
                     relay_on=self.fault=='power')
        return s

    def site(self):
        return dict(hash='v1')

    def query(self,*args):
        assert '--execute' not in args
        return SimpleNamespace(returncode=0,stdout='WIRE CHECK ONLY')

    def cancel(self):
        return False

    def run_action(self, action, data=None, **kwargs):
        self.ops.append(action)
        if action=='WireTest':
            assert self.choose_recording(action)=='dual' and data==dict(r.TRIAL,site_hash='v1')
            if self.fault=='motion':
                raise RuntimeError('motion')
        self.last_operation=dict(action=action,data=dict(recovery_verified=True,relay_off=True,
            verified_off=self.fault!='shutdown',native_owned_services_cleanup='completed'))
        return self.last_operation


@pytest.mark.parametrize('fault',['busy','power','motion','shutdown','none'])
def test_one_shot(monkeypatch, fault):
    fake=Fake(fault)
    monkeypatch.setattr(r.experiment,'call',lambda *_:dict(recording=False))
    monkeypatch.setattr(r.driver_recording,'catalog',lambda *_:[])
    if fault=='none':
        r.run(fake)
    else:
        with pytest.raises(RuntimeError):
            r.run(fake)
    assert fake.ops == ([] if fault=='busy' else ['Communications','Stop'] if fault=='power'
                        else ['Communications','WireTest','Stop'])

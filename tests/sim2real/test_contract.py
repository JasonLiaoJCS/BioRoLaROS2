import itertools
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from tools.sim2real.core import *
from training.encoder_only.runtime import NativeTarget,decode
from training.encoder_only.assets import load_assets

ROOT=Path(__file__).resolve().parents[2]


def calibration():
    return dict(revision=1,evidence='synthetic_test_only',velocity_filter_s=.005,max_sample_gap_s=.25,max_source_age_s=.1,
        channels=[dict(field=f,zero_counts=0.,rad_per_count=.001,sign=1,counter_period_counts=65536.,max_abs_velocity_rad_s=100.) for f in FIELDS])


def test_mapping_wrap_reset_duplicate_and_stale():
    p=EncoderPipeline(calibration())
    assert not p.accept([65535]*12,2**32-1,1.,1.,1.,'epoch1')
    assert p.accept([1]*12,0,1.01,1.01,1.01,'epoch1')
    assert p.q[0]==pytest.approx(.001)
    assert p.velocity[0]==pytest.approx(.2*.01/.015)
    assert not p.accept([2]*12,0,1.02,1.02,1.02,'epoch1')
    with pytest.raises(ValueError):p.frame(1.02)
    assert p.accept([3]*12,1,1.02,1.02,1.02,'epoch1')
    with pytest.raises(ValueError):p.frame(1.4)
    assert not p.accept([0]*12,2,1.03,1.03,1.03,'new_calibration')
    assert p.q[0]==0
    with pytest.raises(ValueError):p.accept([0]*12,3,1.04,2.,2.,'new_calibration')


@pytest.mark.parametrize('bad',[[0]*11,[float('nan')]*12,[float('inf')]*12])
def test_invalid_encoder(bad):
    with pytest.raises(ValueError):EncoderPipeline(calibration()).accept(bad,1,1.,1.,1.,'e')


def test_all_12_sign_zero_scale_and_measured_abad():
    c=calibration()
    for i,row in enumerate(c['channels']):row.update(zero_counts=i,sign=(-1)**i)
    p=EncoderPipeline(c);raw=np.arange(12)+10
    p.accept(raw,1,1.,1.,1.,'e');p.accept(raw+1,2,1.01,1.01,1.01,'e')
    np.testing.assert_allclose(p.q,11*.001*np.array([(-1)**i for i in range(12)]))
    np.testing.assert_allclose(p.frame(1.01)[18:24],p.q[6:]/.61096)


def test_no_unverified_mapping_or_ambiguous_jump():
    c=calibration();c['channels'][6]['rad_per_count']=None
    with pytest.raises(ValueError,match='unverified'):EncoderPipeline(c)
    p=EncoderPipeline(calibration());p.accept([0]*12,1,1.,1.,1.,'e')
    with pytest.raises(ValueError,match='jump'):p.accept([5000]*12,2,1.01,1.01,1.01,'e')


def test_history_causal_real_samples_reset_gap():
    h=History(3,125)
    assert h.push(np.zeros(30),1.) is None
    assert h.push(np.ones(30),1.008) is None
    np.testing.assert_array_equal(h.push(np.ones(30)*2,1.016)[0,:,0],[0,1,2])
    assert h.push(np.ones(30)*3,1.1) is None
    with pytest.raises(ValueError):h.push(np.zeros(30),1.1)


def test_command_snapshot_legacy_slice_and_expiry():
    d=Deadman();assert not d.snapshot(1.).valid
    for vx in (0,.05,.1,.100001,.2):
        d.update([vx,0,0],1.);c=d.snapshot(1.1)
        obs=legacy56(np.zeros(12),np.zeros(12),c,0,np.zeros(12),'upright_negative_y')
        assert obs[0,39]==pytest.approx(vx)
    c=d.snapshot(1.25);assert not c.valid and c.values==(0,0,0)
    with pytest.raises(ValueError):d.update([np.nan,0,0],2.)
    assert not d.snapshot(2.).valid
    with pytest.raises(ValueError):legacy56(np.zeros(12),np.zeros(12),c,0,np.zeros(12),'real_imu')


def test_every_mask_combination_survives_max_action_stop_and_native_boundary(tmp_path):
    contract=dict(main_velocity_scale_rad_s=[2.]*6,abad_center_rad=[.1]*6,abad_scale_rad=[.2]*6)
    params=dict(kp=.38,kd=.003,k_ff=.005,friction_pwm=0,friction_velocity_counts_s=153.6,max_pwm=3300,velocity_filter_time_constant_s=.005)
    target=NativeTarget(ROOT/'training/encoder_only/libnative_target.so',params,[.001]*6)
    try:
        for bits in itertools.product([False,True],repeat=6):
            mask=MaskSnapshot('test',1,'test',tuple(n for n,b in zip(LEG_ORDER,bits) if b))
            cmd=Command((.22,0,0),0,True,'')
            result=decode(np.ones(12)*100,contract,mask,cmd)
            target.reset(np.zeros(6))
            pd=target.step(np.zeros(6),result['main_velocity'],.008,result['main_enable'],True,True)
            assert np.all(pd['pwm'][list(bits)]==0)
            assert np.array_equal(result['abad_enable'],np.logical_not(bits))
            assert np.all(result['abad_position']==pytest.approx(.3)) # target alone is NOT disable
            stopped=decode(np.ones(12),contract,mask,Command((0,0,0),.3,False,'expired'))
            assert not stopped['main_enable'].any() and not stopped['abad_enable'].any()
            pd=target.step(np.zeros(6),np.ones(6),.008,[1]*6,False,True)
            assert not pd['enabled'] and not pd['pwm'].any()
            assert not target.step(np.zeros(6),np.ones(6),.008,[1]*6,True,True)['enabled'] # explicit rearm required
    finally:target.close()


def test_native_effort_uses_integrated_position_and_exact_baseline():
    p=dict(kp=.38,kd=.003,k_ff=.005,friction_pwm=0,friction_velocity_counts_s=153.6,max_pwm=3300,velocity_filter_time_constant_s=.005)
    t=NativeTarget(ROOT/'training/encoder_only/libnative_target.so',p,[.001]*6)
    t.reset(np.ones(6)*1000)
    a=t.step(np.ones(6)*1000,np.ones(6),.008,[1]*6,True,True)
    np.testing.assert_allclose(a['pwm'],.38*8+.003*1000+.005*1000)
    b=t.step(np.ones(6)*1000,np.ones(6),.008,[1]*6,True,True)
    assert (b['pwm']>a['pwm']).all()
    t.close()


def test_mask_invalid_no_enable_all_and_change_invalidates(tmp_path):
    p=tmp_path/'site.yaml';p.write_text('revision: 15\ndisabled_legs: [L3]\n')
    m=MaskSnapshot.read(p);p.write_text('revision: 16\ndisabled_legs: [L2, L3]\n')
    with pytest.raises(ValueError,match='changed'):m.assert_current()
    p.write_text('revision: 17\ndisabled_legs: [nonsense]\n')
    with pytest.raises(ValueError):MaskSnapshot.read(p)


def test_missing_training_assets_rejected():
    with pytest.raises(ValueError,match='required measured asset'):load_assets(ROOT/'training/encoder_only/assets.template.json')


def test_legacy_pinned_model_io_and_saturation():
    from tools.sim2real.model import session,run
    s=session();obs=legacy56(np.array([np.pi/4]*3+[-np.pi/4]*3+[0.]*6),np.zeros(12),Command((0,0,0),0,True,''),0,np.zeros(12),'upright_negative_z')
    raw=run(s,obs);assert abs(raw).max()==pytest.approx(1425.36,abs=.1)
    assert (abs(raw)>1).all()
    with pytest.raises(ValueError):run(s,obs.flatten())
    with pytest.raises(ValueError):run(s,obs.astype(np.float64))


def test_native_derived_overflow_cannot_emit_nan_or_keep_authority():
    p=dict(kp=.38,kd=.003,k_ff=.005,friction_pwm=0,friction_velocity_counts_s=153.6,max_pwm=3300,velocity_filter_time_constant_s=.005)
    target=NativeTarget(ROOT/'training/encoder_only/libnative_target.so',p,[1e-300]*6)
    try:
        target.reset(np.zeros(6))
        with pytest.raises(ValueError):target.step(np.zeros(6),np.ones(6)*1e100,.008,[1]*6,True,True)
        assert not target.step(np.zeros(6),np.zeros(6),.008,[1]*6,True,True)['enabled']
    finally:target.close()

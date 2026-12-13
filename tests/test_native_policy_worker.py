"""Actual pinned ONNX and named rig observations; no ROS node/hardware."""
import importlib.util
import json
from pathlib import Path
import time
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('native_worker',Path(__file__).parents[1]/'tools/sim2real/native_worker.py')
w=importlib.util.module_from_spec(spec);spec.loader.exec_module(w)


def test_actual_onnx_zero_command_has_no_drive_even_with_saturated_actions():
    runner=w.RigPolicy(w.load_model(w.PolicyLibrary().builtin()))
    target=runner.infer((1,time.monotonic(),*([0.]*12)),0,0)
    assert all(x==0 for x in target[4:10])
    assert target[-1]==1 # disclose known saturation; not model qualification


def test_actual_forward_targets_are_finite_and_in_policy_order():
    runner=w.RigPolicy(w.load_model(w.PolicyLibrary().builtin()))
    for seq in range(1,140):
        result=runner.infer((seq,time.monotonic(),*([0.]*12)),time.monotonic(),.2)
        assert np.isfinite(result).all()
        assert np.max(np.abs(result[4:10]))<=30*w.COUNTS_PER_RAD
    assert np.max(np.abs(result[4:10]))>0
    with pytest.raises(ValueError,match='duplicate'):
        runner.infer((139,time.monotonic(),*([0.]*12)),0,0)


def test_command_file_expiry_replay_and_missing_after_first_lease(tmp_path):
    p=tmp_path/'cmd.json';session='a'*32
    assert w.command(p,session,0,10)==(0,0)
    p.write_text(json.dumps(dict(session=session,sent_s=10,vx=.2)))
    assert w.command(p,session,10,10.1)==(10,.2)
    with pytest.raises(ValueError):w.command(p,session,10,10.25)
    with pytest.raises(ValueError):w.command(p,'b'*32,0,10.1)
    with pytest.raises(ValueError):w.command(p,session,10.01,10.1)
    p.unlink()
    with pytest.raises(ValueError):w.command(p,session,10,10.1)


def test_real_worker_private_channel_and_parent_disconnect(tmp_path):
    import socket,subprocess,sys,uuid
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    process=subprocess.Popen([sys.executable,w.__file__,'--fd',str(child.fileno()),'--session',uuid.uuid4().hex,'--state-dir',str(tmp_path)],
        pass_fds=(child.fileno(),),stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    child.close();parent.settimeout(10)
    try:
        assert parent.recv(32)==b'RLPREADY'
        obs=(1,time.monotonic(),*([0.]*12))
        parent.sendall(w.OBS.pack(*obs))
        target=w.TARGET.unpack(parent.recv(w.TARGET.size+1))
        assert target[:2]==obs[:2] and target[2]==target[3]==0
        assert not any(target[4:10])
        parent.close()
        assert process.wait(timeout=3)==0
    finally:
        parent.close()
        if process.poll() is None:process.kill()
        process.communicate(timeout=3)


@pytest.fixture(scope='module')
def native_tripod_forward(tmp_path_factory):
    """Independent oracle: compile the unchanged production Tripod mapping."""
    import subprocess
    root=Path(__file__).parents[1]
    folder=tmp_path_factory.mktemp('tripod-direction')
    source=folder/'oracle.cpp';binary=folder/'oracle'
    source.write_text('''#include "tripod_reference.hpp"
#include <iostream>
int main() {
    auto ref=rinbo_fsm::tripod::startup(4,8,0,rinbo_fsm::kMainCountsPerTurn);
    for(unsigned i=0;i<6;++i)
        std::cout << rinbo_fsm::tripod::position(i,ref.velocity) << " "
                  << rinbo_fsm::tripod::direction(i,1) << "\\n";
}
''')
    subprocess.run(['c++','-std=c++17','-I',str(root/'src/rinbo_fsm/src'),str(source),'-o',str(binary)],check=True,capture_output=True)
    return np.array([list(map(float,line.split())) for line in subprocess.check_output([str(binary)],text=True).splitlines()])


def test_pinned_onnx_forward_matches_production_tripod_direction(native_tripod_forward):
    runner=w.RigPolicy(w.load_model(w.PolicyLibrary().builtin()))
    for seq in range(1,140):
        target=runner.infer((seq,time.monotonic(),*([0.]*12)),time.monotonic(),.2)
    raw=np.array(target[4:10])
    assert np.array_equal(np.sign(raw),np.sign(native_tripod_forward[:,0]))
    # C++ Policy uses raw PWM>=0 for direction. Same forward direction as Tripod.
    assert np.array_equal(raw>=0,native_tripod_forward[:,1].astype(bool))


def test_forward_encoder_feedback_matches_training_joint_direction(native_tripod_forward):
    from types import SimpleNamespace
    class CaptureSession:
        def get_inputs(self):return [SimpleNamespace(name='obs')]
        def run(self,_,inputs):
            self.observation=inputs['obs'].copy()
            return [np.zeros((1,12),dtype=np.float32)]
    session=CaptureSession();runner=w.RigPolicy(session)
    origin=np.array([-27648,-27640,1,27648,27630,27620.])
    runner.infer((1,time.monotonic(),*origin,*np.zeros(6)),0,0)
    raw_delta=np.sign(native_tripod_forward[:,0])*.1*w.COUNTS_PER_RAD
    raw_velocity=raw_delta*2
    runner.infer((2,time.monotonic(),*(origin+raw_delta),*raw_velocity),0,0)
    # Policy ordering is R1 R2 R3 L1 L2 L3; forward is R negative/L positive.
    joint_sign=np.array([-1,-1,-1,1,1,1])
    q=np.array(w.C.INIT_MAIN_DRIVE_POS)+joint_sign*.1
    np.testing.assert_allclose(session.observation[0,9:15],np.sin(q),atol=1e-7)
    np.testing.assert_allclose(session.observation[0,15:21],np.cos(q),atol=1e-7)
    np.testing.assert_allclose(session.observation[0,21:27],joint_sign*.2/(2*np.pi),atol=1e-7)

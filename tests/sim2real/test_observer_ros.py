"""Humble callback/transport integration on an isolated localhost ROS domain."""
import json
import os
from pathlib import Path
import subprocess
import sys
import pytest

ROOT=Path(__file__).resolve().parents[2]


def test_observer_accepts_twelve_synthetic_channels_without_writer(tmp_path):
    pytest.importorskip('rclpy');pytest.importorskip('rinbo_msgs.msg')
    env=dict(os.environ,ROS_DOMAIN_ID='224',ROS_LOCALHOST_ONLY='1')
    code='''
import time
import rclpy
from rinbo_msgs.msg import MotorStateStamped
rclpy.init();n=rclpy.create_node('rinbo_ros2_bridge');p=n.create_publisher(MotorStateStamped,'/motor/state',10)
end=time.monotonic()+8;seq=0
while time.monotonic()<end:
 m=MotorStateStamped();m.header.stamp=n.get_clock().now().to_msg();m.header.seq=seq;m.header.frame_id='synthetic_fixture_only'
 for i,f in enumerate(('r1','r2','r3','l1','l2','l3')):getattr(m,f).position=float(seq+i)
 for i,f in enumerate(('sr1','sr2','sr3','sl1','sl2','sl3')):getattr(m,f).position_encoder=1000+seq+i
 p.publish(m);seq+=1;rclpy.spin_once(n,timeout_sec=.01)
n.destroy_node();rclpy.shutdown()
'''
    pub=subprocess.Popen([sys.executable,'-c',code],env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    path=tmp_path/'synthetic-only.jsonl'
    try:
        result=subprocess.run([sys.executable,str(ROOT/'tools/sim2real_cli.py'),'shadow','--duration','4','--output',str(path)],env=env,cwd=ROOT,capture_output=True,text=True,timeout=15)
        assert result.returncode==0,result.stdout+result.stderr
        rows=[json.loads(line) for line in path.read_text().splitlines()]
        assert rows[-1]['transport_valid_samples']>0,rows[-1]
        samples=[r for r in rows if r.get('transport_sample_valid')]
        assert all(len(r['raw'])==12 and not r['motor_authority'] for r in samples)
        assert all(r['epoch']=='synthetic_fixture_only' for r in samples)
        assert not rows[-1]['twelve_individually_verified']
    finally:
        pub.terminate();pub.communicate(timeout=5)

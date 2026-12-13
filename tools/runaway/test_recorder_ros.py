"""Standalone isolated-domain integration. Only publishes synthetic state, never commands."""
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rinbo_msgs.msg import MotorStateStamped
from recover_orin import state

if __name__=='__main__':
    if os.environ.get('ROS_DOMAIN_ID')!='231' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('Requires ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1')
    root=pathlib.Path(tempfile.mkdtemp())
    (root/'past').mkdir()
    (root/'past'/'checkpoint').write_text('open\n')
    d=root/'current'
    proc=subprocess.Popen([sys.argv[1],'--ros-args','-p','output_root:='+str(root),
                           '-p','output_dir:='+str(d),'-p','lock_file:='+str(root/'test.lock')])
    try:
        rclpy.init()
        node=rclpy.create_node('offline_trace_fixture')
        pub=node.create_publisher(MotorStateStamped,'/motor/state',50)
        trace=node.create_publisher(String,'/rinbo/monitor/motor_sent',
            QoSProfile(depth=32,reliability=ReliabilityPolicy.BEST_EFFORT))
        for _ in range(100):
            if pub.get_subscription_count()==trace.get_subscription_count()==1:
                break
            time.sleep(.05)
        assert pub.get_subscription_count()==1
        time.sleep(.25)
        stamp=time.monotonic_ns()
        batch=f'1,2,3,4,{stamp},0,0,0,63,7,0,0\n1,2,3,4,{stamp},{stamp+1},{stamp+2},1,63,7,0,1\n'
        trace.publish(String(data='1,2,3,4,1,1,1,1,1,1,0,1\n1,2,3,4,,,,,,,,1\n'+batch))
        m=MotorStateStamped()
        t=time.monotonic()
        for i in range(2000):
            m.header.seq=i+1
            m.header.stamp=node.get_clock().now().to_msg()
            m.header.frame_id='acq:73:'+str(time.monotonic_ns())
            m.r3.position=float(-i)
            pub.publish(m)
            time.sleep(max(0,t+.001*(i+1)-time.monotonic()))
        time.sleep(.5)
        node.destroy_node()
        rclpy.shutdown()
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
    lines=(d/'motor_samples.csv').read_text().splitlines()
    assert [int(z.split(',')[2]) for z in lines[1:]]==list(range(1,2001))
    assert (d/'transport.csv').read_text().splitlines()[1:]==batch.splitlines()
    assert state(d)=='closed'
    print('2000/2000, closed',d)

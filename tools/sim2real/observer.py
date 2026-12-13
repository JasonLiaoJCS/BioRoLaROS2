"""Read-only ROS observer: never creates a motor/arbiter/estop publisher."""
import json
import time
from dataclasses import asdict
from pathlib import Path
import numpy as np
from .core import FIELDS, MaskSnapshot, Deadman, EncoderPipeline, legacy56
from .model import session, run


def observe(output, duration, calibration=None, assumption=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rinbo_msgs.msg import MotorStateStamped
    from geometry_msgs.msg import Twist
    if duration <= 0 or duration > 3600:
        raise ValueError('duration must be 0..3600 seconds')
    mask = MaskSnapshot.read()
    pipeline = EncoderPipeline(json.loads(Path(calibration).read_text())) if calibration else None
    policy = session() if assumption and pipeline else None
    deadman = Deadman()
    previous = np.zeros(12,dtype=np.float32); pending=previous.copy()
    start=time.monotonic(); rows=0; good=0; faults=[]; last_transport=None
    rclpy.init()
    node=Node('rinbo_encoder_shadow',enable_rosout=False,start_parameter_services=False)
    output=Path(output); output.parent.mkdir(parents=True,exist_ok=True)
    # Exclusive create: recordings are evidence, never overwrite them implicitly.
    stream=output.open('x')
    def write(row):
        stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush()
    def command(msg):
        try: deadman.update([msg.linear.x,msg.linear.y,msg.angular.z],time.monotonic())
        except ValueError as e: faults.append(str(e))
    def sample(msg):
        nonlocal rows,good,previous,pending,last_transport
        rows+=1; now=time.monotonic()
        row=dict(kind='sample',receipt_monotonic_s=now,wall_s=time.time(),seq=int(msg.header.seq),source_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,epoch=msg.header.frame_id,
            raw=[float(getattr(msg,n).position if i<6 else getattr(msg,n).position_encoder) for i,n in enumerate(FIELDS)],fields=FIELDS,motor_authority=False,policy_computing=False,attitude_protection='unavailable',mask=asdict(mask))
        try:
            mask.assert_current()
            publishers=node.get_publishers_info_by_topic('/motor/state')
            if len(publishers)!=1 or publishers[0].node_name!='rinbo_ros2_bridge' or publishers[0].node_namespace!='/':
                raise ValueError('untrusted/ambiguous motor telemetry publisher')
            row['source_identity']='sole bridge graph endpoint; Humble Python callback GID unavailable'
            if not np.isfinite(row['raw']).all():
                raise ValueError('nonfinite telemetry')
            if not 0 <= row['wall_s']-row['source_s'] <= .10:
                raise ValueError('source stamp stale/future/unknown')
            if last_transport and last_transport[0]==row['epoch']:
                delta=(row['seq']-last_transport[1])%2**32
                if not 0<delta<2**31 or row['source_s']<=last_transport[2]:
                    raise ValueError('duplicate/reordered telemetry; freshness not renewed')
            last_transport=(row['epoch'],row['seq'],row['source_s'])
            good+=1
            row['transport_sample_valid']=True
            row['individual_sensor_health']='unknown: aggregate message has no per-channel freshness/validity flags'
            if pipeline:
                pipeline.accept(row['raw'],row['seq'],row['source_s'],now,row['wall_s'],row['epoch'])
                pipeline.frame(now)
                row.update(position_rad=pipeline.q.tolist(),velocity_rad_s=pipeline.velocity.tolist())
                cmd=deadman.snapshot(now); row['command']=asdict(cmd)
                if policy:
                    obs=legacy56(pipeline.q,pipeline.velocity,cmd,(now-start)*2*np.pi,previous,assumption)
                    raw=run(policy,obs)
                    row.update(policy_computing=True,assumption=assumption,raw_action=raw.tolist(),clip_fraction=float((abs(raw)>1).mean()),observation=obs.tolist(),hypothetical_only=True)
                    previous=pending.copy(); pending=np.clip(raw[0],-1,1)
            else:
                row['conversion']='unavailable: provide measured calibration; raw counts retained'
        except (ValueError,RuntimeError) as e:
            row['reason']=str(e); faults.append(str(e))
            previous[:]=0;pending[:]=0
        # JSON must remain parseable even for corrupt sensor data.
        row['raw']=[x if np.isfinite(x) else None for x in row['raw']]
        write(row)
    node.create_subscription(MotorStateStamped,'/motor/state',sample,qos_profile_sensor_data)
    node.create_subscription(Twist,'/redrhex/shadow/cmd_vel',command,10)
    try:
        while rclpy.ok() and time.monotonic()-start<duration:
            rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        faults.append('observer_failure: '+str(exc))
        raise
    finally:
        summary=dict(kind='summary',samples=rows,transport_valid_samples=good,twelve_individually_verified=False,
            motor_authority=False,first_fault=faults[0] if faults else None,calibration_available=pipeline is not None,
            result='no_live_feedback' if not rows else 'raw_recording_only' if not pipeline else 'shadow_not_hardware_qualification')
        write(summary);stream.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return summary

"""Robot ROS processes must not use Fast DDS shared memory (333 ms Bridge stalls)."""
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[3]
PROFILE = ROOT/'config/dds/udp_only.xml'
VAR = 'FASTRTPS_DEFAULT_PROFILES_FILE'


def test_profile_is_default_and_udp_only():
    ns = {'d': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
    root = ET.parse(PROFILE).getroot()
    assert [e.text for e in root.findall('.//d:transport_descriptor/d:type', ns)] == ['UDPv4']
    participant = root.find('d:participant', ns)
    assert participant.get('is_default_profile') == 'true'
    assert participant.find('.//d:useBuiltinTransports', ns).text == 'false'


def launch_env(tmp_path, script, args=(), profile=True, **extra):
    """Run a launch script with stub ROS setup files and report the variable it exports."""
    tree = tmp_path/'ws'
    (tree/'install').mkdir(parents=True)
    for name in ('setup.bash', 'local_setup.bash'):
        (tree/'install'/name).write_text('COLCON_CURRENT_PREFIX="/opt/ros/humble"\n')
    if profile:
        (tree/'config/dds').mkdir(parents=True)
        (tree/'config/dds/udp_only.xml').write_text(PROFILE.read_text())
    env = {k: v for k, v in os.environ.items() if k != VAR}
    text = (ROOT/script).read_text().replace(str(Path('/home/jetson/rinbo_ros_ws')), str(tree))
    # Stop before the long-lived process starts.
    text = '\n'.join(line for line in text.splitlines() if not line.startswith('exec '))
    run = subprocess.run(['bash', '-c', text+f'\necho "VALUE=${{{VAR}-unset}}"', 'x', str(tree)],
                         env=dict(env, **extra), capture_output=True, text=True, timeout=20)
    assert run.returncode == 0, run.stderr
    return tree, run.stdout.split('VALUE=')[1].strip(), run.stderr


SCRIPTS = ['tools/robot_ros_env.bash', 'tools/rslip_panel_server.sh']


@pytest.mark.skipif(not Path('/opt/ros/humble/local_setup.bash').exists(), reason='needs ROS 2 Humble')
@pytest.mark.parametrize('script', SCRIPTS)
def test_launchers_select_profile(tmp_path, script):
    tree, value, _ = launch_env(tmp_path, script)
    assert value == str(tree/'config/dds/udp_only.xml')


@pytest.mark.skipif(not Path('/opt/ros/humble/local_setup.bash').exists(), reason='needs ROS 2 Humble')
@pytest.mark.parametrize('script', SCRIPTS)
def test_launchers_keep_operator_override(tmp_path, script):
    assert launch_env(tmp_path, script, **{VAR: '/tmp/other.xml'})[1] == '/tmp/other.xml'


@pytest.mark.skipif(not Path('/opt/ros/humble/local_setup.bash').exists(), reason='needs ROS 2 Humble')
@pytest.mark.parametrize('script', SCRIPTS)
def test_missing_profile_is_reported(tmp_path, script):
    _, value, stderr = launch_env(tmp_path, script, profile=False)
    assert value == 'unset' and 'udp_only.xml' in stderr


def uses_shared_memory(**extra):
    code = ("import rclpy,sys; rclpy.init(); n=rclpy.create_node('dds_transport_check'); "
            "print('/dev/shm/fastrtps_' in open('/proc/self/maps').read()); rclpy.shutdown()")
    env = {k: v for k, v in os.environ.items() if k != VAR}
    env.update(ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_fastrtps_cpp', **extra)
    run = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    return run.stdout.strip() == 'True'


def test_fast_dds_honours_profile():
    pytest.importorskip('rclpy')
    assert uses_shared_memory()  # the default this profile exists to replace
    assert not uses_shared_memory(**{VAR: str(PROFILE)})

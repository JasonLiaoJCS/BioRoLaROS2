"""Tool routing and background jobs using only local fixture processes."""
import builtins
import json
import shutil
import subprocess
import sys

import pytest

from rinbo_control import operator_tools as kit
from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime


def test_recorder_uses_selected_domain_and_literal_name(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '232')
    name = '第一輪 ; $(echo example)'
    argv = kit.command(kit.BY_KEY['rec-start'], [name])
    assert argv[-4:] == ['--domain', '232', '--name', name]
    for key in ('rec-status', 'rec-stop', 'rec-export'):
        assert '--no-start' in kit.command(kit.BY_KEY[key], [])
    with pytest.raises(ValueError):
        kit.command(kit.BY_KEY['restore-preview'], ['--apply'])


def test_previews_cannot_apply_and_required_values_are_enforced():
    assert kit.command(kit.BY_KEY['heartbeat-preview'], ['1'])[-3:] == ['heartbeat-timeout', '1', '--dry-run']
    assert kit.command(kit.BY_KEY['tripod-preview'], ['kp=0.38'])[-3:] == ['tune-tripod', '--dry-run', 'kp=0.38']
    for tool in kit.TOOLS:
        assert tool.key in kit.catalog(tool.title)
        if tool.fields:
            with pytest.raises(ValueError):
                kit.command(tool, [])
            with pytest.raises(ValueError):
                kit.command(tool, ['--help'] * len(tool.fields))


def test_demo_previews_tools_and_keeps_stop_keys(tmp_path, monkeypatch, capsys):
    def forbidden(*args, **kwargs):
        pytest.fail('demo started an external program')
    monkeypatch.setattr(subprocess, 'Popen', forbidden)
    commands = iter(['tools', 'record', 't2', '第一輪', 'sensors', 'health', 'q',
                     'model-tools', 'v13-check', 'config-tools', 'baseline', 'e', 'b'])
    monkeypatch.setattr(builtins, 'input', lambda _: next(commands))
    runtime = DemoPanelRuntime(tmp_path)
    menu(runtime, {}, tmp_path/'settings.json', demo=True)
    output = capsys.readouterr().out
    assert 'rec-start' in output and '第一輪' in output
    assert '【演練】以 CPU 核對 V13 模型輸出' in output
    assert '【演練】比對六腳基準' in output
    assert runtime.emergency


def test_job_stays_responsive_and_cleanup_reaps_helper(tmp_path):
    sleeper = kit.Tool(100, 'sleeper', 'fixture', '等待工具', (sys.executable, '-c', 'import time; time.sleep(60)'))
    job = kit.ToolJob()
    try:
        job.start(sleeper, [], False)
        child = job.process
        assert '執行中' in job.report()
        with pytest.raises(ValueError, match='執行中'):
            job.start(sleeper, [], False)
        job.stop()
        assert child.poll() is not None
        sample = kit.Tool(101, 'sample', 'fixture', '顯示輸出', (sys.executable, '-c', "print('fixture output')"))
        job.start(sample, [], False)
        job.process.wait(timeout=4)
        assert 'fixture output' in job.report() and '代碼 0' in job.report()
    finally:
        job.close()


@pytest.mark.parametrize('response,message', [
    ({'recording': None, 'reason': 'ACK timeout'}, '錄製狀態：未知'),
    ({'recording': False, 'files_closed': True}, '記錄器已確認關檔'),
    ({'recording': True, 'rows': {'summary': 12, 'events': 2}}, '已寫入摘要 12 筆'),
])
def test_recorder_screen_uses_native_reply(response, message):
    fixture = kit.Tool(1, 'rec-status', kit.RECORD, '錄製狀態',
                       (sys.executable, '-c', 'import sys; print(sys.argv[1])', json.dumps(response)))
    job = kit.ToolJob()
    try:
        job.start(fixture, [], False)
        job.process.wait(timeout=4)
        assert message in job.report()
    finally:
        job.close()


def test_launch_from_symlink_without_ros_or_install(tmp_path):
    root = kit.workspace()
    tree = tmp_path/'checkout with spaces'
    tree.mkdir()
    shutil.copy2(root/'robot.sh', tree/'robot.sh')
    (tree/'tools').mkdir()
    shutil.copy2(root/'tools/robot_ros_env.bash', tree/'tools/robot_ros_env.bash')
    (tree/'src').symlink_to(root/'src', target_is_directory=True)
    launcher = tmp_path/'robot'
    launcher.symlink_to(tree/'robot.sh')
    env = {'PATH': '/usr/bin:/bin', 'HOME': str(tmp_path)}
    def run(*args):
        return subprocess.run([str(launcher), *args], cwd=tmp_path, env=env,
                              input='b\n', capture_output=True, text=True, timeout=8)
    assert '6/6' in run('--demo').stdout
    assert 'tools' in run('--help').stdout
    assert 'rec-start' in run('tools','--help').stdout
    assert run('tools','unknown').returncode != 0
    missing = run('--check')
    assert missing.returncode != 0 and '--demo' in missing.stderr

"""A frozen panel service must not leave the operator without a working stop key."""
import os
import shutil
import signal
import socket
import subprocess
import threading
import time

import pytest

from rinbo_control import local_panel
from rinbo_control.local_panel import PanelError, PanelRuntime, exchange


@pytest.fixture
def frozen(tmp_path):
    """Accepts connections and never replies, like the deadlocked service."""
    path = tmp_path/'panel.sock'
    server = socket.socket(socket.AF_UNIX)
    server.bind(str(path)); server.listen(8)
    held = []
    def accept():
        while True:
            try:
                held.append(server.accept()[0])
            except OSError:
                return
    threading.Thread(target=accept, daemon=True).start()
    yield path
    server.close()
    for item in held:
        item.close()


@pytest.fixture
def motion(tmp_path):
    program = tmp_path/'bin'/'rinbo_standing'
    program.parent.mkdir()
    shutil.copy('/bin/sleep', program)
    children = []
    def start(domain='99'):
        children.append(subprocess.Popen([str(program), '60'], env=dict(os.environ, ROS_DOMAIN_ID=domain)))
        time.sleep(.1)
        return children[-1]
    yield program, start
    for child in children:
        if child.poll() is None:
            child.kill()
        child.wait()


def client(tmp_path, endpoint, program, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '99')
    panel = PanelRuntime(tmp_path/'client', lambda _: None,
                         transport=lambda req, **kw: exchange(req, endpoint, **kw))
    monkeypatch.setattr(panel, 'executable', lambda package, name: str(program.with_name(name)))
    return panel


@pytest.mark.parametrize('action', ['StopMotion', 'Stop', 'EmergencyStop'])
def test_unanswered_stop_ends_the_motion_program_within_seconds(tmp_path, frozen, motion, monkeypatch, action):
    program, start = motion
    child, other = start(), start(domain='42')
    panel = client(tmp_path, frozen, program, monkeypatch)
    began = time.monotonic()
    with pytest.raises(PanelError) as error:
        panel.run_action(action, wait=False, cancellable=False)
    assert time.monotonic()-began < 5
    assert child.wait(timeout=1) == -signal.SIGINT and other.poll() is None
    text = str(error.value)
    assert '直接停止動作程式（rinbo_standing）' in text and '實體急停' in text and '已關電' not in text


def test_unanswered_stop_without_motion_still_warns_about_power(tmp_path, frozen, motion, monkeypatch):
    panel = client(tmp_path, frozen, motion[0], monkeypatch)
    with pytest.raises(PanelError, match='沒有找到執行中的動作程式.*實體急停'):
        panel.run_action('Stop', wait=False, cancellable=False)


def test_service_that_freezes_after_accepting_a_stop_is_also_covered(tmp_path, motion, monkeypatch):
    program, start = motion
    child = start()
    def transport(req, **kw):
        if req['action'] == 'ReadLogs' and seen:
            return local_panel.result(req, 'state_unknown', 31, 'timed out', unanswered=True)
        seen.append(req['action'])
        return local_panel.result(req, 'completed' if req['action'] == 'ReadLogs' else 'started')
    seen = []
    panel = client(tmp_path, tmp_path/'unused', program, monkeypatch)
    panel.transport = transport
    with pytest.raises(PanelError, match='直接停止動作程式'):
        panel.run_action('Stop', cancellable=False)
    assert child.wait(timeout=1) == -signal.SIGINT


def test_other_requests_and_answered_stops_never_signal_a_program(tmp_path, frozen, motion, monkeypatch):
    program, start = motion
    child = start()
    panel = client(tmp_path, frozen, program, monkeypatch)
    monkeypatch.setattr(panel, 'stop_without_owner', lambda: pytest.fail('only an unanswered stop may do this'))
    panel.transport = lambda req, **kw: local_panel.result(req, 'state_unknown', 31, 'timed out', unanswered=True)
    with pytest.raises(PanelError):
        panel.run_action('PowerOn', wait=False)
    panel.transport = lambda req, **kw: local_panel.result(req, 'failed', 31, 'native failure')
    with pytest.raises(PanelError, match='native failure'):
        panel.run_action('Stop', wait=False, cancellable=False)
    assert child.poll() is None

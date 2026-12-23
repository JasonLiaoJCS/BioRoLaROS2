"""Rules every panel screen shares: stop keys, the recording question, one command table."""
import builtins
import itertools
import json
import os
from pathlib import Path
import pty
import sys

import pytest
import yaml

from rinbo_control import commands, driver_recording, live_view, panel_menu
from rinbo_control.cycle_file import RSLIP
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.experiment import MOTIONS
from rinbo_control.local_panel import PanelRuntime
from rinbo_control.motion_limits import FIELDS, NODES
from rinbo_control.recording_history import browse
from rinbo_control.runtime import Cancelled
from rinbo_control.terminal import STOP_WORDS, StopKeys

ROOT = Path(__file__).resolve().parents[3]
KEYS = {b's': 'StopMotion', b'x': 'Stop', b' ': 'Stop', b'\x1b': 'Stop', b'e': 'EmergencyStop',
        b'sx': 'Stop', b'xse': 'EmergencyStop'}


@pytest.fixture
def terminal(monkeypatch):
    master, slave = pty.openpty()
    with os.fdopen(slave, 'r') as stream:
        monkeypatch.setattr(sys, 'stdin', stream)
        yield master
    os.close(master)


class Demo(DemoPanelRuntime):
    """Remembers what was really requested, after the recording question, and its answer."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sent, self.answers, self.data = [], [], None

    def run_action(self, action, **kwargs):
        chooser = self.choose_recording
        if action in MOTIONS:
            self.answers.append(chooser(action))
        self.sent.append(action)
        self.data = kwargs.get('data')
        self.choose_recording = None
        try:
            return super().run_action(action, **kwargs)
        finally:
            self.choose_recording = chooser


def drive(tmp_path, monkeypatch, words, runtime=None):
    runtime = runtime or Demo(tmp_path)
    words = iter(words)
    monkeypatch.setattr(builtins, 'input', lambda _: next(words))
    monkeypatch.setattr(panel_menu.Menu, 'show_tripod', lambda self: None)
    panel_menu.menu(runtime, {}, tmp_path/'settings.json', demo=True)
    return runtime


# Stop keys -----------------------------------------------------------------------

@pytest.mark.parametrize('key,action', KEYS.items())
def test_waiting_screen_stop_keys(terminal, tmp_path, monkeypatch, key, action):
    sent, keys = [], StopKeys()
    def transport(req, **_):
        sent.append(req['action'])
        if req['action'] == 'Standing':
            os.write(terminal, key)
            return dict(request_id=req['request_id'], action='Standing', status='started', exit_code=0)
        if req['action'] == 'ReadLogs':
            return dict(exit_code=0, operations=[], events=[])
        return dict(request_id=req['request_id'], action=req['action'], status='completed', exit_code=0)
    with keys, pytest.raises(Cancelled):
        PanelRuntime(tmp_path, lambda _: None, keys.requested, transport=transport).run_action('Standing')
    assert [name for name in sent if name not in ('Standing', 'ReadLogs')] == [action]


@pytest.mark.parametrize('tab', live_view.TABS)
@pytest.mark.parametrize('key,action', KEYS.items())
def test_reading_screen_stop_keys_match_the_waiting_screen(terminal, tab, key, action):
    sent = []
    class Runtime:
        def run_action(self, name, **_):
            sent.append(name)
    class Fpga:
        def start(self): pass
        def report(self, view): return view
    class Encoders:
        def poll(self): return None
        def close(self): pass
    def draw(text):
        assert '[s] 停動作，保留動力' in text and '[e] 急停' in text
        os.write(terminal, b'b' if sent else key)
    live_view.watch(Runtime(), draw, None, Fpga(), tab, status=lambda: '狀態', encoders=Encoders(), period=.01)
    assert sent == [action]


def test_arrow_key_is_not_an_escape_stop(terminal):
    os.write(terminal, b'\x1b[A')
    assert live_view.read_key(None, 1) is None


def test_stronger_stop_overtakes_a_slow_gentle_stop(tmp_path):
    sent = []
    def transport(req, **_):
        sent.append(req['action'])
        if req['action'] == 'ReadLogs':
            return dict(exit_code=0, operations=[], events=[])
        status = 'started' if req['action'] == 'StopMotion' else 'completed'
        return dict(request_id=req['request_id'], action=req['action'], status=status, exit_code=0)
    runtime = PanelRuntime(tmp_path, lambda _: None, lambda: 'EmergencyStop', transport=transport)
    assert runtime.run_action('StopMotion', cancellable=False)['action'] == 'EmergencyStop'
    assert [name for name in sent if name != 'ReadLogs'] == ['StopMotion', 'EmergencyStop']


def test_typed_stop_words_mean_the_same_on_every_page(tmp_path, monkeypatch):
    for page in ('main', 'g', 'u', 'y', 'i', 'w', 'm', 'p', 'pmore', 'a', 'more'):
        runtime = Demo(tmp_path)
        monkeypatch.setattr(panel_menu.Menu, 'power_off', lambda self: runtime.sent.append('Stop'))
        drive(tmp_path, monkeypatch, [page, 's', 'x', 'e', 'b'], runtime)
        assert runtime.sent == ['StopMotion', 'Stop', 'EmergencyStop'], page


# Recording question ----------------------------------------------------------------

@pytest.mark.parametrize('answer,recorded', [('d', 'dual'), ('y', True), ('n', False)])
def test_recording_question_starts_only_on_a_listed_letter(terminal, tmp_path, monkeypatch, answer, recorded):
    runtime = drive(tmp_path, monkeypatch, ['3', answer, 'b'])
    assert runtime.sent == ['Calibration'] and runtime.answers == [recorded]


@pytest.mark.parametrize('command', ['3', '4', '5', 'track 0.1', 'single L2', 'ready'])
@pytest.mark.parametrize('answer', ['', 'q', '1', 'dy'])
def test_enter_or_anything_else_cancels_every_motion(terminal, tmp_path, monkeypatch, command, answer):
    runtime = drive(tmp_path, monkeypatch, [command, answer, 'b'])
    assert runtime.sent == runtime.answers == []


@pytest.mark.parametrize('answer', ['n', ''])
def test_pure_rslip_must_be_recorded(terminal, tmp_path, monkeypatch, answer):
    assert not drive(tmp_path, monkeypatch, ['y', '2', 'run 0.1', answer, 'b']).sent


def test_stop_word_at_the_question_stops_and_starts_nothing(terminal, tmp_path, monkeypatch):
    assert drive(tmp_path, monkeypatch, ['4', 'e', 'b']).sent == ['EmergencyStop']


# Pages -----------------------------------------------------------------------------

def test_trajectory_page_never_starts_from_digits_or_a_bare_name(tmp_path, monkeypatch, capsys):
    words = ['y', '3', '4', 'run', '1', '2', '1', 'v', '5', 'track', 'ref', 'b']
    assert not drive(tmp_path, monkeypatch, words).sent
    text = capsys.readouterr().out
    assert '先選 1 或 2' in text and '只是預覽，沒有啟動' in text and '數字只選檔案' in text
    runtime = drive(tmp_path, monkeypatch, ['y', '2', 'run', 'b'])
    assert runtime.sent == ['Tripod'] and runtime.data == dict(cycle=RSLIP, speed=.1)


def test_r_is_the_run_list_on_every_page_and_never_replaces_the_plan(tmp_path, monkeypatch, capsys):
    pages = ['main', 'g', 'u', 'y', 'i', 'w', 'm', 'p', 'a', 'more']
    drive(tmp_path, monkeypatch, [word for page in pages for word in (page, 'r', 'b')]+['b'])
    assert capsys.readouterr().out.count('場次清單　共 0 場') == len(pages)
    assert not (tmp_path/'settings.json').exists()


def test_every_listed_command_is_understood(tmp_path, monkeypatch):
    """No word in the table may fall through to the unknown-command message."""
    unknown = []
    for word in commands.WORDS:
        answers = itertools.cycle(['b', '', '0', 'q'])   # leave whatever the word opened
        monkeypatch.setattr(builtins, 'input', lambda _: next(answers))
        menu = panel_menu.Menu(Demo(tmp_path), {}, tmp_path/'settings.json', True)
        try:
            choice = menu.shared_choice(word)
            if choice is not None:
                menu.dispatch(choice)
        except (Cancelled, RuntimeError, ValueError) as exc:
            if '看不懂' in str(exc) or '請選選單項目' in str(exc):
                unknown.append(word)
        finally:
            menu.close()
    assert not unknown


def test_command_document_matches_the_panel():
    text = (ROOT/'docs/ROBOT_TERMINAL_COMMANDS.md').read_text(encoding='utf-8')
    assert commands.markdown().strip() in text


# Recordings ------------------------------------------------------------------------

def test_fetched_trace_joins_its_own_run(tmp_path, monkeypatch):
    name = 'run-20261223T010203000000Z'
    run = tmp_path/'20261223_090203_000000_Standing'
    run.mkdir()
    (run/'driver-run.json').write_text(json.dumps(dict(run=name)))
    placed = []
    monkeypatch.setattr(driver_recording, 'fetch', lambda ip, item, folder: placed.append(folder) or '已取回')
    assert run.name in driver_recording.fetch_to('ip', name, tmp_path)
    assert placed == [run]
    (run/'sbrio').mkdir()
    (run/'sbrio/report.txt').write_text(driver_recording.COMPLETE)
    assert '先前已完整取回' in driver_recording.fetch_to('ip', name, tmp_path) and placed == [run]


def test_run_list_checks_fetches_and_goes_back_one_level(tmp_path):
    run = tmp_path/'20261223_090203_000000_Tripod'
    run.mkdir()
    (run/'summary.csv').write_text('orin_epoch_ns\n1\n')
    keys, screens, asked = iter(['1', 'h', 'f', 'b', 'b']), [], []
    leave = browse(tmp_path, tmp_path, lambda _: next(keys), screens.append,
                   check=lambda item: asked.append(('h', item.folder)) or '各腳正常',
                   fetch=lambda item: asked.append(('f', item.folder)) or '背景取回中')
    assert leave is None and asked == [('h', run), ('f', run)]
    assert '各腳正常' in screens[2] and '背景取回中' in screens[3] and '共 1 場' in screens[-1]
    for word in ('x', 's', 'e', 'off'):
        assert browse(tmp_path, tmp_path, lambda _: word, screens.append) == word and word in STOP_WORDS


# Protected parameters --------------------------------------------------------------

def test_restore_limits_equal_the_protected_baseline():
    saved = yaml.safe_load((ROOT/'config/parameter_baselines/standard_20261204_six_legs/native.yaml').read_text())
    nodes = saved.get('parameters', saved)
    for stage, fields in FIELDS.items():
        node = nodes[NODES[stage]]
        for key, field in fields.items():
            assert (node[key] if key == 'max_pwm' else node['safety'][key]) == field.default, (stage, key)

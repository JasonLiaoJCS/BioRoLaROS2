import builtins
import sqlite3
from datetime import datetime

import pytest

from rinbo_control import recording_history as history
from rinbo_control.panel_menu import menu
from rinbo_control.demo import DemoPanelRuntime


def make_run(root, name):
    folder = root/name
    folder.mkdir()
    (folder/'summary.csv').write_bytes(
        b'ros_time_s,wall_time,row\n1,2026-12-13T16:17:16,1\n2,2026-12-13T16:17:17,2')
    return folder


def test_reopen_interrupted_run_from_data_menu(tmp_path, monkeypatch, capsys):
    old = make_run(tmp_path, '20261213_161640_Tripod-abc_42')
    new = make_run(tmp_path, '20261213_161645_new_43')
    runtime = DemoPanelRuntime(tmp_path)
    monkeypatch.setenv('SSH_CONNECTION', '192.0.2.9 2345 192.0.2.7 2222')
    monkeypatch.setattr(runtime, 'run_action', lambda *a, **kw: pytest.fail('motion dispatched'))
    inputs = iter(['i', 'r', '99', '2', '', '', 'b'])
    monkeypatch.setattr(builtins, 'input', lambda prompt: next(inputs))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)
    text = capsys.readouterr().out
    assert '16:16:40 → 16:17:16' in text and '尾列未寫完' in text
    commands = [line for line in text.splitlines() if line.startswith('scp ')]
    assert len(commands) == 1
    assert commands[0].startswith('scp -r -P 2222 ')
    assert f'@192.0.2.7:{old}" .' in commands[0] and str(new) not in commands[0]


def test_refresh_pagination_and_stable_selection(tmp_path, monkeypatch):
    for i in range(4):
        make_run(tmp_path, f'20261213_16160{i}_test')
    monkeypatch.setenv('LINES','14')
    def keys():
        yield 'n'
        make_run(tmp_path, '20261213_161655_later')
        yield '1'
        yield ''
        yield 'p'
        yield 'r'
        yield '1'
        yield 'e'
    inputs = keys()
    views = []
    assert history.browse(tmp_path, tmp_path, lambda _:next(inputs), views.append) == 'e'
    commands = [screen for screen in views if 'scp -r' in screen]
    assert len(commands) == 2 and '161600_test' in commands[0] and '161655_later' in commands[1]


def test_fpga_and_partial_raw_data_without_recorder(tmp_path):
    fpga = tmp_path/'fpga-20261212-235959-abcd1234'
    fpga.mkdir()
    stamp = datetime(2026,12,13,0,0,1).astimezone().isoformat()
    (fpga/'fpga.csv').write_text(f'received_utc,error,channel\n{stamp},,0\n')
    (tmp_path/'20261213_100000_link').symlink_to(fpga)
    raw = tmp_path/'20261213_111111_測試'
    raw.mkdir()
    (raw/'power_samples.csv').write_bytes(b'partial')
    (tmp_path/'panel.sqlite3').write_bytes(b'broken')
    runs = history.recordings(tmp_path, tmp_path)
    assert [run.name for run in runs] == ['測試','FPGA']
    assert runs[0].times()[1] and '未知' in runs[0].times()[0]
    assert runs[1].times() == ('2026/12/12 23:59:59 → 12/13 00:00:01',False)


def test_tripod_labels_use_matching_request_only(tmp_path):
    rid = 'a'*32
    make_run(tmp_path, '20261213_161640_Tripod-'+rid+'_42')
    db = sqlite3.connect(tmp_path/'panel.sqlite3')
    db.execute('CREATE TABLE requests (id TEXT PRIMARY KEY, request TEXT)')
    db.execute('INSERT INTO requests VALUES (?,?)', (rid,'{"data":{"leg":"R3"}}'))
    db.commit()
    db.close()
    assert history.recordings(tmp_path,tmp_path)[0].name == '單腳 R3'

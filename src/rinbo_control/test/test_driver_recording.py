import io
import json
import tarfile

import pytest

from rinbo_control import driver_recording as driver
from rinbo_control import experiment as ex
from rinbo_control.panel_protocol import validate
from test_panel_api import request

NAME='run-20261213T123456123456Z'


def test_pair_tied_to_one_request(tmp_path,monkeypatch):
    q=validate(request('Tripod',record=True,dual=True))
    log=[]
    path=tmp_path/'data'
    path.mkdir()
    def recorder(action,**kw):
        log.append(action)
        return dict(status='recording',recording=True,run_dir=str(path))
    monkeypatch.setattr(ex,'call',recorder)
    monkeypatch.setattr(driver,'arm',lambda ip,rid: NAME)
    monkeypatch.setattr(driver,'stop',lambda ip,name:log.append(('stop',ip,name)))
    monkeypatch.setattr(driver,'fetch',lambda ip,name,directory:'test report')
    m=ex.MotionRecorder(tmp_path,lambda *a:None)
    m.start(q)
    assert json.loads((path/'driver-run.json').read_text())['run']==NAME
    m.finished(q['request_id'])
    m.pool.shutdown()
    m.downloads.shutdown()
    assert log==['start','stop',('stop',q['sbrio_ip'],NAME)]
    assert m.recent[q['request_id']]['closed']


def test_unavailable_driver_cancels_new_run(tmp_path,monkeypatch):
    log=[]
    def recorder(action,**kw):
        log.append(action)
        return dict(status='recording',recording=True,run_dir=str(tmp_path))
    def offline(*args):
        raise OSError('no frames')
    monkeypatch.setattr(ex,'call',recorder)
    monkeypatch.setattr(driver,'arm',offline)
    m=ex.MotionRecorder(tmp_path,lambda *a:None)
    with pytest.raises(RuntimeError,match='取消'):
        m.start(request('Tripod',record=True,dual=True))
    m.pool.shutdown()
    assert log==['start','stop']


def test_selection_keeps_identity(tmp_path,monkeypatch):
    b=driver.Browser()
    with pytest.raises(ValueError):
        validate(request('Tripod',dual=True))
    with pytest.raises(ValueError):
        driver.checked('../'+NAME)
    calls=[]
    monkeypatch.setattr(driver,'catalog',lambda ip:[dict(state='recording',run=NAME)])
    monkeypatch.setattr(driver,'stop',lambda ip,name:calls.append((ip,name)))
    monkeypatch.setattr(driver,'fetch',lambda ip,name,path:name)
    assert 'sdt1' in b.run('ip','sd',tmp_path)
    with pytest.raises(ValueError):
        b.run('ip','sd1',tmp_path)
    assert not calls
    assert b.run('ip','sdt1',tmp_path)=='找不到同場的 Orin 錄製，單獨存放。\n'+NAME
    assert calls==[('ip',NAME)]


def test_only_ordinary_chunks(tmp_path):
    data=io.BytesIO()
    with tarfile.open(fileobj=data,mode='w') as tar:
        entry=tarfile.TarInfo('../outside')
        tar.addfile(entry)
    data.seek(0)
    with pytest.raises(ValueError):
        driver.extract(data,tmp_path)


def test_insufficient_space_before_download(tmp_path,monkeypatch):
    calls=[]
    def command(ip,cmd):
        calls.append(cmd)
        return '999999999999'
    monkeypatch.setattr(driver,'remote',command)
    with pytest.raises(RuntimeError,match='空間不足'):
        driver.fetch('ip',NAME,tmp_path)
    assert len(calls)==1 and not list(tmp_path.iterdir())

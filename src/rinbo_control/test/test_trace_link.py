"""Real datagrams and pipes, private address, no ROS/core/SSH."""
import contextlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import uuid

import pytest
from rinbo_control import driver_recording as dr, experiment as ex

TOOLS = Path(__file__).resolve().parents[3]/'tools/runaway'
CODE = """import sys
sys.path.insert(0,sys.argv.pop(1))
import sbrio_recorder as r
r.ADDRESS=chr(0)+sys.argv.pop(1)
r.OWNER_TIMEOUT=1.7
r.SILENT_TIMEOUT=.8
r.main()"""


@pytest.fixture
def stream(monkeypatch,tmp_path):
    import importlib.util
    spec=importlib.util.spec_from_file_location('trace_fixture',TOOLS/'sbrio_recorder.py')
    fmt=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fmt)
    addr='test-'+uuid.uuid4().hex
    cmd=[sys.executable,'-c',CODE,str(TOOLS),addr,'follow']
    env=dict(os.environ,RSLIP_TRACE_ROOT=str(tmp_path))
    @contextlib.contextmanager
    def local(ip,command):
        yield cmd+[command.split()[-1]],env
    monkeypatch.setattr(dr,'ssh_command',local)
    stop=threading.Event()
    def sender():
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as sock:
            sock.settimeout(.05)
            fields=[0]*len(fmt.KEYS)
            while not stop.wait(.008):
                fields[fmt.KEYS.index('seq')]+=1
                with contextlib.suppress(OSError):
                    sock.sendto(fmt.FRAME.pack(*fields),chr(0)+addr)
    thread=threading.Thread(target=sender,daemon=True)
    thread.start()
    yield cmd,env,stop
    stop.set()
    thread.join(1)


def test_owned_channel_exclusive_and_immediate_reuse(stream,tmp_path):
    first=dr.arm('local','one')
    with pytest.raises(RuntimeError,match='尚未結束'):
        dr.arm('local','other')
    time.sleep(1.85)
    assert not dr.lost('local',first)
    dr.release('local',first)
    assert dr.stop('local',first)=='panel_stop'
    second=dr.arm('local','two')
    assert first!=second
    stream[2].set()
    deadline=time.monotonic()+4
    while not dr.lost('local',second) and time.monotonic()<deadline:
        time.sleep(.05)
    assert dr.lost('local',second)
    assert dr.stop('local',second)=='driver_silent'


@pytest.mark.parametrize('eof',[False,True])
def test_panel_crash_or_missing_pulses(stream,tmp_path,eof):
    cmd,env,_=stream
    with subprocess.Popen(cmd+['panel-lost'],env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE) as proc:
        start=json.loads(proc.stdout.readline())
        assert start['state']=='recording'
        if eof:
            proc.stdin.close()
        assert proc.wait(timeout=4)==0
        end=json.loads(proc.stdout.readline())
        assert end['state']=='closed' and end['run']==start['run']
        assert end['reason']==('owner_disconnected' if eof else 'owner_timeout')
        assert end['frames']>=start['frames']
    name=dr.arm('local','next')
    assert dr.stop('local',name)=='panel_stop'


def test_retry_exact_run_only(tmp_path,monkeypatch):
    scheduled=[]
    class Timer:
        def __init__(self,delay,fn,args):scheduled.append((fn,args))
        def start(self): pass
    monkeypatch.setattr(threading,'Timer',Timer)
    m=ex.MotionRecorder(tmp_path,lambda *a:None)
    directory=tmp_path/'first'
    directory.mkdir()
    stops=[]
    def stop(ip,name):
        stops.append(name)
        if len(stops)==1: raise OSError('timed out')
    monkeypatch.setattr(dr,'stop',stop)
    monkeypatch.setattr(dr,'fetch',lambda *a:'ok')
    monkeypatch.setattr(ex,'call',lambda *a,**kw:dict(run_dir=str(directory)))
    m.owned['abc']=str(directory)
    m.links['abc']=dict(ip='host',run='old')
    m.finish_all()
    m.pool.shutdown()
    path=tmp_path/'motion-record-abc.json'
    assert json.loads(path.read_text())['local_closed']
    assert '未確認' in m.recent['abc']['state']
    assert len(scheduled)==1
    fn,args=scheduled.pop()
    fn(*args)
    m.downloads.shutdown()
    assert stops==['old','old'] and not path.exists()

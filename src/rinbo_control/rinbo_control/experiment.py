"""Orin recorder client and run-scoped closing, independent of terminal lifetime."""
from concurrent.futures import ThreadPoolExecutor
import getpass
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import shlex
import socket
import subprocess
import threading
import uuid

from .operator_tools import workspace
from . import driver_recording as driver
from .plans import atomic_json

MOTIONS={'Manual','WireTest','Tripod','RLStart','Calibration','Standing'}
STOP_ACTIONS={'Stop','StopMotion','EmergencyStop','RLNormalStop'}


def motion_run_name(req):
    from .cycle_file import RSLIP
    prefix = req['action']
    if prefix == 'Tripod' and (req.get('data') or {}).get('cycle') == RSLIP:
        speed = format(req['data']['speed'], 'g').replace('.', 'p')
        prefix = 'RSLIPref_x'+speed
    return prefix+'-'+req['request_id']


def stop_download_hint(record_name, root):
    hint = '若有錄製，資料在 '+str(root)+'。面板輸入 z 可取得最近錄製的壓縮檔下載指令。'
    if not record_name:
        return hint
    # The native recorder names its directory <timestamp>_<action-UUID>_<pid>.
    # Match this terminal's request even if another test has since been recorded.
    try:
        matches = [path for path in root.glob('*_'+record_name+'_*') if path.is_dir()]
    except OSError:
        return hint
    if len(matches) == 1:
        return '本終端的測試資料夾（請在錄製關檔後下載）\n'+transfer(matches[0], directory=True)
    return hint


def call(action, *, name=None, expected=None, rid=None):
    args=['/usr/bin/python3',str(workspace()/'tools/rinbo_recorder_client.py'),action,'--json',
          '--domain',os.getenv('ROS_DOMAIN_ID','99'),'--request-id',rid or uuid.uuid4().hex]
    if name: args+=['--name',name]
    if expected: args+=['--if-run-dir',expected]
    if action!='start': args+=['--no-start']
    try:
        result=subprocess.run(args,capture_output=True,text=True,timeout=180 if action=='export' else 35)
        data=json.loads(result.stdout.strip().splitlines()[-1])
    except (ValueError,IndexError,subprocess.TimeoutExpired) as exc:
        raise RuntimeError('錄製狀態未知，請用 rec-status 查詢。') from exc
    if result.returncode or data.get('exit_code'):
        if data.get('status')=='legacy_recorder_active':
            raise RuntimeError('舊版記錄器正在使用，請用原操作流程關檔。')
        raise RuntimeError('錄製狀態待查：'+str(data.get('reason') or data.get('status')))
    if data.get('schema_version')!=2 or data.get('command_source')!='diagnostic':
        raise RuntimeError('需要 diagnostic 模式的 v2 原生記錄器。')
    if action=='stop' and data.get('files_closed') is not True:
        raise RuntimeError('未確認關檔，請查錄製狀態。')
    return data


def transfer(path, directory=False):
    connection=os.environ.get('SSH_CONNECTION','').split()
    host=socket.gethostname()
    if len(connection)==4:
        try: host=str(ipaddress.ip_address(connection[2]))
        except ValueError: pass
    if ':' in host: host='['+host+']'
    remote=f'{getpass.getuser()}@{host}:{path}'
    # Double quotes work in both PowerShell and POSIX terminals for generated filenames.
    return '在筆電另開終端，複製下一行即可下載到目前資料夾\nscp '+('-r ' if directory else '')+('-P '+connection[3]+' ' if len(connection)==4 and connection[3].isdigit() and connection[3]!='22' else '')+'"'+remote.replace('"','\\"')+'" .'


def report(data):
    lines=[('錄製中' if data['recording'] else '未錄製')+'　'+str(data.get('name') or ''),
           'Orin　'+str(data.get('run_dir') or '尚無資料夾'),
           '列數　'+'　'.join(f'{k}={v}' for k,v in data.get('rows',{}).items())]
    if data.get('files_closed') is True: lines.append('原生記錄器已確認關檔')
    lines+=['資料年齡　'+'　'.join(f'{k}={v["age_s"]:.2f}s' if isinstance(v.get('age_s'),(int,float)) else k+'=無資料'
                          for k,v in data.get('topics',{}).items())]
    if data.get('export'):
        info=data['export'];path=Path(info['path'])
        digest=hashlib.sha256()
        with path.open('rb') as f:
            for block in iter(lambda:f.read(1024*1024),b''): digest.update(block)
        if path.stat().st_size!=info['bytes'] or digest.hexdigest()!=info['sha256']:
            raise RuntimeError('匯出檔案大小或 SHA-256 核對失敗')
        lines+= [str(path),f'{info["bytes"]} bytes　SHA-256 {digest.hexdigest()}',transfer(path)]
    elif data.get('files_closed') is True and data.get('run_dir'):
        lines.append(transfer(data['run_dir'], directory=True))
    return '\n'.join(lines)


class MotionRecorder:
    def __init__(self,root,emit):
        self.root,self.emit=Path(root),emit
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.lock=threading.Lock()
        self.owned={}
        self.downloads=ThreadPoolExecutor(max_workers=1)
        self.recent={}
        for path in self.root.glob('motion-record-*.json'):
            self.pool.submit(self.recover,path)

    def recover(self,path):
        try:
            info=json.loads(path.read_text())
            if info.get('run_dir'):
                self.close_run(info['id'],info['run_dir'])
            else:
                data=call('status')
                if data['recording'] and data['name']==info['name']:
                    self.close_run(info['id'],data['run_dir'])
                elif not data['recording']:
                    path.unlink(missing_ok=True)
        except Exception as exc: self.emit('Recorder',str(exc))

    def start(self,req):
        self.pool.submit(self.open_run,req).result()

    def open_run(self,req):
        rid=req['request_id'];name=motion_run_name(req)
        path=self.root/('motion-record-'+rid+'.json')
        atomic_json(path,dict(id=rid,name=name))
        try:
            data=call('start',name=name,rid=rid)
        except Exception:
            self.pool.submit(self.recover,path)
            raise
        if not data.get('recording') or not data.get('run_dir'):
            raise RuntimeError('未取得錄製開始確認。')
        with self.lock:
            self.recent[rid]=dict(state='已收到開始錄製確認',name=data.get('name',name),path=data['run_dir'])
            if len(self.recent)>64: self.recent.pop(next(iter(self.recent)))
        if data['status']=='already_recording':
            if name.startswith('RSLIPref_'):
                path.unlink(missing_ok=True)
                raise RuntimeError('已有錄製，請先結束上一場。未啟動 R-SLIP。')
            directory=data['run_dir']
            if req.get('dual') and not (Path(directory)/'driver-run.json').exists():
                raise RuntimeError('已有 Orin 錄製，請先結束該場再選雙端。')
            with self.lock:
                prior=next((key for key,value in self.owned.items() if value==directory),None)
                if prior:
                    atomic_json(path,dict(id=rid,name=name,run_dir=directory))
                    self.owned[rid]=self.owned.pop(prior)
                    (self.root/('motion-record-'+prior+'.json')).unlink(missing_ok=True)
                    self.emit('Recorder','本次接管繼續錄製　'+directory)
                    return
            path.unlink(missing_ok=True)
            self.emit('Recorder','沿用原本錄製，原操作者負責關檔。'+data['run_dir'])
            return
        with self.lock: self.owned[rid]=data['run_dir']
        atomic_json(path,dict(id=rid,name=name,run_dir=data['run_dir']))
        if req.get('dual'):
            try:
                ip=req['sbrio_ip']
                run=driver.arm(ip,rid)
                atomic_json(Path(data['run_dir'])/'driver-run.json',dict(ip=ip,run=run))
                with self.lock:
                    self.recent[rid]['state']='Orin 與 sbRIO 已開始收資料'
            except Exception as exc:
                self.finished(rid)
                raise RuntimeError('雙端錄製未確認，已取消本次動作。可在資料頁按 sd 查詢。'+str(exc)) from exc
        self.emit('Recorder','開始錄製　'+data['run_dir'])

    def finished(self,rid):
        with self.lock: directory=self.owned.pop(rid,None)
        if directory: self.pool.submit(self.close_run,rid,directory)

    def close_run(self,rid,directory):
        meta=Path(directory)/'driver-run.json'
        closed=False
        try:
            data=call('stop',expected=directory)
            closed=True
            with self.lock:
                self.recent[rid]=dict(state='底層資料取回中' if meta.exists() else '已確認關檔',path=directory)
            self.emit('Recorder','已關檔　'+data['run_dir'])
            (self.root/('motion-record-'+rid+'.json')).unlink(missing_ok=True)
        except Exception as exc:
            self.emit('Recorder',str(exc))
        if meta.exists():
            try:
                info=json.loads(meta.read_text())
                driver.stop(info['ip'],info['run'])
                self.downloads.submit(self.download,rid,directory,info,closed)
            except Exception as exc:
                self.trace_result(rid,directory,'底層關檔待查，按 i → sd　'+str(exc),closed)

    def download(self,rid,directory,info,closed):
        try:
            result=driver.fetch(info['ip'],info['run'],directory).splitlines()[0]
        except Exception as exc:
            result='底層取回失敗，按 i → sd　'+str(exc)
        self.trace_result(rid,directory,result,closed)

    def trace_result(self,rid,directory,result,closed):
        if not closed: result='Orin 關檔待查　'+result
        with self.lock:
            self.recent[rid]=dict(state=result,path=directory,closed=closed)
        self.emit('Recorder',result)


class RecorderMenu:
    """Recorder I/O runs outside the interactive keyboard loop."""
    def __init__(self):
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.job=None
        self.browser=driver.Browser()

    def launch(self,action,name=None):
        if self.job and not self.job.done(): raise ValueError('錄製要求處理中；請查看 data。')
        self.job=self.pool.submit(lambda: report(call(action,name=name)))

    def driver(self,ip,choice,folder):
        if self.job and not self.job.done(): raise ValueError('錄製要求處理中')
        self.job=self.pool.submit(self.browser.run,ip,choice,folder)

    def message(self):
        if not self.job: return ''
        if not self.job.done(): return '正在等候記錄器回覆…'
        try: return self.job.result()
        except Exception as exc: return str(exc)

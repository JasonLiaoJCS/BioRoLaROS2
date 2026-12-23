"""Passive sbRIO trace collection. No control, power or service commands."""
from datetime import datetime, timezone
from contextlib import contextmanager
import json
import threading
import select
import os
from pathlib import Path
import re
import shutil
import subprocess
import tarfile
import tempfile

from .operator_tools import workspace
from .ssh_auth import automatic_auth, password_path
from .sbrio_discovery import DEFAULTS, PUBLIC_KEY, network

SCRIPT = '/home/admin/rinbo_sbRIO_ws/rinbo_fpga_driver/sbrio_recorder.py'
ROOT = '/media/mmcblk0p1/rslip-traces'
RUN = re.compile(r'run-[0-9]{8}T[0-9]{12}Z')
ACTIVE = {'recording', 'listening', 'driver stream silent'}
STATES = {'recording':'錄製中','listening':'等資料','driver stream silent':'無新資料',
          'closed':'已關檔','error':'寫入失敗','interrupted':'中斷'}


@contextmanager
def ssh_command(ip, command):
    net = network()
    if not net.eligible(ip) or not net.routes_to(ip):
        raise RuntimeError('sbRIO 路由已變，請重新檢查連線。')
    with tempfile.TemporaryDirectory() as tmp:
        hosts = Path(tmp)/'known_hosts'
        hosts.write_text(ip+' '+PUBLIC_KEY+'\n')
        key = next((k for k in (ip,*DEFAULTS.values()) if password_path(k).exists()),ip)
        opts,env = automatic_auth(key,tmp)
        if env is None:
            opts = ['-o','BatchMode=yes']
        args = ['ssh','-F','/dev/null','-T','-b',net.src,'-o','HostKeyAlgorithms=ssh-ed25519',
                '-o','StrictHostKeyChecking=yes','-o','GlobalKnownHostsFile=/dev/null',
                '-o',f'UserKnownHostsFile={hosts}','-o','ConnectTimeout=4',*opts,'admin@'+ip,command]
        if command.startswith('python3 '+SCRIPT+' follow '):
            args[1:1] = ['-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2']
        yield args,env


def remote(ip, command, output=None):
    with ssh_command(ip,command) as (args,env):
        result = subprocess.run(args,env=env,stdin=subprocess.DEVNULL,stderr=subprocess.PIPE,
                                stdout=output or subprocess.PIPE,timeout=180 if output else 12)
        if result.returncode:
            reason = result.stderr.decode(errors='replace').strip().splitlines()
            raise RuntimeError('sbRIO 錄製連線或讀寫失敗。'+(reason[-1][:150] if reason else '請檢查 SD 卡與 SSH'))
        if not output:
            return result.stdout.decode()


def checked(name):
    if not RUN.fullmatch(name):
        raise ValueError('無效的底層錄製編號')
    return name


# A single SSH pipe carries ownership pulses. No repeated SSH handshakes and
# no dependence on the control loop. EOF, loss of the panel or a dead link
# causes the sbRIO process to close its own trace even if a stop RPC fails.
_links = {}
_links_lock = threading.Lock()


class TraceLink:
    def __init__(self, ip, rid):
        self.ip, self.label = ip, 'panel-'+rid
        self.ready = threading.Event()
        self.release = threading.Event()
        self.run = self.closed = None
        self.error = ''
        self.worker = threading.Thread(target=self._serve, daemon=True)

    def _serve(self):
        try:
            with ssh_command(self.ip, 'python3 '+SCRIPT+' follow '+self.label) as (args,env):
                with subprocess.Popen(args, env=env, stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                      start_new_session=True) as proc:
                    try:
                        if not select.select([proc.stdout],[],[],9)[0]:
                            raise RuntimeError('等待 sbRIO 錄製確認逾時')
                        first=proc.stdout.readline()
                        if not first:
                            proc.wait(timeout=2)
                            reason=proc.stderr.read().decode(errors='replace').strip()
                            if 'address busy' in reason:
                                raise RuntimeError('sbRIO 有其他錄製尚未結束，請用 sd 核對場次。')
                            raise RuntimeError(reason[-180:] or 'sbRIO 錄製未啟動')
                        data=json.loads(first)
                        if (data['state']!='recording' or not data['frames']
                                or data['experiment']!=self.label):
                            raise RuntimeError('未收到 sbRIO Driver 資料，錄製已取消')
                        self.run=checked(data['run'])
                        self.ready.set()
                        while not self.release.wait(1):
                            if proc.poll() is not None:
                                break
                            proc.stdin.write(b'.')
                            proc.stdin.flush()
                        if proc.poll() is None:
                            proc.stdin.write(b'X')
                            proc.stdin.flush()
                        proc.wait(timeout=4)
                        end=json.loads(proc.stdout.readline())
                        if (end.get('run')==self.run and end.get('experiment')==self.label
                                and end.get('state')=='closed'):
                            self.closed=end
                    finally:
                        if proc.poll() is None:
                            proc.kill()
        except Exception as exc:
            self.error=str(exc)
        finally:
            self.ready.set()

def arm(ip,rid):
    if not re.fullmatch('[a-zA-Z0-9_-]{1,80}',rid):
        raise ValueError('錄製代號格式不符')
    link=TraceLink(ip,rid)
    link.worker.start()
    if not link.ready.wait(12) or not link.run:
        link.release.set()
        raise RuntimeError(link.error or 'sbRIO 錄製確認逾時')
    with _links_lock:
        _links[ip,link.run]=link
    return link.run


def release(ip,name):
    with _links_lock:
        link=_links.get((ip,name))
        if link:
            link.release.set()


def lost(ip,name):
    with _links_lock:
        link=_links.get((ip,name))
        return bool(link and not link.release.is_set() and not link.worker.is_alive())


def stop(ip,name):
    with _links_lock:
        link=_links.pop((ip,checked(name)),None)
    if link:
        link.release.set()
        link.worker.join(5)
        if link.closed:
            return link.closed.get('reason','')
    # Never stop the latest run by default, even after a reboot.
    remote(ip,f'python3 {SCRIPT} stop {ROOT}/{name}')


def catalog(ip):
    runs = json.loads(remote(ip,f'python3 {SCRIPT} catalog'))
    for item in runs:
        checked(item['run'])
    return runs


def listing(rows,offset):
    lines = ['sbRIO 底層資料　開始 → 最後寫入（設備時鐘換算，可能有時差）　狀態　筆數／缺號']
    for idx,item in enumerate(rows[offset:offset+6],1):
        start = datetime.strptime(item['run'],'run-%Y%m%dT%H%M%S%fZ').replace(tzinfo=timezone.utc).astimezone()
        end = datetime.fromtimestamp(item['end']).strftime('%m/%d %T') if item.get('end') else '未知'
        label=item.get('experiment','')
        ref=label[6:14] if label.startswith('panel-') else ''
        key = 'sdt' if item['state'] in ACTIVE else 'sd'
        lines.append(f"[{key}{idx}] {start:%m/%d %T} → {end}　{STATES.get(item['state'],'未知')}　"
                     f"{item.get('frames') or 0}／{item.get('gaps') or 0}　{ref}")
    if not rows:
        return 'sbRIO 的 SD 卡上還沒有錄製。'
    lines.append('sd1 取回第 1 筆　sdt1 結束第 1 筆錄製並取回（不停止馬達）')
    if len(rows)>6:
        lines.append(f'第 {offset//6+1} / {(len(rows)+5)//6} 頁　sd+ 下一頁　sd- 上一頁')
    return '\n'.join(lines)


def extract(stream, dest):
    with tarfile.open(fileobj=stream,mode='r|') as raw:
        for entry in raw:
            name = entry.name.removeprefix('./')
            if entry.isdir() and entry.name=='.':
                continue
            if not (entry.isfile() and re.fullmatch(r'(?:[0-9]{8}\.(?:bin|part)|status\.(?:json|part)|stop)',name)
                    and 0<=entry.size<=512*688+1024):
                raise ValueError('底層資料包格式錯誤')
            with (dest/name).open('xb') as out:
                shutil.copyfileobj(raw.extractfile(entry),out)


def fetch(ip,name,directory):
    from .experiment import transfer
    dest = Path(directory)
    dest.mkdir(parents=True,exist_ok=True)
    # The SD card is much larger than available Orin storage. Allow for
    # the archive, extracted blocks and expanded CSV without filling root.
    size=int(remote(ip,f'du -sk {ROOT}/{checked(name)}').split()[0])*1024
    if size<0 or shutil.disk_usage(dest).free < (2<<30)+size*6:
        raise RuntimeError('Orin 可用空間不足，原檔保留在 sbRIO 的 SD 卡。')
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        temp = Path(tmp)
        with tempfile.TemporaryFile(dir=tmp) as stream:
            remote(ip,f'tar -C {ROOT}/{checked(name)} -cf - .',stream)
            stream.seek(0)
            extract(stream,temp)
        try:
            proc = subprocess.run(['/usr/bin/python3',str(workspace()/'tools/runaway/sbrio_recorder.py'),
                                   'recover',tmp,str(temp/'driver.csv'),'--windows'],
                                  capture_output=True,text=True,timeout=300)
        except (OSError,subprocess.TimeoutExpired) as exc:
            # Keep the fetched binary blocks even if local indexing failed.
            proc = subprocess.CompletedProcess([],1,'',str(exc))
        (temp/'report.txt').write_text(name+'\n'+proc.stdout+proc.stderr)
        complete = not proc.returncode and COMPLETE in proc.stdout
        folder = dest/'sbrio'
        if folder.exists():
            folder = dest/('sbrio-'+Path(tmp).name)
        os.rename(tmp,folder)
    result = '底層資料已核對' if complete else '底層資料不完整，請看 report.txt'
    stats = re.search(r'frames (\d+) damaged (\d+) sequence gaps (\d+) clean close (True|False)',proc.stdout)
    if stats:
        result+=f'　{stats[1]} 筆，異常區塊 {stats[2]}，缺號 {stats[3]}'
    events = re.search(r'direction events (\d+)',proc.stdout)
    if events:
        result+=f'　方向事件 {events[1]} 筆（含正常換向）'
        checks = re.search(r'事件比對 一致 (\d+) 不符 (\d+) 無法判定 (\d+)',proc.stdout)
        if checks and int(events[1]):
            result+=f'\n命令與暫存器　一致 {checks[1]}　不符 {checks[2]}　無法判定 {checks[3]}'
            result+='\n詳見 direction_check.csv。暫存器無法證明實際軸向。'
        elif int(events[1]) and '無 Orin 傳送紀錄' in proc.stdout:
            result+='　缺少 Orin 傳送紀錄'
    if 'transport index unavailable' in proc.stderr:
        result+='　傳送紀錄未配對'
    return result+'\n'+transfer(dest,directory=True)


COMPLETE = 'damaged 0 sequence gaps 0 clean close True'


def paired_folder(root,name):
    """The Orin recording that was started together with this sbRIO trace, if it is still here."""
    for meta in Path(root).glob('*/driver-run.json'):
        try:
            if json.loads(meta.read_text()).get('run')==name:
                return meta.parent
        except (OSError,ValueError,AttributeError):
            continue
    return None


def fetch_to(ip,name,root,folder=None):
    """Put the trace beside its Orin recording so every later check can find it."""
    from .experiment import transfer
    folder = folder or paired_folder(root,name)
    if folder is None:
        return '找不到同場的 Orin 錄製，單獨存放。\n'+fetch(ip,name,Path(root)/'driver-recovery'/name)
    report = folder/'sbrio'/'report.txt'
    if report.is_file() and COMPLETE in report.read_text(errors='replace'):
        return '這場的底層資料先前已完整取回。\n'+transfer(folder,directory=True)
    return '已接回原場次 '+folder.name+'\n'+fetch(ip,name,folder)


def fetch_for_run(ip,folder):
    """Fetch one known recording's trace. A trace still being written is left alone."""
    folder = Path(folder)
    try:
        name = checked(json.loads((folder/'driver-run.json').read_text())['run'])
    except (OSError,ValueError,KeyError,TypeError) as exc:
        raise ValueError('這場只錄了 Orin，沒有對應的 sbRIO 資料。') from exc
    item = next((row for row in catalog(ip) if row['run']==name),None)
    if item is None:
        raise ValueError('sbRIO 的 SD 卡上找不到這場 '+name+'。')
    if item['state'] in ACTIVE:
        raise ValueError('sbRIO 仍在錄這場。先結束錄製，或在資料頁按 sd 用 sdt 關檔取回。')
    return fetch_to(ip,name,folder.parent,folder)


def saved_ip():
    from .sbrio_discovery import Discovery
    return Discovery(Path.home()/'.local/state/rinbo_control').saved(network())


class Browser:
    def __init__(self):
        self.rows = []
        self.offset = 0

    def run(self,ip,choice,folder):
        if choice=='sd':
            self.rows = []
            self.offset = 0
            self.rows = catalog(ip)
        elif choice in ('sd+','sd-'):
            self.offset = max(0,min(self.offset+(6 if choice=='sd+' else -6),max(0,(len(self.rows)-1)//6*6)))
        else:
            index = self.offset+int(choice[-1])-1
            if index>=len(self.rows):
                raise ValueError('先按 sd 查詢，再依畫面編號選擇。')
            item = self.rows[index]
            name = item['run']
            if item['state'] in ACTIVE:
                if not choice.startswith('sdt'):
                    raise ValueError('仍在錄製。若要關檔並取回，請輸入 sdt 加編號。')
                stop(ip,name)
                item['state']='closed'
            elif choice.startswith('sdt'):
                raise ValueError('已結束，請用 sd 加編號取回。')
            return fetch_to(ip,name,folder)
        return listing(self.rows,self.offset)


def standalone():
    """Recover SD data even with the control service and Bridge stopped."""
    ip = saved_ip()
    browser = Browser()
    choice = 'sd'
    while choice:
        if re.fullmatch(r'sd(?:[+-]|t?[1-6])?',choice):
            print(browser.run(ip,choice,Path.home()/'rinbo_logs'))
        choice = input('sd 更新清單，輸入畫面代號取回，Enter 離開　').strip().lower()
        if choice in ('q','b'):
            return

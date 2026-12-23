"""Read-only sbRIO dashboard stream. Recording taps the same received samples."""
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import select
import shlex
import subprocess
import tempfile
import threading
import time
import uuid

from .sbrio_discovery import PUBLIC_KEY
from .ssh_auth import automatic_auth, password_path

LEGS = ('L1','L2','L3','R1','R2','R3')
CURRENT_LEGS = ('—', '—', 'L1*', 'R1', 'L2', 'R2', 'R3', 'L3*')
CURRENT_NOTE = '＊ L1、L3 實體腳位待目視。I1 用途、整機總電流未確認。'
MOTOR = ('pos','servo_encoder','servo_target','tc','hall','enable','direction','input','state','reset',
         'requested_dir','fast_dir','dir_age_ms','enc_delta','dir_changes','dir_misses','dir_errors')
MOTOR += ('requested_input','fast_input','input_misses','live_changes','last_switch_seq','before_input','after_input')
CHANNEL = ('voltage','current','voltage_factor','voltage_offset','current_factor','current_offset','factor','offset','adc_i','adc_v')
RAILS = ('digital','signal','power')
STATUS = ('protocol','pid','instance','updates','age_ms','read_status','manual','cm','stop',
          'driver_seq','power_seq','adc_status')
READER = """import socket, json, time, os, stat
checked=None
while True:
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
            s.settimeout(2)
            s.connect('/tmp/rslip-fpga-dashboard.sock')
            s.sendall(b'READ\\n')
            with s.makefile('rb') as reader:
                line = reader.readline(65537)
            if len(line)>65536 or not line.endswith(b'\\n'):
                raise ValueError('invalid FPGA frame length')
            packet=json.loads(line.decode('utf-8'))
            pid=int(packet['pid'])
            identity=(pid,packet.get('instance'))
            if identity!=checked:
                session=False
                try:
                    proc='/proc/'+str(pid)
                    log=os.readlink(proc+'/fd/1')
                    if os.path.basename(os.readlink(proc+'/exe'))=='fpga_driver' and stat.S_ISREG(os.stat(log).st_mode):
                        with open(log,'rb') as f:
                            if b'Session opened (Success)' in f.read(131072): session=True
                except (OSError,ValueError): pass
                print(json.dumps({'dashboard_session':session}),flush=True)
                checked=identity
            print(line.decode('utf-8').rstrip(), flush=True)
    except Exception as e:
        print(json.dumps({'read_error':str(e)}), flush=True)
    time.sleep(.2)
"""


def stream(ip, directory):
    credential = next((i for i in (ip,'192.168.30.254','192.168.0.100','192.168.30.4')
                       if password_path(i).exists()),ip)
    opts, env = automatic_auth(credential, directory)
    hosts = Path(directory)/'known_hosts'
    hosts.write_text(f'{ip} {PUBLIC_KEY}\n')
    cmd=['ssh','-F','/dev/null','-T','-o','HostKeyAlgorithms=ssh-ed25519','-o','StrictHostKeyChecking=yes',
         '-o','GlobalKnownHostsFile=/dev/null','-o',f'UserKnownHostsFile={hosts}','-o','ConnectTimeout=3',
         '-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2',*(opts or ['-o','BatchMode=yes']),
         'admin@'+ip,shlex.join(['python3','-u','-c',READER])]
    return subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=env)


def flatten(frame):
    row={key:frame.get(key) for key in STATUS}
    for group, names, fields in [('motors',LEGS,MOTOR),('channels',range(8),CHANNEL)]:
        items={v['id']:v for v in frame.get(group,())}
        if set(items)!=set(range(len(names))) or len(frame[group])!=len(names):
            raise ValueError('不完整的 '+group)
        for i,label in enumerate(names):
            row.update({f'{label}_{key}':items[i].get(key) for key in fields})
    for group in ('power_requested','power_register'):
        values=frame.get(group) or {}
        if isinstance(values,list): values=dict(zip(RAILS,values))
        row.update({group+'_'+name:values.get(name) for name in RAILS})
    return row


def fresh(f):
    return (f.get('protocol')==3 and f.get('read_status',-1)>=0 and
            (f.get('adc_status') is None or f['adc_status']>=0) and
            f.get('updates',0)>0 and 0<=f.get('age_ms',2000)<2000)


class Dashboard:
    def __init__(self, resolve, folder, demo=False):
        self.resolve,self.folder,self.demo=resolve,Path(folder),demo
        self.lock=threading.RLock()
        self.closed=threading.Event()
        self.thread=None
        self.last={}
        self.seen=0.
        self.utc=self.error=''
        self.session='未讀取'
        self.files=None
        self.rows=0
        self.paths=()

    def sample(self, line):
        utc=datetime.now(timezone.utc).isoformat()
        frame=None
        row={}
        try:
            frame=json.loads(line)
            if isinstance(frame,dict) and 'dashboard_session' in frame:
                with self.lock:
                    self.session = ('本次 driver 已確認 Session opened (Success)'
                                    if frame['dashboard_session'] is True else '未取得本次程序的開啟紀錄')
                return
            if not isinstance(frame,dict) or 'read_error' in frame:
                raise ValueError(str(frame))
            row=flatten(frame)
            if frame.get('protocol')!=3:
                raise ValueError('FPGA protocol 不符')
            error='' if fresh(frame) else 'stale'
        except (TypeError,KeyError,ValueError,AttributeError) as exc:
            error=str(exc)
        with self.lock:
            self.error=error
            if row and not error:
                self.last,self.seen,self.utc=row,time.monotonic(),utc
            if self.files:
                try:
                    csvfile,rawfile,writer=self.files
                    writer.writerow(dict(row,received_utc=utc,error=error))
                    rawfile.write(json.dumps(dict(received_utc=utc,raw=frame,wire=line,error=error),ensure_ascii=False)+'\n')
                    self.rows+=1
                except OSError as exc:
                    self.end()
                    self.error='FPGA 寫檔失敗：'+str(exc)

    def start(self):
        if self.thread is None:
            self.thread=threading.Thread(target=self.run,daemon=True)
            self.thread.start()

    def run(self):
        with tempfile.TemporaryDirectory() as directory:
            while not self.closed.is_set():
                proc=None
                try:
                    if self.demo:
                        f=dict(protocol=3,updates=1,read_status=0,age_ms=0,
                               motors=[dict(id=i,pos=i,servo_encoder=100+i) for i in range(6)],
                               channels=[dict(id=i,voltage=24,current=0) for i in range(8)])
                        self.sample(json.dumps(f))
                        self.closed.wait(.2)
                        continue
                    proc=stream(self.resolve(),directory)
                    greeting=True
                    while not self.closed.is_set():
                        if not select.select([proc.stdout],[],[],.3)[0]: continue
                        line=proc.stdout.readline(65537)
                        if not line: raise ValueError('SSH 串流已中斷')
                        text=line.decode(errors='replace').rstrip()
                        # SSH merges the NI login banner with stdout. Never hide
                        # malformed packets once the stream has started.
                        if greeting and text in ('','NI Linux Real-Time (run mode)',
                                                 'Log in with your NI-Auth credentials.'):
                            continue
                        greeting=False
                        self.sample(text)
                except (RuntimeError,OSError,ValueError,KeyError) as exc:
                    self.sample(json.dumps(dict(read_error=str(exc))))
                finally:
                    if proc:
                        proc.terminate()
                        try: proc.wait(2)
                        except subprocess.TimeoutExpired: proc.kill(); proc.wait()
                        proc.stdout.close()
                self.closed.wait(1)

    def begin(self):
        with self.lock:
            if not self.files:
                folder=self.folder/('fpga-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
                folder.mkdir(parents=True)
                self.paths=(folder/'fpga.csv',folder/'fpga.jsonl')
                a=self.paths[0].open('x',newline='')
                try: b=self.paths[1].open('x')
                except OSError: a.close(); raise
                fields=['received_utc','error',*STATUS,*(f'{k}_{v}' for k in LEGS for v in MOTOR),
                        *(f'{k}_{v}' for k in range(8) for v in CHANNEL),
                        *(f'{k}_{v}' for k in ('power_requested','power_register') for v in RAILS)]
                writer=csv.DictWriter(a,fields)
                self.files=a,b,writer
                self.rows=0
                writer.writeheader()
        self.start()
        return str(self.paths[0].parent)

    def end(self):
        with self.lock:
            if self.files:
                a,b,_=self.files
                self.files=None
                try: a.close()
                finally: b.close()
            from .experiment import transfer
            return (f'{self.rows} 筆　'+'　'.join(map(str,self.paths))+'\n'+transfer(self.paths[0].parent,True)
                    if self.paths else '尚無 FPGA 錄製')

    def directions(self):
        with self.lock:
            row = self.last
            if not row or self.error or time.monotonic()-self.seen > .65 or not fresh(row):
                return ['方向　等待最新 FPGA 回讀']
            if all(row.get(leg+'_requested_dir') is None for leg in LEGS):
                return ['方向　此 Driver 未提供快速讀回']
            if any(row.get(group+'_'+rail)!=1 for group in ('power_requested','power_register')
                   for rail in ('digital','signal')):
                return ['方向　感測供電未確認']
            cells, different, opposite = [], [], []
            signs = {1:'+', 0:'−'}
            for leg in LEGS:
                req,reg,delta,age = (row.get(leg+'_'+k) for k in
                                     ('requested_dir','fast_dir','enc_delta','dir_age_ms'))
                if req not in signs:
                    cell = '不比較'
                elif not isinstance(age,(int,float)) or not 0<=age<250:
                    cell = '過期'
                else:
                    motion = '?' if not isinstance(delta,(int,float)) else signs[delta>0] if delta else '0'
                    cell = '/'.join((signs[req],signs.get(reg,'?'),motion))
                    if reg in signs and req!=reg:
                        different.append(leg)
                    if motion in signs.values() and motion!=signs[req]:
                        opposite.append(leg)
                cells.append(leg+' '+cell)
            lines = ['要求／暫存器／編碼器　+ 增　− 減　0 靜止　? 未知',
                     '   '.join(cells[:3]), '   '.join(cells[3:])]
            if different:
                lines.append('暫存器與要求不同　'+' '.join(different))
            # Preserve very short disagreements across the slower UI refresh.
            affected = [leg for leg in LEGS if any(isinstance(v,int) and v>0 for v in
                        (row.get(leg+'_dir_misses'),row.get(leg+'_dir_errors')))]
            if affected:
                lines.append('本次通訊曾讀回不同或失敗　'+' '.join(affected))
            mismatches = [f"{leg} {row[leg+'_input_misses']} 筆" for leg in LEGS
                          if (row.get(leg+'_input_misses') or 0)>0]
            if mismatches:
                lines.append('輸出大小與暫存器不同　'+'  '.join(mismatches))
            edges = [f"{leg} {row[leg+'_before_input']}→{row[leg+'_after_input']}"
                     for leg in LEGS if (row.get(leg+'_live_changes') or 0)>0]
            if edges:
                lines.append('各腳最近一次非零換向前後的命令值')
                lines.extend('   '.join(edges[i:i+3]) for i in range(0,len(edges),3))
            if opposite:
                lines.append('回讀與出力相反　'+' '.join(opposite)+'（煞車也可能出現）')
            return lines

    def report(self, page='raw'):
        with self.lock:
            row=self.last
            state='即時' if row and not self.error and time.monotonic()-self.seen<2 else '過期／無資料'
            if page != 'power' and row and not all(
                    row.get(group+'_'+rail) == 1 for group in ('power_requested','power_register')
                    for rail in ('digital','signal')):
                state += '　感測供電未確認，原始值僅供診斷'
            if page != 'raw':
                from .wiring import POSITIONS
                lines = ['六腳位置' if page == 'legs' else '電源讀值',
                         'FPGA　'+state+'　'+('最後收到 '+self.utc if self.utc else '尚無有效樣本')]
                if self.error:
                    if 'No such file' in self.error or 'Connection refused' in self.error:
                        lines.append('FPGA driver 目前未提供讀值。可返回整機頁檢查通訊。')
                    else:
                        lines.append('回讀暫停，按 3 查看原始原因。')
                if page == 'legs':
                    lines += ['', '腳位        主腳位置    側擺位置    側擺目標']
                    for leg in LEGS:
                        vals = [row.get(f'{leg}_{key}') for key in ('pos','servo_encoder','servo_target')]
                        lines.append(f'{POSITIONS[leg]} {leg}  '+''.join(f'{str(v) if v is not None else "—":>12}' for v in vals))
                    lines.append('位置單位為 encoder 原始刻度。')
                    lines.extend(self.directions())
                else:
                    lines += ['', '通道       電壓 (V)       電流 (A)   主腳    原始電壓 / 電流']
                    for i in range(8):
                        vals = [row.get(f'{i}_{key}') for key in ('voltage','current')]
                        numbers = [f'{v:.3f}' if isinstance(v,(int,float)) else '—' for v in vals]
                        raw = [row.get(f'{i}_adc_{k}') for k in ('v','i')]
                        pair = ' / '.join(str(n) if n is not None else '—' for n in raw)
                        lines.append(f'CH{i}  {numbers[0]:>13} {numbers[1]:>14}   {CURRENT_LEGS[i]:<4}    {pair}')
                    lines += [CURRENT_NOTE, 'V7 是參考電壓，I7 對應 L3。升壓後的馬達供電需另測。']
                if self.files:
                    lines.append(f'FPGA 錄製中　{self.rows} 筆')
                return '\n'.join(lines)
            header=f'FPGA 暫存器　{state}　{self.utc}\n{self.error}'
            lines=[header,'FPGA session　'+self.session,'腳　　主 encoder　 ABAD encoder　 ABAD 目標　 Hall　使能　方向　輸入　狀態　重設　tc']
            for leg in LEGS:
                lines.append(leg+'　'+'　'.join(str(row.get(leg+'_'+k,'—')) for k in ('pos','servo_encoder','servo_target','hall','enable','direction','input','state','reset','tc')))
            lines+=['Encoder 單位為原始刻度','通道　V　A　V比例　V偏移　A比例　A偏移　共用比例　共用偏移']
            for i in range(8):
                lines.append(str(i)+'　'+'　'.join(str(row.get(f'{i}_{k}','—')) for k in CHANNEL))
            lines.append('電流　'+'　'.join(f'I{i} {leg}' for i,leg in enumerate(CURRENT_LEGS) if leg != '—'))
            lines.append(CURRENT_NOTE)
            lines.extend(g+'　'+'　'.join(f'{n}={row.get(g+"_"+n,"—")}' for n in RAILS) for g in ('power_requested','power_register'))
            lines.append('　'.join(f'{k}={row.get(k,"—")}' for k in STATUS))
            if self.files: lines.append(f'FPGA 錄製中　{self.rows} 筆　{self.paths[0].parent}')
            return '\n'.join(lines)

    def close(self):
        self.closed.set()
        if self.thread: self.thread.join(4)
        self.end()


def watch(view,runtime,draw,ask):
    import os,sys
    from .terminal import stop_keys
    view.start()
    note=''
    page='legs'
    keys={'e':'EmergencyStop','x':'Stop','s':'StopMotion'}
    with stop_keys:
        while True:
            draw(view.report(page)+'\n\n[1] 六腳位置　[2] 電壓電流　[3] 完整暫存器\n'
                 '[r] 錄 FPGA　[t] 關檔與下載　[b] 返回\n[e] 急停　[x] 關電　[s] 停步\n'+note)
            if sys.stdin.isatty():
                fd=sys.stdin.fileno()
                if not select.select([fd],[],[],.3)[0]: continue
                key=os.read(fd,1).decode(errors='ignore').lower()
            else: key=ask('選項，Enter 返回')
            if key in ('b',''): return
            if key in ('1','2','3'):
                page={'1':'legs','2':'power','3':'raw'}[key]
                note=''
            elif key=='r': note=view.begin()
            elif key=='t': note=view.end()
            elif key in keys: runtime.run_action(keys[key],wait=False,cancellable=False)

#!/usr/bin/env python3
"""Linux/Python 3.5+. Passive observer only. No Core, ROS or NI libraries."""
import argparse
import csv
import datetime
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
import zlib
from pathlib import Path

LEGS='l1 l2 l3 r1 r2 r3'.split()
KEYS=('session start_ns wall_ns acq_ns end_ns rx_ns valid_ns last_write_ns bridge request_wall_ns '
      'seq command request latch accepted duplicate rejected skipped overflow updated driver power').split()
for key in 'enc ep_status hall_status tick_status write_status tick received'.split():
    KEYS.extend(key+'_'+leg for leg in LEGS)
for key in ['v','i']:
    KEYS.extend(key+'_'+str(i) for i in range(8))
for key in ['pwm','enable','direction','reset','hall']:
    KEYS.extend(key+'_'+leg for leg in LEGS)
KEYS.extend(['send_failures','packets','packet_ns'])
KEYS.extend(['adc_'+str(i) for i in range(16)]+['digital_req','signal_req','power_req','valid_motor','out_of_order'])
KEYS.extend(['register_ns','register_status'])
for key in ['input','enabled','dir']:
    KEYS.extend('reg_'+key+'_'+leg for leg in LEGS)
KEYS.extend(['reg_digital','reg_signal','reg_power','reg_stop'])
FRAME=struct.Struct('<10Q10I2i30i6I22f6H24BI2Q16H4BIQi6H16B')
HEADER=struct.Struct('<4sIIQQIII')
assert FRAME.size==496 and len(KEYS)==len(FRAME.unpack(bytes(496)))
ADDRESS='\0rslip.trace.v1'
ROOT=Path(os.environ.get('RSLIP_TRACE_ROOT','/media/mmcblk0p1/rslip-traces'))
HALT=False

def halt(*args):
    global HALT
    HALT=True

def durable(path,body):
    tmp=path.with_suffix('.part')
    with tmp.open('wb') as f:
        f.write(body)
        f.flush()
        os.fsync(f.fileno())
    os.replace(str(tmp),str(path))
    fd=os.open(str(path.parent),os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)

def frame(data):
    return dict(zip(KEYS,FRAME.unpack(data)))

def encode(index,data):
    first=frame(data[:496])
    last=frame(data[-496:])
    return HEADER.pack(b'RSL1',index,len(data)//496,first['start_ns'],last['start_ns'],
                       first['seq'],last['seq'],zlib.crc32(data))+data

def decode(path):
    data=path.read_bytes()
    payload=data[HEADER.size:]
    if not payload or len(payload)%496 or data!=encode(int(path.stem),payload):
        raise ValueError('length/header/CRC')
    for i in range(0,len(payload),496):
        yield frame(payload[i:i+496])

def runs():
    return sorted([p for p in ROOT.glob('run-*') if p.is_dir()],key=lambda x:x.stat().st_mtime)

def read_status(run):
    path=run/'status.json'
    return json.loads(path.read_text()) if path.exists() else {'state':'incomplete'}

def record(label):
    if 'RSLIP_TRACE_ROOT' not in os.environ and not os.path.ismount(str(ROOT.parent)):
        raise RuntimeError('SD not mounted; refusing to fill root')
    signal.signal(signal.SIGTERM,halt)
    signal.signal(signal.SIGINT,halt)
    sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    sock.bind(ADDRESS)
    sock.settimeout(.05)
    sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1024*1024)
    name=datetime.datetime.utcnow().strftime('run-%Y%m%dT%H%M%S%fZ')
    run=ROOT/name
    run.mkdir(parents=True)
    status=dict(state='listening',experiment=label,boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                run=name,chunks=0,frames=0,gaps=0,bad=0)
    began=time.monotonic()
    cpu_start=time.process_time()
    def commit():
        status['cpu_percent']=round(100*(time.process_time()-cpu_start)/max(.001,time.monotonic()-began),2)
        status['heartbeat']=time.monotonic()
        durable(run/'status.json',json.dumps(status,sort_keys=True).encode())
    commit()
    print(name,flush=True)
    prev=None
    chunk=bytearray()
    deadline=time.monotonic()+.2
    try:
        while True:
            try:
                data=sock.recv(497)
                if len(data)!=496:
                    status['bad']+=1
                else:
                    chunk.extend(data)
                    current=frame(data)
                    if prev and current['session']==prev['session']:
                        status['gaps']+=(current['seq']-prev['seq']-1)&0xffffffff
                    prev=current
            except socket.timeout:
                pass
            stop=HALT or (run/'stop').exists()
            if stop or time.monotonic()>=deadline or len(chunk)>=496*512:
                if chunk:
                    if shutil.disk_usage(str(ROOT)).free < 128*1024*1024:
                        raise IOError('less than 128 MiB free')
                    i=status['chunks']
                    durable(run/('%08d.bin'%i),encode(i,bytes(chunk)))
                    status['chunks']+=1
                    status['frames']+=len(chunk)//496
                    chunk.clear()
                    status.update(last=prev,state='recording')
                elif prev:
                    status['state']='driver stream silent'
                if stop:
                    status['state']='closed'
                commit()
                if stop:
                    break
                deadline=time.monotonic()+(.2 if prev else 1)
    except Exception as e:
        status.update(state='error',error=str(e))
        commit()
        raise
    finally:
        sock.close()

def convert(run,dest=None,recover=False):
    n=bad=lost=0
    files=sorted(list(run.glob('*.bin'))+[p for p in run.glob('*.part') if p.stem.isdigit()])
    prev=None
    output=open(dest,'x',newline='') if dest else None
    if output:
        writer=csv.writer(output)
        writer.writerow(KEYS+['dt_ns','exec_ns','command_age_ns','packet_age_ns','acq_to_end_ns']+
                        ['delta_'+leg for leg in LEGS])
    expected=0
    try:
        for path in files:
            if path.stem!='%08d'%expected or path.suffix!='.bin':
                bad+=1
                print('missing or uncommitted chunk',expected,path.name,file=sys.stderr)
            try:
                rows=list(decode(path))
            except (ValueError,struct.error) as exc:
                print('corrupt',path,exc,file=sys.stderr)
                bad+=1
                continue
            if int(path.stem)<expected:
                bad+=1
                continue
            expected=int(path.stem)+1
            for r in rows:
                if prev and prev['session']!=r['session']:
                    prev=None
                step=((r['seq']-prev['seq'])&0xffffffff) if prev else 1
                lost+=step-1 if step else 0
                if not step or (prev and r['start_ns']<=prev['start_ns']):
                    bad+=1
                if output:
                    derived=[r['start_ns']-prev['start_ns'] if prev else '',r['end_ns']-r['start_ns'],
                             r['end_ns']-r['rx_ns'] if r['rx_ns'] else '',
                             r['end_ns']-r['packet_ns'] if r['packet_ns'] else '',r['end_ns']-r['acq_ns']]
                    for leg in LEGS:
                        key='enc_'+leg
                        valid='ep_status_'+leg
                        derived.append(r[key]-prev[key] if prev and step==1 and
                                       min(r[valid],prev[valid])>=0 else '')
                    if not r['register_ns']:
                        for k in KEYS:
                            if k.startswith('reg_') or k=='register_status':
                                r[k]=''
                    writer.writerow([r[k] for k in KEYS]+derived)
                prev=r
                n+=1
    finally:
        if output:
            output.close()
    try:
        meta=read_status(run)
    except (ValueError,IOError):
        meta={}
    closed=meta.get('state')=='closed' and meta.get('frames')==n and meta.get('chunks')==expected
    print('frames',n,'damaged',bad,'sequence gaps',lost,'clean close',closed)
    return bool(n and (recover or (closed and not bad and not lost and not meta.get('bad'))))

def show(run):
    s=read_status(run)
    last=s.get('last',{})
    state=s.get('state')
    if state not in ('closed','error') and (s.get('boot')!=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            or time.monotonic()-s.get('heartbeat',0)>3):
        state='interrupted / stale status'
    print(run.name,s.get('experiment'),state,s.get('error',''),'frames',s.get('frames'),'gaps',s.get('gaps'),
          'encoder L1..R3',[last.get('enc_'+l) if last.get('ep_status_'+l,-1)>=0 else None for l in LEGS],
          'writer CPU %',s.get('cpu_percent'), 'packets',last.get('packets'),
          'packet age ms',round((last['end_ns']-last['packet_ns'])/1e6,2) if last.get('packet_ns') else '-',
          'command age ms',round((last['end_ns']-last['rx_ns'])/1e6,2) if last.get('rx_ns') else '-',
          'accepted/duplicate/rejected/ring drops',[last.get(k) for k in ['accepted','duplicate','rejected','overflow']],flush=True)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('action',choices='start record stop status list monitor latest verify recover export'.split())
    ap.add_argument('run',nargs='?',help='run directory, or experiment label for start/record')
    ap.add_argument('dest',nargs='?')
    a=ap.parse_args()
    if a.action=='record':
        return record(a.run or '')
    if a.action=='start':
        with open(os.devnull,'rb') as inp:
            p=subprocess.Popen([sys.executable,os.path.abspath(__file__),'record',a.run or ''],
                               start_new_session=True,stdin=inp,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        line=p.stdout.readline().decode().strip()
        if not line.startswith('run-'):
            raise SystemExit(line+' '+p.stdout.read().decode())
        print(ROOT/line)
        return
    if a.action=='list':
        for run in reversed(runs()):
            show(run)
        return
    if not a.run and not runs():
        raise SystemExit('no local recordings')
    run=Path(a.run) if a.run else runs()[-1]
    if not run.is_dir():
        raise SystemExit('missing run directory')
    if a.action in ('export','recover','verify'):
        dest=None if a.action=='verify' else (a.dest or run.name+'.csv')
        if not convert(run,dest,a.action=='recover'):
            raise SystemExit('incomplete; preserve original, use recover with a new output name')
    elif a.action=='stop':
        if read_status(run).get('state')!='closed':
            (run/'stop').touch()
            for _ in range(100):
                if read_status(run).get('state') in ('closed','error'):
                    break
                time.sleep(.05)
        show(run)
        if read_status(run).get('state')!='closed':
            raise SystemExit('close not confirmed')
    elif a.action=='latest':
        print(run)
    else:
        while True:
            show(run)
            if a.action!='monitor' or read_status(run).get('state') in ('closed','error'):
                break
            time.sleep(.25)

if __name__=='__main__':
    main()

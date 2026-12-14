#!/usr/bin/env python3
"""Linux/Python 3.5+. Passive observer only. No Core, ROS or NI libraries."""
import argparse
import csv
import datetime
import json
import os
import re
import select
import errno
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
import zlib
from glob import glob
from os.path import basename, dirname, join, splitext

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
FORMAT='<10Q10I2i30i6I22f6H24BI2Q16H4BIQi6H16B'
FRAME=struct.Struct(FORMAT)
HEADER=struct.Struct('<4sIIQQIII')
assert FRAME.size==496 and len(KEYS)==len(FRAME.unpack(bytes(496)))
OLD_FRAME=FRAME
OLD_KEYS=KEYS[:]
for key in 'dir_write_ns pwm_write_ns fast_read_ns fast_status fast_input fast_dir dir_changed'.split():
    KEYS.extend(key+'_'+leg for leg in LEGS)
FRAME=struct.Struct(FORMAT+'18Q6i6H12B')
assert FRAME.size==688 and len(KEYS)==len(FRAME.unpack(bytes(688)))
FORMATS={b'RSL1':OLD_FRAME,b'RSL2':FRAME}
ADDRESS='\0rslip.trace.v1'
ROOT=os.environ.get('RSLIP_TRACE_ROOT','/media/mmcblk0p1/rslip-traces')
HALT=False

def halt(*args):
    global HALT
    HALT=True

def boot():
    with open('/proc/sys/kernel/random/boot_id') as f:
        return f.read().strip()

def touch_stop(run):
    with open(join(run,'stop'),'a'):
        pass

def durable(path,body):
    tmp=splitext(path)[0]+'.part'
    with open(tmp,'wb') as f:
        f.write(body)
        f.flush()
        os.fsync(f.fileno())
    os.replace(str(tmp),str(path))
    fd=os.open(dirname(path),os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)

def frame(data):
    if len(data)==OLD_FRAME.size:
        row=dict.fromkeys(KEYS,'')
        row.update(zip(OLD_KEYS,OLD_FRAME.unpack(data)))
        return row
    return dict(zip(KEYS,FRAME.unpack(data)))

def encode(index,data,fmt=FRAME):
    first=frame(data[:fmt.size])
    last=frame(data[-fmt.size:])
    return HEADER.pack(b'RSL1' if fmt==OLD_FRAME else b'RSL2',index,len(data)//fmt.size,first['start_ns'],last['start_ns'],
                       first['seq'],last['seq'],zlib.crc32(data))+data

def decode(path):
    with open(path,'rb') as f:
        data=f.read()
    payload=data[HEADER.size:]
    fmt=FORMATS.get(data[:4])
    if not fmt or not payload or len(payload)%fmt.size or data!=encode(int(splitext(basename(path))[0]),payload,fmt):
        raise ValueError('length/header/CRC')
    for i in range(0,len(payload),fmt.size):
        yield frame(payload[i:i+fmt.size])

def runs():
    return sorted([p for p in glob(join(ROOT,'run-*')) if re.fullmatch(r'run-[0-9]{8}T[0-9]{12}Z',basename(p)) and os.path.isdir(p) and not os.path.islink(p)])

def read_status(run):
    path=join(run,'status.json')
    try:
        with open(path) as f:
            data=json.load(f)
        if isinstance(data,dict):
            return data
    except (ValueError,IOError):
        pass
    return {'state':'incomplete'}

def summary(run):
    s=read_status(run)
    state=s.get('state')
    if state not in ('closed','error') and (s.get('boot')!=boot()
            or time.monotonic()-s.get('heartbeat',0)>3):
        state='interrupted'
    return dict(run=basename(run),state=state,frames=s.get('frames'),gaps=s.get('gaps'),
                experiment=s.get('experiment',''),reason=s.get('reason',''),end=s.get('wall'),error=s.get('error',''))


# Only panel recordings depend on a live owner. No connection to control I/O.
OWNER_TIMEOUT=10.0
SILENT_TIMEOUT=5.0

def record(label, linked=False):
    if 'RSLIP_TRACE_ROOT' not in os.environ and not os.path.ismount(dirname(ROOT)):
        raise RuntimeError('SD not mounted; refusing to fill root')
    signal.signal(signal.SIGTERM,halt)
    signal.signal(signal.SIGINT,halt)
    if linked:
        signal.signal(signal.SIGHUP,halt)
    sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    try:
        sock.bind(ADDRESS)
    except OSError as exc:
        sock.close()
        if exc.errno == errno.EADDRINUSE:
            raise SystemExit('trace address busy; previous recorder still owns the stream')
        raise
    sock.settimeout(.05)
    sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1024*1024)
    name=datetime.datetime.utcnow().strftime('run-%Y%m%dT%H%M%S%fZ')
    run=join(ROOT,name)
    os.makedirs(run)
    status=dict(state='listening',experiment=label,boot=boot(),
                run=name,chunks=0,frames=0,gaps=0,bad=0)
    began=time.monotonic()
    cpu_start=time.process_time()
    def commit():
        status['cpu_percent']=round(100*(time.process_time()-cpu_start)/max(.001,time.monotonic()-began),2)
        status['heartbeat']=time.monotonic()
        status['wall']=time.time()
        durable(join(run,'status.json'),json.dumps(status,sort_keys=True).encode())
    commit()
    if not linked:
        print(name,flush=True)
    owner_seen=last_frame=began
    announced=False
    prev=None
    fmt=None
    chunk=bytearray()
    deadline=time.monotonic()+.2
    try:
        while True:
            try:
                data=sock.recv(FRAME.size+1)
                if fmt is None:
                    fmt=next((v for v in FORMATS.values() if v.size==len(data)),None)
                if not fmt or len(data)!=fmt.size:
                    status['bad']+=1
                else:
                    chunk.extend(data)
                    current=frame(data)
                    if prev and current['session']==prev['session']:
                        step=(current['seq']-prev['seq'])&0xffffffff
                        if step==0 or step>=0x80000000:
                            status['bad']+=1
                        else:
                            status['gaps']+=step-1
                    prev=current
            except socket.timeout:
                pass
            stop=HALT or os.path.exists(join(run,'stop'))
            if stop or time.monotonic()>=deadline or (fmt and len(chunk)>=fmt.size*512):
                if chunk:
                    if shutil.disk_usage(str(ROOT)).free < 128*1024*1024:
                        raise IOError('less than 128 MiB free')
                    i=status['chunks']
                    durable(join(run,'%08d.bin'%i),encode(i,bytes(chunk),fmt))
                    status['chunks']+=1
                    status['frames']+=len(chunk)//fmt.size
                    chunk.clear()
                    status.update(last=prev,state='recording')
                elif prev:
                    status['state']='driver stream silent'
                now=time.monotonic()
                if status['state']=='recording':
                    last_frame=now
                if label.startswith('panel-') and prev and now-last_frame>=SILENT_TIMEOUT:
                    status['reason']='driver_silent'
                    stop=True
                if linked:
                    if select.select([0],[],[],0)[0]:
                        pulse=os.read(0,4096)
                        if not pulse or b'X' in pulse:
                            status['reason']='panel_stop' if pulse else 'owner_disconnected'
                            stop=True
                        else:
                            owner_seen=now
                    if now-owner_seen>=OWNER_TIMEOUT:
                        status['reason']='owner_timeout'
                        stop=True
                    if not prev and now-began>=3:
                        status['reason']='no_frames'
                        stop=True
                if not prev and label.startswith('panel-') and time.monotonic()-began>10:
                    raise RuntimeError('no driver stream')
                if stop:
                    # Release the abstract socket before advertising a closed run.
                    sock.close()
                    status['state']='closed'
                commit()
                if linked and (stop or (not announced and status['frames'])):
                    try:
                        print(json.dumps(summary(run)),flush=True)
                    except BrokenPipeError:
                        if not stop:
                            halt()
                    announced=True
                if stop:
                    break
                deadline=time.monotonic()+(.2 if prev else 1)
    except Exception as e:
        status.update(state='error',error=str(e))
        commit()
        raise
    finally:
        sock.close()

def convert(run,dest=None,recover=False,windows=None):
    n=bad=lost=0
    files=sorted(glob(join(run,'*.bin'))+[p for p in glob(join(run,'*.part')) if splitext(basename(p))[0].isdigit()])
    prev=None
    output=open(dest,'x',newline='') if dest else None
    if output:
        writer=csv.writer(output)
        writer.writerow(KEYS+['dt_ns','exec_ns','command_age_ns','packet_age_ns','acq_to_end_ns']+
                        ['delta_'+leg for leg in LEGS]+['command_lock'])
    expected=0
    try:
        for path in files:
            if splitext(basename(path))[0]!='%08d'%expected or splitext(path)[1]!='.bin':
                bad+=1
                print('missing or uncommitted chunk',expected,basename(path),file=sys.stderr)
            try:
                rows=list(decode(path))
            except (ValueError,struct.error) as exc:
                print('corrupt',path,exc,file=sys.stderr)
                bad+=1
                continue
            if int(splitext(basename(path))[0])<expected:
                bad+=1
                continue
            expected=int(splitext(basename(path))[0])+1
            for r in rows:
                if prev and prev['session']!=r['session']:
                    prev=None
                step=((r['seq']-prev['seq'])&0xffffffff) if prev else 1
                lost+=step-1 if 0<step<0x80000000 else 0
                if not step or step>=0x80000000 or (prev and r['start_ns']<=prev['start_ns']):
                    bad+=1
                if output:
                    derived=[r['start_ns']-prev['start_ns'] if prev else '',r['end_ns']-r['start_ns'],
                             r['end_ns']-r['rx_ns'] if r['rx_ns'] else '',
                             r['end_ns']-r['packet_ns'] if r['packet_ns'] else '',r['end_ns']-r['acq_ns']]
                    for leg in LEGS:
                        key='enc_'+leg
                        valid='ep_status_'+leg
                        derived.append(r[key]-prev[key] if prev and step==1 and
                                       all(row[k]==1 for row in (r,prev) for k in
                                           ('valid_motor','digital_req','signal_req')) and
                                       min(r[valid],prev[valid])>=0 else '')
                    if windows is not None:
                        windows.observe(r,prev,step,n+1,derived[-6:])
                    if not r['register_ns']:
                        for k in KEYS:
                            if k.startswith('reg_') or k=='register_status':
                                r[k]=''
                    lock={3:'deadline_expired',4:'stale_command'}.get(r['updated'],'')
                    writer.writerow([r[k] for k in KEYS]+derived+[lock])
                prev=r
                n+=1
    finally:
        if output:
            output.close()
    try:
        meta=read_status(run)
    except (ValueError,IOError):
        meta={}
    closed=meta.get('state')=='closed' and meta.get('frames')==n and meta.get('chunks')==expected and not meta.get('bad')
    print('frames',n,'damaged',bad,'sequence gaps',lost,'clean close',closed)
    return bool(n and (recover or (closed and not bad and not lost and not meta.get('bad'))))

def show(run):
    s=read_status(run)
    last=s.get('last',{})
    state=s.get('state')
    if state not in ('closed','error') and (s.get('boot')!=boot()
            or time.monotonic()-s.get('heartbeat',0)>3):
        state='interrupted / stale status'
    print(basename(run),s.get('experiment'),state,s.get('error',''),'frames',s.get('frames'),'gaps',s.get('gaps'),
          'encoder L1..R3',[last.get('enc_'+l) if last.get('ep_status_'+l,-1)>=0 else None for l in LEGS],
          'writer CPU %',s.get('cpu_percent'), 'packets',last.get('packets'),
          'packet age ms',round((last['end_ns']-last['packet_ns'])/1e6,2) if last.get('packet_ns') else '-',
          'command age ms',round((last['end_ns']-last['rx_ns'])/1e6,2) if last.get('rx_ns') else '-',
          'accepted/duplicate/rejected/ring drops',[last.get(k) for k in ['accepted','duplicate','rejected','overflow']],flush=True)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('action',choices='catalog follow arm record start stop status list monitor latest verify recover export'.split())
    ap.add_argument('run',nargs='?',help='run directory, or experiment label for start/record')
    ap.add_argument('dest',nargs='?')
    ap.add_argument('--windows',action='store_true',help='Orin only: index direction events alongside recovered CSV')
    a=ap.parse_args()
    if a.action=='follow':
        if not re.fullmatch('panel-[a-zA-Z0-9_-]{1,80}',a.run or ''):
            raise SystemExit('invalid panel label')
        return record(a.run,True)
    if a.action=='record':
        return record(a.run or '')
    if a.action=='catalog':
        if 'RSLIP_TRACE_ROOT' not in os.environ and not os.path.ismount(dirname(ROOT)):
            raise SystemExit('SD not mounted')
        print(json.dumps([summary(p) for p in reversed(runs()[-100:])]))
        return
    if a.action in ('start','arm'):
        with open(os.devnull,'rb') as inp:
            p=subprocess.Popen([sys.executable,os.path.abspath(__file__),'record',a.run or ''],
                               start_new_session=True,stdin=inp,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        line=p.stdout.readline().decode().strip()
        if not line.startswith('run-'):
            raise SystemExit(line+' '+p.stdout.read().decode())
        if a.action=='arm':
            for _ in range(60):
                meta=summary(join(ROOT,line))
                if meta['state']=='recording' and meta['frames']:
                    print(json.dumps(meta))
                    return
                if meta['state']=='error':
                    break
                time.sleep(.05)
            touch_stop(join(ROOT,line))
            raise SystemExit('no driver frames within 3s')
        print(join(ROOT,line))
        return
    if a.action=='list':
        for run in reversed(runs()):
            show(run)
        return
    if not a.run and not runs():
        raise SystemExit('no local recordings')
    run=a.run if a.run else runs()[-1]
    if not os.path.isdir(run):
        raise SystemExit('missing run directory')
    if a.action in ('export','recover','verify'):
        dest=None if a.action=='verify' else (a.dest or basename(run)+'.csv')
        if a.windows and a.action=='recover':
            from direction_windows import Windows,correlate
            with Windows(dirname(dest)) as windows:
                ok=convert(run,dest,True,windows)
            print('direction events',windows.count)
            if ok:
                try:
                    print(correlate(dirname(dest)))
                except (OSError,KeyError,csv.Error,ValueError) as error:
                    print('transport index unavailable',error,file=sys.stderr)
        else:
            ok=convert(run,dest,a.action=='recover')
        if not ok:
            raise SystemExit('incomplete; preserve original, use recover with a new output name')
    elif a.action=='stop':
        if read_status(run).get('state')!='closed':
            touch_stop(run)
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

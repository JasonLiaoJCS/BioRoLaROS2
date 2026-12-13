"""Offline paired release installer. Staged JSON contains absolute paths and digests.
Only replace a known old or new file. Never launch hardware or edit configuration.
Python 3.5+ including the NI runtime.
"""
import hashlib
import json
import os
import shutil
import sys
import tempfile

def digest(path):
    if os.path.islink(path):
        return 'link:'+os.readlink(path)
    if not os.path.exists(path):
        return None
    h=hashlib.sha256()
    with open(path,'rb') as f:
        for buf in iter(lambda:f.read(1024*1024),b''):
            h.update(buf)
    return h.hexdigest()

def install(target,source,value,mode):
    if value is None:
        os.unlink(target)
        return
    parent=os.path.dirname(target)
    if not os.path.isdir(parent):
        os.makedirs(parent)
    with tempfile.TemporaryDirectory(dir=parent) as work:
        new=os.path.join(work,'file')
        if value.startswith('link:'):
            os.symlink(value[5:],new)
        else:
            shutil.copyfile(source,new)
            os.chmod(new,mode)
            with open(new,'rb') as f:
                os.fsync(f.fileno())
        if digest(new)!=value:
            raise RuntimeError('staging mismatch '+target)
        os.replace(new,target)

def main():
    action=sys.argv[1]
    if action not in ('check','apply','undo','verify','restored'):
        raise SystemExit('check / apply / undo / verify / restored')
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'release.json')) as f:
        info=json.load(f)
    for filename,expected in info['guards'].items():
        if digest(filename)!=expected:
            raise SystemExit('guard mismatch '+filename)
    if action in ('apply','undo'):
        for name in os.listdir('/proc'):
            if not name.isdigit():
                continue
            try:
                proc=os.path.basename(os.readlink('/proc/'+name+'/exe')).split(' ')[0]
                with open('/proc/'+name+'/cmdline','rb') as f:
                    args=f.read().split(b'\0')
            except OSError:
                continue
            if proc in ('grpccore','fpga_driver','rinbo_data_recorder','rinbo_ros_bridge',
                        'rinbo_tripod','rinbo_standing','rinbo_cali','rinbo_manual','rinbo_policy') or any(
                    x in args for x in (b'rinbo_control.panel_server',b'rinbo_control.console')):
                raise SystemExit('busy '+name+' '+proc)
    rows=info['files']
    for row in rows:
        path=row['path']
        actual=digest(path)
        old,new=row['old'],row['new']
        if actual not in (old,new) or (action=='verify' and actual!=new) or (
                action in ('check','restored') and actual!=old):
            raise SystemExit('unexpected file '+path)
        if action in ('check','apply') and not new.startswith('link:') and digest(row['source'])!=new:
            raise SystemExit('bad candidate '+row['source'])
        if action in ('apply','undo') and old and not old.startswith('link:'):
            if actual==old and not os.path.exists(row['backup']):
                install(row['backup'],path,old,384)
            if digest(row['backup'])!=old:
                raise SystemExit('bad rollback copy '+path)
    if action in ('apply','undo'):
        for row in (rows if action=='apply' else reversed(rows)):
            field='old' if action=='undo' else 'new'
            path=row['path']
            actual=digest(path)
            if actual==row[field]:
                continue
            if actual!=row['new' if field=='old' else 'old']:
                raise SystemExit('file changed '+path)
            install(path,row['backup' if field=='old' else 'source'],row[field],row[field+'_mode'])
            if digest(path)!=row[field]:
                raise SystemExit('verify failed '+path)
        os.sync()
    print(action,len(rows),'files OK')

if __name__=='__main__':
    main()

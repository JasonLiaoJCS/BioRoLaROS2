#!/usr/bin/python3
"""Run the paired installer from a private release folder containing release.json."""
from pathlib import Path
import os
import sqlite3
import subprocess
import sys

HERE=Path(__file__).resolve().parent
HOME=Path.home()
SERVER='rinbo-panel.service'
NI='/home/admin/rslip-stage-20261213/final'
STATE=HOME/'.local/state/rinbo_control'
os.environ['PYTHONPATH']=str(HERE/'python')
sys.path.insert(0,os.environ['PYTHONPATH'])
from rinbo_control.driver_recording import remote
from rinbo_control.sbrio_discovery import Discovery,network


def system(*args):
    subprocess.run(['systemctl','--user',*args,SERVER],check=True)


def idle():
    with sqlite3.connect('file:'+str(STATE/'panel.sqlite3')+'?mode=ro',uri=True) as db:
        if db.execute("SELECT 1 FROM metadata WHERE key='target'").fetchone():
            raise SystemExit('面板仍持有控制端。請先由操作者正常停妥、關電並結束通訊。')
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            args=(proc/'cmdline').read_bytes().split(b'\0')
            exe=(proc/'exe').readlink().name
        except OSError:
            continue
        if b'rinbo_control.console' in args or exe in ('rinbo_ros_bridge','rinbo_data_recorder','rinbo_tripod',
                'rinbo_policy','rinbo_standing','rinbo_cali','rinbo_manual'):
            raise SystemExit('請先正常離開面板，確認控制及錄製已停止。')


def main():
    if len(sys.argv)!=2 or sys.argv[1] not in ('check','apply','verify','undo','restored'):
        raise SystemExit('check / apply / verify / undo / restored')
    if not (HERE/'release.json').is_file():
        raise SystemExit('請使用備份目錄內的 pair.py。')
    action=sys.argv[1]
    ip=Discovery(STATE).saved(network())
    def both(cmd):
        subprocess.run([sys.executable,str(HERE/'release.py'),cmd],check=True)
        print(remote(ip,"cd "+NI+" && python3 release.py "+cmd).strip(),flush=True)
    if action not in ('apply','undo'):
        both(action)
        return
    idle()
    print(remote(ip,"for p in /proc/[0-9]*/comm; do case $(cat $p 2>/dev/null) in grpccore|fpga_driver) exit 1;; esac; done; echo NI-idle"))
    was_active=subprocess.run(['systemctl','--user','is-active','--quiet',SERVER]).returncode==0
    system('stop')
    idle()
    # Leave the service stopped on any mismatch or interruption.
    both(action)
    both('verify' if action=='apply' else 'restored')
    if was_active:
        system('start')


if __name__=='__main__':
    main()

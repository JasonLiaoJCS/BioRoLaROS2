"""Read-only processing of native R3 traces and ESCON Studio exports."""
import csv
import io
import json
import sqlite3
import zipfile
from pathlib import Path
import pandas as pd
import numpy as np
from rinbo_control.main_encoder import COUNTS_PER_TURN
from rinbo_control.experiment import transfer


def escon(path):
    limit = 2_000_000
    if path.suffix.lower() == '.zip':
        with zipfile.ZipFile(path) as archive:
            files = [f for f in archive.infolist() if f.filename.lower().endswith('.csv')]
            if len(files) != 1 or files[0].file_size > limit:
                raise ValueError('請給單一 ESCON CSV 或含一個 CSV 的 ZIP。')
            raw = archive.read(files[0])
    else:
        if path.stat().st_size > limit:
            raise ValueError('檔案不像單次 ESCON 匯出。')
        raw = path.read_bytes()
    rows = list(csv.reader(io.StringIO(raw.decode('utf-8-sig')), delimiter=';'))
    if (rows[3][1:] != ['0x3010','0x3021','0x3000','0x3011']
            or rows[4][1:] != ['0x01','0x02','0x00','0x02'] or rows[9] != ['ms','V','rpm','A','V']):
        raise ValueError('請沿用 AI1、額定轉速、實際電機電流、外部供電四個通道及順序。')
    a = np.array([r for r in rows[10:] if r], dtype=float)
    dt = float(rows[7][1])
    if (a.shape != (int(rows[6][1]),5) or len(a)<2 or not np.isfinite(a).all()
            or not dt>0 or not np.allclose(np.diff(a[:,0]),dt,atol=.001)):
        raise ValueError('筆數或時間間隔異常。')
    print(f'ESCON  {rows[0][1]}  {len(a)} 筆，間隔 {dt:g} ms，跨度 {np.ptp(a[:,0]):.3f} ms')
    for col,name in enumerate(('AI1 電壓 V','額定轉速命令 rpm','實際電機電流 A','外部供電 V'),1):
        print(f'{name}  {min(a[:,col]):g} ～ {max(a[:,col]):g}')
    print('四通道沒有獨立軸速或 DI2 波形。與 Orin 未共用時鐘，請勿按電腦時間直接判定先後。')


def joined(path):
    board = pd.read_csv(path/'sbrio/driver.csv', usecols=lambda k:
        k.endswith('_r3') or k.startswith('enable_') or k in
        'valid_motor seq session acq_ns bridge command request'.split(),
        dtype={'session':str,'acq_ns':str})
    board = board.loc[board.valid_motor.eq(1)].copy()
    motor = pd.read_csv(path/'motor_samples.csv', usecols=['source_clock','message_seq','motor_pos_raw_r3'])
    tags = motor.source_clock.str.extract(r'^acq:(\d+):(\d+)(?::\d+)?$')
    motor = motor.assign(session=tags[0], acq_ns=tags[1], seq=motor.message_seq).dropna()
    keys = ['session','acq_ns','seq']
    board = board.merge(motor.drop_duplicates(keys,keep=False),on=keys,how='left',validate='one_to_one')
    t = pd.read_csv(path/'transport.csv',dtype={'source_ns':str})
    keys = ['bridge','command','request']
    t = t[(t.is_send==1)&(t.ok==1)][keys+['source_ns','dir_mask','enable_mask']]
    t = t.drop_duplicates().drop_duplicates(keys,keep=False)
    t['tx_dir'] = (t.dir_mask.astype(int)//32)%2
    board = board.merge(t,on=keys,how='left',validate='many_to_one')
    commands = pd.read_csv(path/'commands.csv',dtype={'message_stamp_ns':str})
    commands = commands.rename(columns={'message_stamp_ns':'source_ns','message_seq':'request'})
    keys = ['source_ns','request']
    for stage in ('requested','forwarded'):
        c = commands[commands.source.eq(stage)].drop_duplicates(keys,keep=False)
        c = c.assign(**{stage:c.cmd_voltage_r3*(1-2*c.cmd_dir_r3)})
        board = board.merge(c[keys+[stage]],on=keys,how='left',validate='many_to_one')
    ctrl = pd.read_csv(path/'controller_samples.csv',dtype={'message_stamp_ns':str})
    ctrl = ctrl.loc[ctrl.ctrl_state=='R3_SWEEP'].rename(columns={
        'message_stamp_ns':'source_ns','message_seq':'request'})
    # Keys remain strings for ns precision. A missing debug message is unknown.
    if not ctrl.empty:
        board = board.merge(ctrl.drop_duplicates(keys,keep=False),on=keys,how='left',validate='many_to_one')
    return board, ctrl, commands


def outcome(path):
    from rinbo_control.panel_protocol import ROOT
    try:
        uid = path.name.split('_WireTest-')[1].split('_')[0]
        with sqlite3.connect((ROOT/'panel.sqlite3').as_uri()+'?mode=ro',uri=True) as db:
            row = db.execute('SELECT response FROM requests WHERE id=?',(uid,)).fetchone()
        if row:
            reply = json.loads(row[0])
            detail = reply.get('reason') or (reply.get('data') or {}).get('native_reason') or ''
            if reply.get('status') == 'completed':
                return '面板記錄動作已結束。'
            return '面板狀態 '+str(reply.get('status'))+'  '+detail[-700:]
    except (IndexError, ValueError, sqlite3.Error):
        pass
    return '找不到對應的面板結束記錄。'


def report(path, dest=None):
    if not (path/'sbrio/driver.csv').is_file():
        raise RuntimeError('sbRIO 資料尚未取回。可從面板 i → sd 檢查。')
    out = dest or path.parent/'exports'/('R3_'+path.name)
    out.mkdir(parents=True, exist_ok=True)
    b, ctrl, cmd = joined(path)
    selected = b.enable_r3.eq(1) & b.reset_r3.eq(0)
    v = b.loc[selected].copy()
    if v.empty:
        raise RuntimeError('沒有有效 R3 使能幀，不能判讀轉動。')
    adjacent = v.seq.diff().eq(1) & v.session.eq(v.session.shift())
    v['t_ms'] = (v.acq_ns.astype('int64')-int(v.acq_ns.iloc[0]))/1e6
    v['pwm_forward'] = v.pwm_r3*(1-2*v.direction_r3)
    v['retreat'] = v.enc_r3-v.groupby((~adjacent).cumsum()).enc_r3.cummin()
    first = v.pwm_forward.lt(0) & adjacent & v.pwm_forward.shift().ge(0)
    read = v.fast_read_ns_r3.gt(0) & v.fast_status_r3.eq(0)
    bad = read & (v.fast_input_r3.ne(v.pwm_r3) | v.fast_dir_r3.ne(v.direction_r3))
    known = v.motor_pos_raw_r3.notna()
    missing = v.tx_dir.isna()
    nonzero = v.pwm_r3.gt(0)
    jump = v.retreat.ge(COUNTS_PER_TURN/720)
    others = [k for k in b if k.startswith('enable_') and k not in ('enable_r3','enable_mask')]
    lines = [path.name, outcome(path), '順時針為前進，原始 R3 encoder 前進時減少。']
    closed = (path/'checkpoint').read_text().startswith('closed\n')
    good = 'damaged 0 sequence gaps 0 clean close True' in (path/'sbrio/report.txt').read_text()
    lines += [f'Orin 關檔確認 {closed}，sbRIO 完整關檔 {good}。有效 R3 使能 {len(v)} 幀，分段 {int((~adjacent).sum())} 段。',
              f'其他主腳使能 {int(b[others].ne(0).any(axis=1).sum())} 幀，非零伺服模式命令 {int(cmd.cmd_servo_mode.ne(0).sum())} 筆。',
              f'R3 最大回退 {int(v.retreat.max())} 格（{v.retreat.max()*360/COUNTS_PER_TURN:.3f}°），最大 PWM {v.pwm_r3.max()}。',
              f'傳送與 Driver 方向不同 {int((~missing & nonzero & v.tx_dir.ne(v.direction_r3)).sum())}，缺比對 {int(missing.sum())}。',
              f'快速暫存器回讀不同 {int(bad.sum())}，缺比對 {int((~read).sum())}。NI 寫入錯誤 {int(v.write_status_r3.ne(0).sum())}。',
              f'兩端 encoder 不同 {int((known & v.motor_pos_raw_r3.ne(v.enc_r3)).sum())}，配對 {int(known.sum())}，缺比對 {int((~known).sum())}。']
    if not ctrl.empty:
        known_target = v.ctrl_target_vel_r3.lt(0)
        reverse = first & known_target
        if reverse.any():
            row = v.loc[reverse].iloc[0]
            lines.append(f'首次前進中修正，動作第 {row.ctrl_tau:.4f} 秒，PWM {row.pwm_forward:g}，sbRIO 序號 {row.seq}。')
        max_gap = ctrl.source_ns.astype('int64').diff().max()/1e6
        lines.append(f'控制樣本最大間隔 {max_gap:.2f} ms，末筆動作時間 {ctrl.ctrl_tau.iloc[-1]:.3f} 秒。')
        lines.append(f'診斷控制樣本 {len(ctrl)} 筆，未配對使能幀 {int(v.ctrl_tau.isna().sum())}。')
        lines.append(f'目標前進時，非零反向 PWM 起點 {int((first & known_target).sum())} 次。')
        v['phase'] = np.where(known_target,'forward',np.where(v.ctrl_tau.isna(),'unknown','settling'))
    else:
        lines.append('沒有 R3_SWEEP 目標樣本，無法判定是否為前進中的修正。')
    lines.append(f'有效幀中反向 PWM 共 {int((nonzero & v.direction_r3.eq(1)).sum())} 幀，連續資料中起點 {int(first.sum())} 次。')
    for mask, label in [(first,'首次反向 PWM'),(jump,'首次回退達 0.5°'),(bad,'首次暫存器不符')]:
        if mask.any():
            row = v.loc[mask].iloc[0]
            lines.append(f'{label} 在使能後約 {row.t_ms:.3f} ms，sbRIO 序號 {row.seq}。')
    lines.append('以 sbRIO 取樣時間排列。同幀寫入與回讀不代表物理同步，缺資料處不補值。')
    v.to_csv(out/'trace.csv.gz',index=False)
    v.loc[first | (jump & ~jump.shift(fill_value=False)) | bad].to_csv(out/'events.csv',index=False)
    summary = '\n'.join(lines)
    (out/'report.txt').write_text(summary+'\n')
    print(summary)
    print(transfer(out,directory=True))
    return v

"""Prepare mixed606 main-leg references in the native controller's leg order."""
import csv
import hashlib
import io
import json
import math
from pathlib import Path

from .operator_tools import workspace
from .plans import atomic_json
from .main_encoder import COUNTS_PER_RAD

PERIOD=0.473295198575171
DIGEST='fb7e8f42b6731d9b2138135289250533525f31c529bfc14512d8319a73a5bdad'
MODEL=('LF','LM','LR','RF','RM','RR')
LEGS=('L1','L2','L3','R1','R2','R3')


def samples():
    raw=(workspace()/'config/trajectories/mixed606_one_cycle_1kHz.csv').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=DIGEST:
        raise ValueError('mixed606 週期檔 SHA-256 不符')
    rows=[[float(r['tau_s']),*(float(r[n+'_angle_rad']) for n in MODEL),
           *(float(r[n+'_ff_vel_rad_s']) for n in MODEL)] for r in csv.DictReader(io.StringIO(raw.decode()))]
    if len(rows)!=473 or rows[0][0]!=0 or rows[-1][0]>=PERIOD or any(
            not all(map(math.isfinite,r)) or i and r[0]<=rows[i-1][0] for i,r in enumerate(rows)):
        raise ValueError('mixed606 時間或角度資料無效')
    return rows


def alignment(root,site):
    path=Path(root)/'mixed606-standing.json'
    if not path.exists():
        raise ValueError(f'缺少六腳 Standing 對 mixed606 模型零位與方向的實測對照：{path}。仍可使用「軌跡預覽」。')
    calibration=json.loads(path.read_text())
    if not isinstance(calibration,dict) or calibration.get('site_hash')!=site['hash'] or calibration.get('model')!='mixed606' or calibration.get('verified') is not True:
        raise ValueError('mixed606 實測對照與目前現場設定不符')
    channels=calibration.get('legs')
    if not isinstance(channels,dict):
        raise ValueError('實測對照缺少六腳資料')
    angles=[]; scales=[]
    for i,n in enumerate(LEGS):
        channel=channels.get(n)
        if not isinstance(channel,dict):
            raise ValueError(f'實測對照缺少 {n}')
        angle=channel.get('standing_model_rad')
        slope=channel.get('forward_rad_per_raw_count')
        if not all(type(v) in (int,float) and math.isfinite(v) for v in (angle,slope)) or slope==0:
            raise ValueError('實測對照無效：'+n)
        angles.append(angle)
        scales.append((1 if i<3 else -1)*math.copysign(COUNTS_PER_RAD, slope))
    return angles, scales


def prepare(root,site,speed,*,measured=False):
    rows=samples()
    if not 0<speed<=1: raise ValueError('播放速率需大於 0 且最多 1 倍')
    plan=dict(site_hash=site['hash'],period=PERIOD,speed=speed,rows=rows,reference='tripod-standing')
    if measured:
        angles,scales=alignment(root,site)
        plan.update(reference='measured-cad',standing=angles,scales=scales)
    output=Path(root)/'mixed606-cycle-plan.json'
    atomic_json(output,plan)
    return output


def align(root,site,ask,say):
    """Bind real, three-point encoder fits to the operator's measured Standing pose."""
    from .encoder_calibration import fit_points
    path=Path(root)/'encoder-measurements'/site['hash']/'measurements.json'
    if not path.exists():
        raise ValueError('尚無本版現場設定的量測檔。用 measure 依 mixed606 模型零位、向前滾為正，每腳量三點。')
    draft=json.loads(path.read_text())
    if draft.get('site_hash')!=site['hash'] or draft.get('demo') is not False:
        raise ValueError('需要本機實測資料')
    legs={}
    for n in LEGS:
        channel=draft.get('channels',{}).get(n.lower(),{})
        fit=fit_points(channel.get('points',[]))
        say(f'{n}　量角基準 {channel.get("angle_reference")}　第三點誤差 {fit["validation_error_deg"]:+.2f}°')
        value=ask('輸入該腳 Standing 實測模型角度（度），Enter 取消整次設定')
        if not value: return '已取消對齊'
        angle=math.radians(float(value))
        if not math.isfinite(angle): raise ValueError('角度必須是有限數值')
        legs[n]=dict(standing_model_rad=angle,forward_rad_per_raw_count=fit['sign']*fit['rad_per_count'])
    if ask('已核對六腳採用 mixed606 CAD 零位、向前滾為正，且第三點誤差可接受？輸入 y 儲存').lower()!='y':
        return '已取消對齊'
    atomic_json(Path(root)/'mixed606-standing.json',dict(model='mixed606',site_hash=site['hash'],verified=True,legs=legs))
    return '已儲存 CAD 六腳對照，Standing 後可用 track-cad 0.1。run 使用 Tripod 站姿。'

"""Required measured assets: never substitute legacy bench constants."""
import json
import math
from pathlib import Path
import numpy as np
from tools.sim2real.core import EncoderPipeline, MaskSnapshot, sha


def load_assets(path):
    asset=json.loads(Path(path).read_text())
    for key in ('calibration','native_effective','site_snapshot','usd_path','usd_sha256','identification_evidence'):
        if not asset.get(key):raise ValueError('required measured asset missing: '+key)
    calibration=json.loads(Path(asset['calibration']).read_text());EncoderPipeline(calibration)
    native=json.loads(Path(asset['native_effective']).read_text())
    mask=MaskSnapshot.read(asset['site_snapshot'])
    if sha(asset['usd_path'])!=asset['usd_sha256']:raise ValueError('USD hash mismatch')
    if native['hash']!=mask.sha256 or native['revision']!=mask.revision:raise ValueError('native effective and mask snapshot disagree')
    for key,n in [('standing_main_rad',6),('standing_abad_rad',6),('main_velocity_scale_rad_s',6),('abad_center_rad',6),('abad_scale_rad',6),('pwm_to_torque_nm',6),('pwm_to_current_a',6),('abad_stiffness_nm_rad',6),('abad_damping_nm_s_rad',6),('abad_torque_limit_nm',6),('encoder_noise_std_counts',12)]:
        v=np.asarray(asset.get(key),dtype=float)
        if v.shape!=(n,) or not np.isfinite(v).all():raise ValueError('measured six/twelve channel array missing: '+key)
        if key not in ('standing_main_rad','standing_abad_rad','abad_center_rad') and (v<0).any():raise ValueError('negative physical calibration: '+key)
        if key not in ('standing_main_rad','standing_abad_rad','abad_center_rad','encoder_noise_std_counts') and (v==0).any():raise ValueError('zero physical calibration: '+key)
    if type(asset.get('sensor_delay_steps')) is not int or asset['sensor_delay_steps']<0:raise ValueError('measured sensor_delay_steps missing')
    if not math.isfinite(asset.get('bus_voltage_v',float('nan'))):raise ValueError('bus voltage required')
    if asset.get('disabled_servo_behavior') not in ('physically_isolated','independent_disable_verified'):raise ValueError('disabled-servo physical behavior must be measured before matching simulation')
    if asset.get('feedback_hz') != 250:raise ValueError('candidate requires measured 250Hz feedback or coordinated train/runtime rate redesign')
    return asset,calibration,native,mask

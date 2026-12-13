"""Measured encoder geometry drafts. No motion, power or service operations."""
import argparse
import copy
import json
import math
import time
from pathlib import Path

from .plans import atomic_json

FIELDS = ('r1', 'r2', 'r3', 'l1', 'l2', 'l3', 'sr1', 'sr2', 'sr3', 'sl1', 'sl2', 'sl3')


def fit_points(points):
    """Fit two independently measured poses; a third pose is a holdout check.

    Counts must be on one continuous counter segment. We deliberately do not
    infer wrapping, policy joint zero, sensor health or actuator polarity.
    """
    if len(points) < 3:
        raise ValueError('需要 3 個不同角度：前 2 點求比例，第 3 點獨立核對。')
    a, b, c = points[-3:]
    for p in (a, b, c):
        for key in ('counts', 'angle_deg'):
            if isinstance(p.get(key), bool) or not isinstance(p.get(key), (int, float)) or not math.isfinite(p[key]):
                raise ValueError('讀值與實測角度必須是有限數字。')
    if len({p['angle_deg'] for p in (a, b, c)}) != 3:
        raise ValueError('3 個實測角度必須不同；同一位置重讀不能驗證比例。')
    dc = b['counts']-a['counts']
    if dc == 0:
        raise ValueError('角度改變但 encoder 沒有變化，不能建立比例。')
    slope = (b['angle_deg']-a['angle_deg'])/dc
    zero = a['counts']-a['angle_deg']/slope
    predicted = (c['counts']-zero)*slope
    result = dict(zero_counts=zero, rad_per_count=abs(slope)*math.pi/180,
                  sign=1 if slope > 0 else -1,
                  validation_error_deg=predicted-c['angle_deg'],
                  validation_measured_deg=c['angle_deg'], validation_predicted_deg=predicted)
    if not all(math.isfinite(v) for v in result.values()):
        raise ValueError('量測比例無效；請重新確認角度與 counts。')
    return result


def capture(timeout=5):
    """One fresh raw sample, only with fresh disabled output and relay off.

    Uses the existing passive Feedback reader in an isolated process. Graph
    identity remains advisory: these are measurement records, not motor permits.
    """
    from .feedback import Feedback, sensor_window
    feedback = Feedback()
    try:
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            motor, power = feedback.fresh('/motor/state'), feedback.fresh('/power/state')
            if power is not None and power.power:
                raise ValueError('動力仍開啟；先返回主選單用 4 關電，再用 1 建立感測通訊。')
            output = feedback.motor_output
            window = sensor_window(motor)
            if (window and power is not None and power.digital and power.signal
                    and output and output[0] is False and 0 <= time.monotonic()-output[1] < .2
                    and not feedback.writers()):
                raw = [float(getattr(motor, n).position if i < 6 else getattr(motor, n).position_encoder)
                       for i, n in enumerate(FIELDS)]
                source_ns = motor.header.stamp.sec*10**9+motor.header.stamp.nanosec
                # Graph queries can take time; recheck the actual output instant.
                if not 0 <= time.time_ns()-source_ns <= 100_000_000:
                    continue
                if not all(math.isfinite(x) for x in raw):
                    raise ValueError('12 路 encoder 有無效值；未保存量測。')
                return dict(raw=dict(zip(FIELDS, raw)), sequence=int(motor.header.seq),
                            source_ns=source_ns, source_frame='acq:%d:%d' % window, source_clock=motor.header.frame_id,
                            source_gid=feedback.previous['/motor/state'][2].hex(),
                            recorded_ns=time.time_ns(), motor_authority=False,
                            source='passive native Bridge feedback; sole graph publisher',
                            power_relay_on=False, motor_output_enabled=False)
            time.sleep(.03)
        raise ValueError('未取得新鮮的 encoder／關電／停止回讀；請先用 4 → 1，且勿啟動動作。')
    finally:
        feedback.close()


def append_point(draft, field, angle, sample, site_hash):
    if field not in FIELDS or draft['site_hash'] != site_hash:
        raise ValueError('通道或現場設定已變更，未保存。')
    if sample.get('motor_authority') is not False or sample.get('power_relay_on') is not False or sample.get('motor_output_enabled') is not False:
        raise ValueError('量測缺少當次停止／關電回讀。')
    if not math.isfinite(angle) or not math.isfinite(sample['raw'][field]):
        raise ValueError('實測角度或 encoder 無效。')
    channel = draft['channels'].setdefault(field, dict(points=[]))
    old = channel['points']
    if old and (sample['source_ns'] <= old[-1]['sample']['source_ns'] or
                sample.get('source_gid') != old[-1]['sample'].get('source_gid') or
                sample['source_frame'] != old[-1]['sample']['source_frame']):
        raise ValueError('量測來源已重啟或重複；請重測該通道的整組資料。')
    old.append(dict(counts=sample['raw'][field], angle_deg=angle, sample=sample))


def report(draft):
    lines = ['Encoder 實測草稿（不改原生 Calibration，不授予 RL 控制權）']
    for field in FIELDS:
        points = draft['channels'].get(field, {}).get('points', [])
        label = field.upper() if not field.startswith('s') else field[1:].upper()+' ABAD'
        try:
            fit = fit_points(points)
            lines.append(f'{label}: {len(points)} 點；方向 {fit["sign"]:+d}，'
                         f'{fit["rad_per_count"]:.8g} rad/count；核對誤差 {fit["validation_error_deg"]:+.3f}°')
        except ValueError as exc:
            lines.append(f'{label}: {len(points)} 點；{exc}')
    lines.append('誤差由你依量具精度核對；比例與零位尚須對齊模型座標，不能當作上機合格。')
    return '\n'.join(lines)


def wizard(runtime, root, ask, say, *, demo=False):
    site = runtime.site()
    folder = Path(root)/'encoder-measurements'/site['hash']
    path = folder/'measurements.json'
    draft = json.loads(path.read_text()) if path.exists() else dict(
        schema='rinbo.encoder-measurements.v1', site_hash=site['hash'],
        site_revision=site['revision'], disabled_legs=site['disabled_legs'],
        demo=demo, channels={})
    if draft.get('demo') != demo or draft.get('site_hash') != site['hash']:
        raise ValueError('草稿來源不符；不混用演練與實測。')
    say('\n【Encoder 角度量測】只讀 encoder、保存你填的實測角度。')
    say('先用 off 停止並關電，再用 connect 保留感測回讀；量測中不要重新 Calibration／reset。')
    say('機身固定後，用量具量角度；不要扳動帶電或鎖住的伺服。畫面角度不能代替量具。')
    say('每通道同一零位／正方向記 3 個不同角度；不要跨越計數器回捲點。')
    say('此頁不轉動馬達。缺少實測就保留空白，不填猜測值。')
    while True:
        say('\n1 記錄一個量測點｜2 查看各通道｜3 開始重測某通道｜0 返回')
        choice = ask('選擇').lower()
        if choice in ('0', 'q', ''):
            return 'Encoder 量測已返回；原生控制參數沒有改變。'
        try:
            if runtime.site()['hash'] != site['hash']:
                raise RuntimeError('現場設定已改變；請返回再進入，資料分開保存。')
            if choice == '2':
                say(report(draft)); say('資料：'+str(path)); continue
            if choice not in ('1', '3'):
                say('請選 1、2、3 或 0。'); continue
            field = ask('通道 r1 r2 r3 l1 l2 l3／sr1 sr2 sr3 sl1 sl2 sl3；q 返回').lower()
            if field in ('q', ''):
                continue
            if field not in FIELDS:
                raise ValueError('請使用上述通道名稱，s 開頭代表 ABAD 伺服。')
            if choice == '3':
                if field in draft['channels']:
                    # Preserve raw evidence before starting another fit.
                    archive = folder/f'archive-{field}-{time.time_ns()}.json'
                    atomic_json(archive, draft['channels'][field])
                    draft['channels'].pop(field)
                    atomic_json(path, draft)
                    say('舊點已封存；新量測從第 1 點開始。')
                continue
            value = ask('量具量得的角度（度，帶正負號）；q 返回')
            if value.lower() in ('q', ''):
                continue
            angle = float(value)
            if not math.isfinite(angle):
                raise ValueError('角度必須是有限數字。')
            reference = draft['channels'].get(field, {}).get('angle_reference')
            if not reference:
                reference = ask('描述量測零位與正方向（例如哪個標記為零）；q 返回')
                if reference.lower() in ('q', ''):
                    continue
            say('正在讀取當前 encoder；未送動作命令。')
            sample = runtime.encoder_sample()
            candidate = copy.deepcopy(draft)
            append_point(candidate, field, angle, sample, runtime.site()['hash'])
            candidate['channels'][field]['angle_reference'] = reference
            atomic_json(path, candidate)
            draft = candidate
            say(f'已保存 {field}：{sample["raw"][field]:g} counts ↔ {angle:g}°。')
            say(report(draft)); say('資料：'+str(path))
        except (ValueError, OSError) as exc:
            say('未完成：'+str(exc))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', action='store_true', required=True)
    parser.parse_args()
    try:
        print(json.dumps(capture(), allow_nan=False))
    except (ValueError, RuntimeError, OSError) as exc:
        print(json.dumps(dict(error=str(exc)), ensure_ascii=False))
        raise SystemExit(2)

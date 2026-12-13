"""Single-axis wiring checks. Physical observations belong to the operator."""
import math
import os
from pathlib import Path
import re
import tempfile
import time

from .encoder_calibration import FIELDS
from .main_encoder import COUNTS_PER_TURN
from .plans import LEGS, numbered_legs

COMMANDS = {'wire', '接線', '試', 'jog', 'abad', '方向', 'direction', 'encoder', '讀線',
            'wire-status', '接線結果', '讀值', 'counts', 'dir'}
HELP = ('jog L2（主腳 +5°）｜jog L2 -5｜jog L2 cw 90（順轉）｜jog L2 ccw 90（逆轉）\n'
        'abad L2 +20（相對刻度）｜abad L2 to 2565（絕對刻度，到位後返回）\n'
        'counts（查看全部 12 路）｜dir L2（手轉教順時針）｜encoder SL2（手動核對通道）｜wire-status')


def validate_trial(data):
    leg, kind, value = data['leg'], data['kind'], data['value']
    if leg not in LEGS or type(value) is not int or not isinstance(data['site_hash'], str) or not 0 < len(data['site_hash']) <= 128:
        raise ValueError('腳位、整數目標或設定版本無效。')
    if kind == 'main' and 3 <= abs(value) <= 90:
        return
    if kind == 'delta' and 3 <= abs(value) <= 200:
        return
    if kind == 'target' and 0 <= value <= 65535:
        return
    raise ValueError('主腳每次 3～90°；ABAD 每次 3～200 刻度，絕對目標需在 0～65535。')


def parse_measurement(tail):
    rows = [line.split()[1:] for line in (tail or '').splitlines() if line.startswith('WIRE_RESULT ')]
    if len(rows) != 1 or len(rows[0]) != 3:
        raise RuntimeError('缺少本次試動的到位回讀。')
    values = list(map(float, rows[0]))
    if not all(map(math.isfinite, values)):
        raise RuntimeError('試動回讀無效。')
    return dict(zip(('start', 'target', 'actual'), values))


def single_leg(text, site):
    names = numbered_legs(text, site['disabled_legs'])
    if len(names) != 1:
        raise ValueError('每次請選一隻腳。')
    return names[0]


def changes(before, after):
    if (not before.get('source_gid') or before['source_gid'] != after.get('source_gid') or
            before['source_frame'] != after['source_frame'] or before['source_ns'] >= after['source_ns'] or
            not 0 < ((after['sequence']-before['sequence']) & 0xffffffff) < 2**31):
        raise ValueError('兩次回讀來源不同或時間／序號沒有前進，請重測。')
    delta = {k: after['raw'][k] - before['raw'][k] for k in FIELDS}
    if not all(map(math.isfinite, delta.values())):
        raise ValueError('回讀有無效數值。')
    return delta


def significant(field, count):
    # Same unrelated-channel tolerance as the native trial, in native units.
    return abs(count) > (2 if field.startswith('s') else 2 * COUNTS_PER_TURN / 360)


POSITIONS = dict(zip(LEGS, ('左前', '左中', '左後', '右前', '右中', '右後')))


def shortcut(choice, leg):
    """Expand only explicit wire-page actions. Bare leg names select, never move."""
    if not leg:
        return choice
    alias = {'j': f'試 {leg}', 'k': f'abad {leg}', 'dir': f'方向 {leg}',
             'enc': f'encoder {leg}', 'senc': f'encoder S{leg}'}
    if choice in alias:
        return alias[choice]
    if re.fullmatch(r'[+-][0-9]+', choice):
        return f'試 {leg} {choice}'
    words = choice.split()
    if len(words) == 2 and words[0] in ('cw', 'ccw', 'a', 'to'):
        command = {'cw': f'試 {leg} cw', 'ccw': f'試 {leg} ccw',
                   'a': f'abad {leg}', 'to': f'abad {leg} 到'}[words[0]]
        return command+' '+words[1]
    return choice


def observation(choice, pending, site_hash, results):
    if not pending or pending[0] != site_hash:
        raise ValueError('目前沒有待目視的試動。')
    field = pending[1]
    if choice in ('ok', '相符'):
        note = '目視與回讀相符'
    else:
        seen = choice.removeprefix('看到 ').removeprefix('saw ').strip().lower()
        if seen == 'bad':
            seen = '異常'
        if seen not in FIELDS and seen != '異常':
            raise ValueError('輸入實際動的通道，例如「saw SL2」，或輸入「bad」。')
        note = '目視與回讀相符' if seen == field else f'目視不符（{seen}）'
    results[pending] = note
    return f'{field.upper()}　{note}'


def status_text(results, site_hash):
    return '本次接線紀錄\n'+'\n'.join(
        f'{leg}　主腳 {results.get((site_hash, leg.lower()), "未測")}　'
        f'側擺 {results.get((site_hash, "s"+leg.lower()), "未測")}' for leg in LEGS)


def session_path(root):
    """One report per panel session, named by local start time."""
    return Path(root)/'wiring'/time.strftime('wiring_%Y%m%d_%H%M%S.txt')


def save_results(path, results, site_hash):
    """Atomically overwrite the per-session wiring report (human-readable)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    text = (f'Rinbo 接線紀錄\n更新時間 {time.strftime("%Y-%m-%d %H:%M:%S")}\n'
            f'設定 hash {site_hash}\n\n'+status_text(results, site_hash)+'\n')
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix='.wiring-')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    return path


def operate(text, runtime, ask, say, stop_keys, directions, results):
    """Return the report and the key of a trial eligible for visual confirmation."""
    words = text.lower().split()
    site = runtime.site()
    if words in (['讀值'], ['counts']):
        with stop_keys:
            runtime.wiring_action('WireSense')
        raw = runtime.encoder_sample()['raw']
        return ('各腳編碼器　單位為刻度\n'+
                '\n'.join(f'{POSITIONS[leg]} {leg}　主腳 {raw[leg.lower()]:g}　側擺 {raw["s"+leg.lower()]:g}' for leg in LEGS), None)
    if words[0] in ('接線結果', 'wire-status'):
        return status_text(results, site['hash']), None
    if len(words) < 2:
        raise ValueError(HELP)
    cmd, name, *args = words
    passive = cmd in ('方向', 'direction', 'dir', 'encoder', '讀線')
    learn = cmd in ('方向', 'direction', 'dir')
    name = name.lower()
    servo = cmd == 'abad' or (passive and not learn and name.startswith('s'))
    leg = single_leg(name[1:] if servo and name.startswith('s') else name,
                     {'disabled_legs': []} if passive else site)
    field = ('s' if servo else '') + leg.lower()
    key = site['hash'], field
    if passive:
        if args:
            raise ValueError(HELP)
        if learn:
            directions.pop(key, None)
        say('開啟感測電源，核對動力已關閉。請先讓各軸靜止。')
        with stop_keys:
            runtime.wiring_action('WireSense')
        before = runtime.encoder_sample()
        say(f'起點 {field.upper()} = {before["raw"][field]:g} 刻度。')
        instruction = ('站在該腳外側，正對轉軸，手動順時針轉約 10°' if learn else
                       '手動移動選定關節一小段，其他軸保持不動')
        if ask(instruction+'並停住後按 Enter；輸入其他文字取消'):
            return '已取消量測。', None
        after = runtime.encoder_sample()
        if runtime.site()['hash'] != site['hash']:
            raise ValueError('設定已變更，請重測。')
        delta = changes(before, after)
        moved = [k for k in FIELDS if significant(k, delta[k])]
        report = '編碼器位移（刻度）\n'+'\n'.join(
            f'{n}　主腳 {delta[n.lower()]:+g}　側擺 {delta["s"+n.lower()]:+g}' for n in LEGS)
        if moved != [field]:
            results[key] = '手轉未核對'
            return report+'\n無法確認指定通道。超過判讀門檻：'+('、'.join(k.upper() for k in moved) or '無'), None
        if learn:
            direction = (1 if delta[field] > 0 else -1) * (-1 if leg.startswith('L') else 1)
            directions[key] = (direction, after['source_gid'])
        results[key] = '手轉回讀相符'
        return report+'\n'+('已記下本次連線的順時針方向。' if learn else '手轉的關節與 encoder 通道相符。'), None
    if cmd not in ('wire', '接線', '試', 'jog', 'abad'):
        raise ValueError(HELP)
    kind = 'delta' if servo else 'main'
    if len(args) == 2 and servo and args[0] in ('到', 'to', 'target', '='):
        kind, args = 'target', args[1:]
    physical = ''
    if not servo and len(args) == 2 and args[0] in ('順轉','順時針','cw','逆轉','逆時針','ccw'):
        physical, args = args[0], args[1:]
    if len(args) > 1:
        raise ValueError(HELP)
    try:
        value = int(args[0]) if args else (20 if servo else 5)
    except ValueError:
        raise ValueError(HELP) from None
    if physical:
        if key not in directions:
            raise ValueError(f'先輸入「dir {leg}」，教一次這隻腳從外側看的順時針方向。')
        if value <= 0:
            raise ValueError('指定順逆時請填正角度。')
        sign, source = directions[key]
        if runtime.encoder_sample()['source_gid'] != source:
            del directions[key]
            raise ValueError('Bridge 已更換，請重新教方向。')
        value *= sign * (-1 if physical in ('逆轉','逆時針','ccw') else 1)
    data = dict(leg=leg, kind=kind, value=value, site_hash=site['hash'])
    validate_trial(data)
    if servo and site['disabled_legs']:
        raise ValueError('ABAD 共用伺服啟用訊號，仍有屏蔽腳時無法單獨隔離。')
    unit = '刻度' if servo else '°'
    label = leg + (' ABAD' if servo else ' 主腳')
    say(f'{label}　'+('指定目標' if kind == 'target' else '相對移動')+f' {value:+d}{unit}。'
        +'動作中 Q、空白或 Esc 停止並關電。')
    results[key] = '試動待核對'
    with stop_keys:
        outcome = runtime.wiring_action('WireTest', data)
    m = outcome['measurement']
    report = (f'{label}　實際移動 {m["actual"]-m["start"]:+g}{unit}\n'
              f'起點 {m["start"]:g}　目標 {m["target"]:g}　到位 {m["actual"]:g}{unit}\n'
              + ('已回到起點，' if servo else '')+'馬達電源已關閉。')
    results[key] = '回讀到位，待目視'
    return report, key


GUIDED = ('wire-all', '全部接線')
STOPS = {'e': 'EmergencyStop', 'x': 'Stop', 's': 'StopMotion'}


class _Abort(Exception):
    pass


def guided(runtime, ask, say, stop_keys, directions, results, record=lambda before: None):
    """Walk every enabled joint with the manual trial; each move needs its own Enter."""
    site = runtime.site()
    masked = site['disabled_legs']
    notes = []
    if masked:
        notes.append('有屏蔽腳（'+'、'.join(masked)+'），ABAD 共用伺服啟用訊號無法隔離，本次略過全部側擺。')
        say(notes[-1])

    def reply(prompt):
        # Same stop keys as the panel prompt; q/stop only ends the sequence.
        answer = ask(prompt).strip().lower()
        if answer in STOPS:
            runtime.run_action(STOPS[answer], wait=False, cancellable=False)
            raise _Abort('已送出停止要求，引導檢查已中止。')
        if answer in ('q', 'stop', '結束'):
            raise _Abort('已中止引導檢查。')
        return answer

    try:
        for leg in (leg for leg in LEGS if leg not in masked):
            for servo in (False, True):
                label = f'{POSITIONS[leg]} {leg} '+('側擺 +20 刻度' if servo else '主腳 +5°')
                if servo and masked:
                    continue
                while True:
                    answer = reply(f'下一步 {label}：Enter 試動｜skip 跳過｜q 結束')
                    if answer in ('', 'skip', '跳過'):
                        break
                    say('請按 Enter 試動，或輸入 skip 跳過、q 結束。')
                if answer:
                    notes.append(f'{label} 已跳過。')
                    continue
                before = dict(results)
                try:
                    report, key = operate(('abad ' if servo else '試 ')+leg, runtime, ask, say,
                                          stop_keys, directions, results)
                except Exception as exc:
                    raise _Abort(f'{label} 試動未完成，引導檢查已中止：{exc}') from exc
                finally:
                    record(before)
                say(report)
                while True:
                    answer = reply('目視相符 ok｜不符「saw SL2」｜bad｜q 結束')
                    if runtime.site()['hash'] != key[0]:
                        raise _Abort('設定已變更，引導檢查已中止，請重測。')
                    before = dict(results)
                    try:
                        say(observation(answer, key, key[0], results))
                        break
                    except ValueError as exc:
                        say(str(exc))
                    finally:
                        record(before)
        notes.append('引導檢查完成。')
    except _Abort as exc:
        notes.append(str(exc))
    return '\n'.join(notes+[status_text(results, site['hash'])])

"""Guided editing of leg plans, favourites, limits and the leg mask. Settings only."""
import copy

from .library import load_library, save_library, validate_name
from .plans import (LEGS, MODES, POSITIONS, adjust_plan, describe, friendly_error, ipv4,
                    motion_pwm_cap, numbered_legs, preset_plan, quick_plan, validate_plan)
from .presentation import leg_map
from .runtime import Cancelled
from .screen import ask, choose, clear_panel, numeric, say, setting_input


def edit_network(ip, jetson, port, demo=False, lookup=None):
    say('連得上就直接 Enter 保留。q 取消整次修改；? 搜尋 sbRIO 候選位址。')
    values = []
    for label, default in (('sbRIO IP', ip), ('Jetson 有線 IP', jetson)):
        while True:
            value = setting_input(label, default)
            if value == '?' and label == 'sbRIO IP':
                info = lookup() if lookup and not demo else {}
                say(' '.join(filter(None,[info.get('ip'),info.get('message')])) or '沒有已驗證的 sbRIO 位址')
                continue
            try:
                values.append(ipv4(value))
                break
            except ValueError:
                say(f'位址格式不正確，例如 {default}；只重填這一欄。')
    while True:
        value = setting_input('sbRIO 通訊埠', port)
        if value.isascii() and value.isdecimal() and 1 <= int(value) <= 65535:
            return (*values, int(value))
        say('通訊埠請填 1～65535 的整數，通常是 50051；前面填的位址仍保留。')


def edit_limits(plan, site=None):
    updated = copy.deepcopy(plan)
    say('這裡只調整校正後的逐腳動作。q 取消整次修改；Enter 保留目前值。')
    if site is not None:
        cap = motion_pwm_cap(site)
        say(f'目前現場 Manual 上限：{cap:g}；計畫與現場上限取較小值。調整計畫不會改動現場控制參數。')
    updated['max_pwm'] = numeric('逐腳動作出力上限', plan['max_pwm'], 1, 500,
        suggestion='可填 1～500；實際出力也受現場 Manual 上限限制。選 m7 可查看並採用現場上限。',
        explanation='這是允許的驅動出力上限；慢轉也需要足夠出力。它不是轉速、伏特或百分比。')
    updated['acceleration_deg_s2'] = numeric('加速度（度／秒²）', plan['acceleration_deg_s2'], 1, 90,
        suggestion='初次試動可用 10。',
        explanation='填 10，目標速度從 0 增加到 10 度／秒約需 1 秒。')
    minimum = max(1, *(abs(spec.get('speed_deg_s', 0)) for spec in plan['legs'].values()))
    updated['max_speed_deg_s'] = numeric('速度上限（度／秒）', plan['max_speed_deg_s'], minimum, 90,
        suggestion=f'目前動作至少需要 {minimum:g}；初次小角度試動可用 10。',
        explanation='這是速度的上限；要改旋轉速度本身，請用逐腳 m1。')
    # Limits remain editable while a selected leg is masked; actual execution
    # still validates against the current site mask.
    return validate_plan(updated)


def quick_power(plan, site):
    cap = motion_pwm_cap(site)
    current = plan['max_pwm']
    say(f'\n出力快調｜目前設定 {current:g}；現場動作上限 {cap:g}。速度、時間與其他設定保留。')
    say('1 加 10　2 減 10　3 自行填值　4 採用現場上限　0 返回')
    choice = choose('要怎麼調整', ('1', '2', '3', '4', '0'))
    if choice == '0':
        raise Cancelled('已取消出力調整')
    if choice in ('1', '2'):
        value = current + (10 if choice == '1' else -10)
        if not 1 <= value <= cap:
            raise ValueError(f'調整後為 {value:g}，超出現場範圍 1～{cap:g}；原設定保留，可選 m7 → 3 自行填值。')
    elif choice == '3':
        value = numeric('出力上限', min(current, cap), 1, cap)
    else:
        value = cap
    updated = copy.deepcopy(plan)
    updated['max_pwm'] = value
    return validate_plan(updated)


def pick_legs(current, site):
    if not site['enabled_legs']:
        raise ValueError('六隻腳皆已屏蔽；先到腳位屏蔽設定解除要使用的腳。')
    say(leg_map(site, current['legs']))
    say('填腳的編號；例如 2 是 L2，2 5 是 L2 與 R2。q 取消。')
    selected = list(current['legs'])
    default = (' '.join(str(LEGS.index(leg)+1) for leg in selected)
               if selected and not set(selected).intersection(site['disabled_legs']) else None)
    while True:
        value = ask('要使用哪些腳', default)
        if value.lower() == 'q' or not value:
            raise Cancelled('已取消選腳')
        try:
            return numbered_legs(value, site['disabled_legs'])
        except ValueError as exc:
            say(str(exc)+'；請重新選編號。')


def choose_preset(current, site):
    say('\n常用動作｜選腳 → 選範例。現在只改設定。')
    legs = pick_legs(current, site)
    say('1 小轉 +5°　2 小轉 -5°　3 慢速正轉 5°／秒　4 慢速反轉 5°／秒')
    say(f'沿用時間 {current["duration_s"]:g} 秒、出力 {current["max_pwm"]:g}、加速度 {current["acceleration_deg_s2"]:g}。不會重設出力。')
    preset = choose('套用哪個範例', ('1','2','3','4'), '1')
    return preset_plan(legs, preset, site['disabled_legs'], current=current)


def quick_adjust(current, site):
    say('\n快速調整｜套用後先看主畫面，選 m2 才執行。')
    say('1 反轉方向　2 半速　3 兩倍速　4 把某腳的動作複製到其他腳　0 返回')
    choice = choose('要怎麼調整', ('1', '2', '3', '4', '0'))
    if choice == '0':
        raise Cancelled('已取消快速調整')
    if choice == '4':
        sources = [leg for leg in LEGS if leg in current['legs']]
        source = sources[0]
        if len(sources) > 1:
            say('目前各腳動作：\n'+describe(current))
            say('來源編號：'+'、'.join(f'{LEGS.index(leg)+1}={leg}' for leg in sources))
            value = choose('要複製哪一隻腳的動作', tuple(str(LEGS.index(leg)+1) for leg in sources))
            source = LEGS[int(value)-1]
        say(f'複製 {source} 的動作；本次將只控制接著選中的腳。時間、出力與限制沿用。')
        targets = pick_legs(current, site)
        return adjust_plan(current, 'copy', site['disabled_legs'], source=source, targets=targets)
    if choice == '1':
        say('小轉角度／旋轉速度改正負號；相位起點不變。這不保證回到上次起點。')
    else:
        say('旋轉速度與移動速度上限一起調整；角度、相位、保持／勻速時間、出力與加速度保留。')
        say('加減速仍依原設定，所以整段動作時間不一定變成一半或兩倍。')
    return adjust_plan(current, {'1':'reverse', '2':'half', '3':'double'}[choice], site['disabled_legs'])


def motion_library(path, current, site):
    while True:
        try:
            entries = load_library(path)
        except (ValueError, OSError) as exc:
            raise RuntimeError(f'無法讀取我的動作，原收藏檔保留：{path}。原因：{exc}') from exc
        say(f'\n我的動作｜已存 {len(entries)}／30 組；重開控制台仍保留。')
        say('1 收藏目前動作　2 選用已存動作　3 刪除收藏　0 返回')
        say('收藏包含腳、動作、時間及限制；不儲存屏蔽名單、校正或上電狀態。')
        try:
            choice = choose('要做什麼', ('1', '2', '3', '0'))
            if choice == '0':
                return None
            if choice == '1':
                say('準備收藏：\n'+describe(current))
                while True:
                    name = setting_input('取個名字，例如 L2 慢速正轉（q 返回）')
                    try:
                        validate_name(name)
                        break
                    except ValueError as exc:
                        say(str(exc))
                if name in entries:
                    say('同名收藏原本是：\n'+describe(entries[name]))
                    if ask('輸入 1 覆蓋；Enter 取消') != '1':
                        continue
                entries[name] = copy.deepcopy(current)
                save_library(path, entries)
                say(f'已收藏「{name}」，尚未執行。')
                continue
            if not entries:
                say('還沒有收藏，先選 1 收藏目前動作。')
                continue
            names = list(entries)
            for index, name in enumerate(names, 1):
                saved = entries[name]
                blocked = set(saved['legs']).intersection(site['disabled_legs'])
                note = '｜已屏蔽：'+' '.join(sorted(blocked)) if blocked else ''
                say(f'{index} {name}｜'+ ' '.join(saved['legs'])+note)
            number = choose('選收藏編號，0 返回', tuple(str(i) for i in range(len(names)+1)))
            if number == '0':
                continue
            name = names[int(number)-1]
            say(f'「{name}」內容：\n'+describe(entries[name]))
            if choice == '2':
                candidate = copy.deepcopy(entries[name])
                validate_plan(candidate, site['disabled_legs'])
                return candidate
            if ask(f'輸入 1 刪除「{name}」；Enter 取消') == '1':
                del entries[name]
                save_library(path, entries)
                say('收藏已刪除；主畫面的動作設定保留。')
        except Cancelled:
            return None
        except (ValueError, OSError) as exc:
            say('未完成：'+str(exc))


def edit_plan(current, site):
    plan = copy.deepcopy(current)
    say('\n設定動作 1／3｜先選腳；q 可取消，原設定不變。')
    legs = pick_legs(plan, site)
    new = {}
    modes = list(MODES)
    for name in legs:
        old = plan['legs'].get(name, {'mode': 'relative', 'move_deg': 5.0})
        say(f'\n設定動作 2／3｜{name} 要怎麼動？')
        say('  1 小轉一下（第一次建議）　2 移到指定角度\n  3 按速度旋轉　　　　　　4 先對齊相位再旋轉')
        choice = choose('動作種類', ('1','2','3','4'), modes.index(old['mode'])+1)
        mode = modes[int(choice)-1]
        spec = {'mode': mode}
        if mode == 'relative':
            spec['move_deg'] = numeric('從現在轉幾度', old.get('move_deg',5), -30, 30,
                suggestion='先用 +5 度；要反方向就填 -5。',
                explanation='例如現在在 170 度，填 5 就以 175 度為目標。正負號表示相反的轉向。')
        elif mode == 'position':
            spec['angle_deg'] = numeric('目標角度（相對校正零點，度）', old.get('angle_deg',5), -360, 360,
                suggestion='已了解校正零點時可先用 5 度；只想小幅試動，建議用「小轉一下」。',
                explanation='0 度是校正零點。填 5 是移到零點旁的 5 度，不是從現在只轉 5 度；可能有大幅移動。')
        else:
            spec['speed_deg_s'] = numeric('每秒轉幾度？負數是反方向',
                old.get('speed_deg_s',5), -90, 90,
                suggestion='先用 5 度／秒；負數往反方向轉，0 不持續旋轉。',
                explanation='每秒 5 度，轉一圈約 72 秒。若指定速度超過原速度上限，會一併提高上限。')
            plan['max_speed_deg_s'] = max(plan['max_speed_deg_s'], abs(spec['speed_deg_s']))
            if mode == 'cycle':
                spec['phase_deg'] = numeric('起始相位（度）', old.get('phase_deg',0), -360, 360,
                    suggestion='單腳先用 0；兩腳同相用 0、0，半圈錯開用 0、180。',
                    explanation='相位就是開始旋轉前先對齊的角度；對齊可能轉半圈。\n要維持相位差，兩腳速度必須相同。')
        new[name] = spec
    plan['legs'] = new
    say('\n設定動作 3／3｜最後填時間。')
    plan['duration_s'] = numeric('保持／勻速時間（秒）', plan['duration_s'], 1, 60,
        suggestion='先用 3 秒。',
        explanation='定點：到位後保持多久；旋轉：固定速度轉多久。另加對齊及加減速時間。')
    validate_plan(plan, site['disabled_legs'])
    say('設定完成；出力與加速度沿用畫面中的值，需要調整可到逐腳速度／加速度設定。')
    return plan


def print_leg_status(site):
    say('\n腳的狀態（共用設定；可用不代表正在通電）')
    for index, (leg, position) in enumerate(POSITIONS.items(), 1):
        state = '已屏蔽' if leg in site['disabled_legs'] else '可用'
        say(f'  {index}  {leg}（{position}）：{state}')


def manage_legs(runtime):
    last_action = '已查看腳的屏蔽狀態。'
    while True:
        site = runtime.site()
        print_leg_status(site)
        say('  1 屏蔽指定腳　　2 解除指定腳的屏蔽')
        say('  3 全部屏蔽　　　4 全部解除屏蔽　　5 重新整理　　0 回主選單')
        say('選好腳後立即儲存；已連線會先關電。解除屏蔽不會自行啟動馬達。')
        say('屏蔽限制主馬達，伺服電源仍共用。')
        choice = ask('要做什麼').lower()
        if choice in ('0', 'q', ''):
            return last_action
        if choice == '5':
            continue
        try:
            if choice in ('1', '2'):
                prompt = '要屏蔽哪些腳' if choice == '1' else '要解除哪些腳的屏蔽'
                text = ask(prompt+'？填編號，例如 1 3；Enter 取消')
                if not text or text.lower() == 'q':
                    continue
                indices = text.replace(',', ' ').replace('，', ' ').split()
                if not indices or any(i not in ('1','2','3','4','5','6') for i in indices) or len(set(indices)) != len(indices):
                    raise ValueError('請填不重複的 1～6 編號，例如 1 3 代表 L1、L3。')
                names = [LEGS[int(i)-1] for i in indices]
                updated = runtime.change_legs('disable' if choice == '1' else 'enable', names)
            elif choice == '3':
                updated = runtime.change_legs('disable', list(LEGS))
            elif choice == '4':
                updated = runtime.change_legs('enable-all')
            else:
                raise ValueError('請選 0～5。')
            last_action = '目前已屏蔽：'+(' '.join(updated['disabled_legs']) or '無')+'。'
        except (ValueError, RuntimeError, OSError) as exc:
            last_action = '屏蔽管理未完成：'+friendly_error(str(exc))
            say(last_action)


def immediate_plan(choice, plan, site, library_path):
    clear_panel()
    if choice == 'fav':
        saved = load_library(library_path)
        if not saved:
            raise ValueError('還沒有收藏動作。輸入 m4 可收藏目前計畫。')
        names = list(saved)
        for i, name in enumerate(names, 1):
            say(f'{i:2}　{name}　'+' '.join(saved[name]['legs']))
        picked = ask('輸入收藏編號以執行，Enter 返回')
        if not picked or picked.lower() == 'q':
            return None
        if not picked.isascii() or not picked.isdecimal() or not 1 <= int(picked) <= len(names):
            raise ValueError('請輸入畫面上的收藏編號。')
        return validate_plan(saved[names[int(picked)-1]], site['disabled_legs'])
    elif choice == 'do':
        say('本次設定完成後進入執行，可能上電及校正。q 取消。')
        return edit_plan(plan, site)
    else:
        spec = choice.split(maxsplit=1)[1]
        if spec.split()[0].upper() not in LEGS:
            raise ValueError('範例：go L2 v 10。主腳小轉可直接輸入「jog L2」。')
        return quick_plan(spec, plan, site['disabled_legs'])

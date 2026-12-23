"""One terminal, plain Chinese, explicit review before powering or moving."""
import argparse
import copy
import fcntl
import math
import os
from pathlib import Path
import select
import re
import signal
import sys
import tempfile
import time

from .plans import (LEGS, MODES, adjust_plan, atomic_json, default_plan, describe, friendly_error,
                    ipv4, load_settings, motion_pwm_cap, number, numbered_legs, preset_plan,
                    quick_plan, validate_plan)
from .runtime import (DEFAULT_JETSON_IP, DEFAULT_SBRIO_IP, Cancelled, Runtime)
from .terminal import stop_keys
from . import operator_tools, wiring
from .presentation import dashboard, leg_map, leg_feedback, execution_scope
from .library import load_library, save_library, validate_name
from .panel_view import (LABELS, STATUS, native_dashboard, policy_text, resolve_command, short_help,
                         native_message, panel_footer, topic_help, HELP_TOPICS, command_catalog, color_panel,
                         suggest_command, next_hint, PENDING)


LIVE_ENCODERS = ('counts', '讀值', 'encoders', '編碼器')


class ConsoleExit(BaseException):
    pass


def say(text):
    print(text, flush=True)


def clear_panel():
    # Redraw only the visible screen, never erase scrollback or emit escapes to
    # redirected logs. Non-TTY tests and --demo pipes retain plain text output.
    if sys.stdout.isatty() and os.environ.get('TERM','') not in ('','dumb'):
        print('\033[H\033[2J',end='',flush=True)


def say_panel(text):
    enabled=(sys.stdout.isatty() and os.environ.get('TERM','') not in ('','dumb')
             and 'NO_COLOR' not in os.environ)
    say(color_panel(text,enabled=enabled))


def ask(prompt, default=None):
    shown = f'{default:g}' if isinstance(default, (int, float)) else str(default)
    suffix = f' [直接 Enter 用 {shown}]' if default is not None else ''
    value = input(prompt+suffix+'：').strip()
    return value if value or default is None else str(default)


def setting_input(prompt, default=None):
    value = ask(prompt, default)
    if value.lower() == 'q':
        raise Cancelled('已取消設定')
    return value


def numeric(prompt, default, lo, hi, *, suggestion=None, explanation=None):
    if explanation:
        say(explanation)
    if suggestion:
        say('入門建議：'+suggestion)
    say(f'範圍 {lo:g}～{hi:g}；q 取消這次設定。')
    while True:
        try:
            value = setting_input(prompt, default)
            return number(value, lo, hi)
        except ValueError:
            say(f'請填 {lo:g}～{hi:g} 之間的數字，例如 {default:g}；不用加單位。')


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


def beginner_help():
    say('''
第一次使用：照 1 → 2 → 3 做。
開啟方式：在 Jetson 的 /home/jetson/rinbo_ros_ws 執行 ./robot.sh。
簡明教學：/home/jetson/rinbo_ros_ws/docs/control_panel_zh_TW.md

1 自動整理並接通機器人：讓這台 Jetson 電腦能讀到腳的位置。
  先正常停止可辨識的舊動作、核對停止回讀，再登入 sbRIO 整理過期紀錄。
  沿用正確的現有通訊，缺少服務才依既有流程啟動；不會上電或啟動新動作。
  已設定密碼時會自動登入。登入電腦本身不會操作機器人，也不關閉其他 SSH。
m1 設定動作：用編號選腳 → 設定每隻腳的動作 → 填時間。q 可取消，原設定保留。
m2 執行：第一次或更改設定後，輸入 1 確認；同設定成功後再選 m2 就直接重做。
  若你在現場連續調機，選 m8 → 1，之後按 m2 直接開始，不再多問一次。
  只校正這次選中的腳。選 L2 就不等 L3，屏蔽腳仍不能選。
  校正後才執行你選的腳。你填的速度／出力限制用於校正後的逐腳動作。
  換到尚未校正的腳，或感測器供電／回讀中斷，才會需要重新校正。

逐腳頁：六隻腳按位置排列，* 是本次選中的腳；上方是連線／電源狀態。
  回到主畫面時更新，也可直接 Enter 重新整理，不會執行動作。
m3 常用動作：選腳 → 選 +5°、-5°、慢速正轉或反轉。只改設定，選 m2 才執行。
  範例保留你調好的時間、出力和加速度；速度範例只在上限不足 5 時提高到 5。
m9 進階限制：出力、加速度及速度上限集中在這裡，通常不用每次重填。

m4 我的動作：把目前設定取名收藏，下次按編號選用；支援刪除收藏。
  收藏包含腳、動作、時間及限制。已屏蔽的腳不能直接載入執行。
m5 快速調整：反轉方向、半速、兩倍速，或把一隻腳的動作複製到其他腳。
  反轉不保證回到上次起點；速度調整保留出力與加速度。
m6 復原上次設定：本次開啟後最多可退回 20 次；只改設定，不讓腳倒退。
  不會復原屏蔽名單、電源或校正。載入與復原後仍選 m2 確認執行。
m7 出力快調：加 10、減 10、自行填值，或直接採用現場動作上限。
  只改出力，不必重填速度／加速度；按 m2 才試動。
c3 到位／追蹤限制：調整 Calibration、Standing、Tripod 的誤差與等待時間。
  可逐項填數字、套用較寬設定或還原；只改設定，不啟動動作。
m8 現場模式：開啟後，按 m2 直接開始本次動作及所需校正。
  關電、執行失敗／取消、修改現場設定或重開後，會回到一般模式。

快速設定（在主選單直接輸入；只改設定，選 m2 才會動）：
  L2 +5        只選 L2，從現在再轉 5 度
  L2 -5        只選 L2，從現在反轉 5 度
  L2 v 10      只選 L2，每秒轉 10 度；速度上限不足時一併提高
  L2 a 90      只選 L2，移到校正零點的 90 度
  L2 p 180 10  只選 L2，先對齊 180 度，再每秒轉 10 度
  time 5       保持／勻速 5 秒
  pwm 30       逐腳動作出力上限 30
  speed 20     速度上限 20 度／秒
  acc 20       加速度 20 度／秒²
  多隻腳不同動作，仍用逐腳 m1。這些指令不更改共用屏蔽名單。

c2 腳的屏蔽管理：查看六隻腳、屏蔽、解除屏蔽，全部用編號操作。
  1=L1、2=L2、3=L3、4=R1、5=R2、6=R3；可一次輸入多個編號。
  修改後立即儲存到共用設定，重開仍保留。已連線時會先自動關電。
  解除屏蔽只恢復可選狀態，不會自行上電或轉動。

不知道怎麼填，可以回選單輸入 m0，套用入門範例：
  只選目前可用的一隻腳 → 從現在的位置小轉 +5°。
  保持 3 秒、速度上限 10°／秒、出力上限 80、加速度 10°／秒²。
  這些是程式的入門起點，實際是否到位仍由回讀檢查。

四種動作怎麼選：
  小轉一下：從現在轉幾度。先用 +5；反方向填 -5。
  移到角度：以校正零點為基準，0 是回到零點。先了解零點再使用。
  按速度旋轉：先用 5°／秒，轉一整圈約 72 秒；負數是反方向。
  按相位旋轉：先對齊再一起轉。0 與 0 同相，0 與 180 相差半圈。
    想維持固定相位差，各腳速度要相同；對齊時可能先轉半圈。

填數字時：直接 Enter 沿用畫面顯示的值，可能是你上次儲存的設定。
  「入門建議」是參考起點；「可填範圍」只是程式允許的範圍。
  第一次先跳過 c1、m9。網路位址已填好，出力與加速度也有預設。

怎麼停：校正／動作中按 Q、空白鍵、Esc 或 Ctrl+C，會停止並嘗試關電，不用 Enter。
  選 x：關電並完成原生服務收尾，留在選單。選 0：同樣收尾後離開。
  正式控制台選 b 只離開監看；背景控制者、動作與錄製不會因此結束。
  正常動作結束會關馬達電源，保留感測器供電，方便再調整。

完整步態（正式控制台，與 Windows 共用）：
  1 建立通訊 → 2 開啟動力 → 3 Calibration → 4 Standing → 5 Tripod。
  s 只停止動作，保留電源；e 急停；reset 急停復歸並保持關電。
  log 查看原生進度與第一個錯誤。若只想操作一隻腳，用 m1 → m2。
''')


def stop_requested():
    return stop_keys.requested()


def choose(prompt, choices, default=None):
    while True:
        value = ask(prompt+'（q 取消）', default).lower()
        if value == 'q':
            raise Cancelled('已取消設定')
        if value in choices:
            return value
        say('請選 '+ '、'.join(choices)+'；前面填的內容仍保留。')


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


def print_status(status):
    bridge = '未啟動' if not status['bridge_count'] else ('已啟動' if status['bridge_count']==1 else '重複！')
    if status.get('status_read_deferred'):
        bridge = '原生操作處理中，暫緩讀取（不表示程序不存在）'
    relay = {None:'未知（沒有新回讀）', True:'已開啟', False:'已關閉'}[status['relay_on']]
    say(f"連線程式（Bridge）：{bridge}｜腳位置：{'有新資料' if status.get('sensor_valid', status['motor_fresh']) else '尚無有效位置'}｜馬達電源：{relay}")
    if status['voltage'] is not None:
        say(f"電源板 CH7 讀值 {status['voltage']:.1f} V（升壓後的電壓需另測）")
        if status['relay_on'] is False:
            say('動力繼電器回報關閉。CH7 接近零時，電源板輸入端仍可能有電。')
    if status['writers']:
        say('目前的馬達控制程式：'+', '.join(status['writers']))
    say('感測器供電：'+('已開啟' if status['sensors_on'] else
        ('未完整開啟' if status['power_fresh'] else '未知（沒有新回讀）')))
    say(leg_feedback(status))
    if status.get('problem'):
        say('回讀問題：'+status['problem'])
    if status.get('shared_panel'):
        say('最近原生操作（啟動不等於完成）：')
        for item in status.get('operations', [])[:5]:
            say(f'  {item["action"]}：{item["status"]}｜{item["request_id"]}')
            message = item.get('operator_message') or item.get('reason')
            if message:
                if 'opposite encoder travel:' in message:
                    message = friendly_error(message) + ' 重連通訊不會修正此異常，請先停止並關電。'
                say('    '+message)


def print_leg_status(site):
    say('\n腳的狀態（共用設定；可用不代表正在通電）')
    for index, (leg, position) in enumerate(zip(LEGS, ('左前','左中','左後','右前','右中','右後')), 1):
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


def recent_recordings(root, state, *, standalone=False):
    from .recording_history import browse

    def draw(text):
        clear_panel()
        say_panel(text)

    return browse(root, state, ask, draw, standalone=standalone)


def menu(runtime, settings, settings_path, demo=False):
    from .fpga_view import Dashboard
    from .experiment import RecorderMenu
    job = operator_tools.ToolJob()
    def resolve():
        response=runtime.read('DiagnosticStatus')
        if response.get('exit_code') and 'DiagnosticStatus' not in getattr(runtime,'panel_capabilities',()):
            # A v7.5 owner already supplied a verified target in the menu snapshot.
            info=getattr(runtime,'last_discovery',{})
        else:
            info=(response.get('data') or {}).get('discovery') or {}
        if not info.get('ip') or info.get('state') not in ('ready','identified'):
            raise RuntimeError(info.get('message','等待已驗證的 sbRIO 位址'))
        return info['ip']
    root=Path(settings_path).parent if demo else Path.home()/'rinbo_logs'
    job.fpga=Dashboard(resolve,root,demo)
    job.record=RecorderMenu()
    try:
        return _menu(runtime, settings, settings_path, demo, job)
    finally:
        job.fpga.close()
        job.record.pool.shutdown(wait=False)
        job.close()


def _menu(runtime, settings, settings_path, demo, job):
    site = runtime.check()
    # Keep a structurally valid preference even with every leg disabled. A
    # blocked selection remains visible until the operator changes it; never
    # silently switch a previously selected physical leg.
    fallback = default_plan(site['disabled_legs']) if site['enabled_legs'] else default_plan()
    plan = settings.get('plan', fallback)
    try:
        validate_plan(plan)
    except ValueError:
        say('上次動作格式無法使用，已載入小角度範例；執行前仍需確認。')
        plan = fallback
    ip = settings.get('ip', DEFAULT_SBRIO_IP)
    jetson = settings.get('jetson_ip', DEFAULT_JETSON_IP)
    port = settings.get('port', 50051)
    shared = getattr(runtime, 'shared_panel', False)
    page = 'main'
    ref_recording = False
    record_preset = None
    def choose_recording(action):
        import termios
        if record_preset is not None: return record_preset
        if not sys.stdin.isatty(): return False
        fd=stop_keys.fd
        if fd is not None:
            old=termios.tcgetattr(fd)
            termios.tcsetattr(fd,termios.TCSANOW,stop_keys.saved)
        try:
            while True:
                if ref_recording and action=='Tripod':
                    answer=ask('RSLIPref 獨立錄製　[y] Orin　[d] 雙端\n'
                               '[Enter / q] 取消追軌　[e] 急停\n選擇').lower()
                    if answer in ('','n','0','否','不要'):
                        raise Cancelled('已取消 R-SLIP，未啟動追軌')
                else:
                    answer=ask('這次'+LABELS.get(action,action)+'要錄資料嗎？\n'
                               '[d] 雙端 Orin＋sbRIO（查換向）　[y] 只錄 Orin\n'
                               '[Enter] 不加錄製　[q] 取消測試　[e] 急停\n選擇').lower()
                if answer=='d': return 'dual'
                if answer in ('y','1','是','要'): return True
                if answer in ('','n','0','否','不要'): return False
                if answer in ('e','x','s'):
                    runtime.run_action({'e':'EmergencyStop','x':'Stop','s':'StopMotion'}[answer],wait=False,cancellable=False)
                    raise Cancelled('已送出停止要求，已取消這次測試')
                if answer=='q': raise Cancelled('已取消測試')
        finally:
            if fd is not None: termios.tcsetattr(fd,termios.TCSANOW,old)
    def prepare_robot():
        """One typed consent, then the same native actions as 1, 2, 3, 4.

        Native admission still decides every step. The first step that does not
        report its own success ends the sequence; nothing is ever retried.
        """
        nonlocal record_preset
        state = runtime.panel_status() or {}
        if state.get('emergency_latched') or state.get('stop_blocked'):
            raise ValueError(next_hint(state))
        epoch = state.get('controller_epoch')
        latest = next((r for r in state.get('operations') or [] if r.get('controller_epoch') == epoch), {})
        if latest.get('action') in ('Tripod','RLStart') and latest.get('status') in (*PENDING,'ready','holding'):
            raise ValueError('步態或 RL 還在執行。先輸入 s 停妥，再輸入 ready。')
        clear_panel()
        say('【一鍵準備】通訊 → 動力 → 校正 → 站立，依序做完。\n'
            '校正與站立時，六隻腳會自己轉動。開始前請確認：\n'
            '  機身已架空固定，手和線都離開腳，有人守著急停。\n'
            '任何一步沒成功就停在那一步，不會自動重試。\n'
            '進行中按空白鍵或 Q：停止並關電。\n')
        answer = ask('要錄資料嗎？選了就開始\n'
                     '[d] 雙端錄製（可查倒轉）　[y] 只錄 Orin　[n] 不錄\n'
                     '[Enter] 取消　[e] 急停\n選擇').lower()
        if answer in ('e','x','s'):
            runtime.run_action({'e':'EmergencyStop','x':'Stop','s':'StopMotion'}[answer],wait=False,cancellable=False)
            raise Cancelled('已送出停止要求，沒有開始準備')
        if answer not in ('d','y','n'):
            raise Cancelled('已取消，沒有上電也沒有動作')
        def settle(sensors):
            # Watch the stop keys between steps too, and never start a motion on stale
            # readback. Encoder values are only valid once PowerOn has fed the sensors.
            deadline = time.monotonic()+5
            good = 0
            while good < 3:
                if runtime.cancel():
                    runtime.run_action('Stop', cancellable=False)
                    raise Cancelled('已停止並關電')
                now = runtime.panel_status() or {}
                good = good+1 if (now.get('motor_fresh') and now.get('power_fresh') and
                                  (not sensors or now.get('sensor_valid', True))) else 0
                if good < 3 and time.monotonic() >= deadline:
                    raise RuntimeError('等不到穩定的感測回讀，這一步沒有開始。')
                time.sleep(.2)
        def run(action, *accepted):
            reply = runtime.run_action(action)
            if reply.get('status') not in accepted:
                raise RuntimeError(STATUS.get(reply.get('status'), str(reply.get('status'))))
        steps = (('建立通訊', lambda: runtime.ensure_connected(ip, port, jetson)),
                 ('開啟動力', lambda: run('PowerOn', 'completed', 'already_satisfied')),
                 ('校正', lambda: run('Calibration', 'completed', 'already_satisfied')),
                 ('站立', lambda: run('Standing', 'holding', 'already_satisfied')))
        record_preset = {'d':'dual','y':True,'n':False}[answer]
        try:
            with stop_keys:
                for index, (name, action) in enumerate(steps, 1):
                    say(f'\n【{index}／4 {name}】')
                    try:
                        if index > 1:
                            settle(sensors=index > 2)
                        action()
                    except Cancelled:
                        raise
                    except (ValueError, RuntimeError, OSError) as exc:
                        return (f'未完成：停在第 {index} 步「{name}」。{friendly_error(str(exc))}\n'
                                '後面的步驟沒有執行，也沒有自動重試。log 看原因，x 關電。')
        except (KeyboardInterrupt, SystemExit):
            # run_action already stops its own action; this covers the gap between steps.
            runtime.run_action('Stop', cancellable=False)
            raise
        finally:
            record_preset = None
        return '一鍵準備完成，站立保持中。5 Tripod，s 停動作，x 關電。'
    if shared:
        runtime.choose_recording=choose_recording
        runtime.set_target(ip, port, jetson)
    preference_target = (ip, jetson, port)
    def save_preferences(candidate=None, target=None):
        nonlocal preference_target
        new_ip, new_jetson, new_port = target or preference_target
        try:
            atomic_json(settings_path, dict(ip=new_ip, jetson_ip=new_jetson, port=new_port,
                                           plan=plan if candidate is None else candidate))
            preference_target = (new_ip, new_jetson, new_port)
        except OSError as exc:
            raise RuntimeError(f'設定無法儲存，這次動作／網路修改未套用，原設定保留。請檢查 {settings_path}：{exc}') from exc
    last_run = None
    workshop = False
    workshop_site = None
    history = []
    wire_directions, wire_results = {}, {}
    wire_log = wiring.session_path(Path(settings_path).parent if demo else Path.home()/'rinbo_logs')
    wire_saved = wire_error = None
    def persist_wiring(before):
        # Never let a failed report write crash the panel or stop handling.
        nonlocal wire_saved, wire_error
        if wire_results == before:
            return
        try:
            wire_saved = wiring.save_results(wire_log, wire_results, runtime.site()['hash'])
            wire_error = None
        except Exception as exc:
            wire_error = f'注意：接線紀錄未能自動存檔（{exc}）；停止鍵與面板操作不受影響。'
            say(wire_error)
    wire_leg = wire_pending = None
    connection_id = None
    def apply_plan(candidate):
        nonlocal plan, last_run, page
        save_preferences(candidate)
        if candidate != plan:
            history.append(copy.deepcopy(plan))
            del history[:-20]
        plan = copy.deepcopy(candidate)
        last_run = None
        if shared:
            page = 'manual'
    def show_tripod():
        from .tripod_monitor import render, watch
        target = ((site or {}).get('parameters') or {}).get('rinbo_tripod_rslip', {}).get('target_ratio')
        def draw(screen):
            clear_panel()
            say_panel(screen)
        if sys.stdin.isatty():
            job.fpga.start()
            watch(runtime, target, draw, directions=job.fpga.directions)
        else:
            say_panel(render(runtime.read('TripodStatus')['data'], target))
    extra_view = None
    last_result = '尚未從本終端執行動作。'
    say('1～7 與前版相同。輸入 h 看步驟；執行等待中 Q／空白／Esc／Ctrl+C 停止並關電。' if shared else
        '只用編號即可操作：2 選腳與動作 → 3 執行。9 有常用動作範例。')
    if not shared:
        say(f'設備：sbRIO {ip}:{port} → Jetson {jetson}')
    while True:
        record_preset = None
        try:
            site = runtime.site()
            if workshop and workshop_site != site['hash']:
                workshop = False
                last_result = '現場設定已變更，已回到一般模式；選 m8 可重新開啟現場調機。'
            if last_run is not None and last_run[1] != site['hash']:
                last_run = None
        except (ValueError, RuntimeError, OSError) as exc:
            site = None
            last_run = None
            workshop = False
            last_result = '腳的名單暫時無法讀取：'+str(exc)
        try:
            if page == 'gait' and hasattr(runtime, 'connection_status'):
                snapshot = runtime.connection_status()
            else:
                snapshot = runtime.panel_status()
            if connection_id:
                result = next((r for r in (snapshot or {}).get('operations', [])
                               if r['request_id'] == connection_id), None)
                if result and result['status'] not in ('started','accepted','running'):
                    last_result = (result.get('operator_message') or result.get('reason') or
                                   ('通訊已就緒。' if not result['exit_code'] else '通訊未完成，輸入 log 查看原因。'))
                    connection_id = None
            info = (snapshot or {}).get('discovery') or {}
            if info.get('ip'):
                runtime.last_discovery=info
                ip, jetson = info['ip'], info['local_ip']
        except (ValueError, RuntimeError, OSError) as exc:
            snapshot = None
            last_result = '回讀檢查未完成：'+str(exc)
        repeat = bool(last_run is not None and last_run[0] == plan and snapshot
                      and snapshot['bridge_count'] == 1 and not snapshot['writers']
                      and snapshot['sensors_on'] and snapshot.get('sensor_valid', snapshot['motor_fresh']) and snapshot['power_fresh'])
        if shared:
            clear_panel()
            say_panel(native_dashboard(site, snapshot, last_result, demo=demo, plan=plan,
                                 workshop=workshop, page=page, detail=extra_view is not None,
                                 wire_leg=wire_leg, wire_pending=wire_pending if site and wire_pending and wire_pending[0] == site['hash'] else None))
        else:
            say(dashboard(site, plan, snapshot, last_result, repeat, demo,
                          target=f'sbRIO {ip}:{port} → Jetson {jetson}', workshop=workshop))
        # Keep the requested details nearest the next input prompt instead of
        # immediately scrolling them away behind a newly printed dashboard.
        if extra_view == 'status':
            if snapshot is not None:
                print_status(snapshot)
                if shared:
                    say('原生服務：'+snapshot.get('controller_version','未知'))
                    if site:
                        say(f'現場設定 revision {site.get("revision","未知")}｜hash {site.get("hash","未知")}')
            else:
                say('目前無法取得回讀；選 1 檢查連線。')
            say(f'本次詳細日誌：{getattr(runtime, "diagnostic_log_path", runtime.log_dir)}')
        elif extra_view=='link':
            d=(snapshot or {}).get('discovery') or {}
            say('sbRIO 身分　'+(d['ip']+' 已驗證' if d.get('state') in ('ready','identified') else '待確認'))
            ssh_port = d.get('ssh_port_open')
            say('SSH 連接埠 22　'+{True:'可連線', False:'未連通', None:'待確認'}[ssh_port])
            say('Core '+str(d.get('port', port))+'　'+str(d.get('message','暫無資料')))
            say('FPGA session　'+job.fpga.session+'　輸入 fpga 可查看即時暫存器')
            say('Bridge　'+str((snapshot or {}).get('bridge_count','未知'))+
                ' 個　馬達回讀 '+('新鮮' if (snapshot or {}).get('motor_fresh') else '尚無新回讀')+
                '　電源回讀 '+('新鮮' if (snapshot or {}).get('power_fresh') else '尚無新回讀'))
        elif extra_view == 'help':
            if shared:
                say(short_help())
            else:
                beginner_help()
        elif extra_view == 'manual-help':
            beginner_help()
        elif extra_view == 'all':
            say(command_catalog())
        elif extra_view == 'tools':
            say('【工具箱】輸入分類或工具名，再按 Enter。')
            say('  [record] 錄製與網頁監看     [sensors] 感測器與故障診斷')
            say('  [config-tools] 設定與基準   [model-tools] 模型分析與回放')
            say('  [rec-status] 查看錄製狀態   [tool-log] 查看本終端工具輸出')
            say('  [tool-stop] 結束本終端工具；停止錄製用 rec-stop。')
            say('  離開面板會關閉本終端工具。需持續監看，可另開終端執行 ./robot.sh tools monitor。')
        elif isinstance(extra_view, tuple) and extra_view[0] == 'tool-group':
            say(operator_tools.catalog(extra_view[1]))
            say('輸入 t 編號或工具名即可使用。tool-log 查看結果；tool-stop 結束本終端工具。')
        elif extra_view == 'tool-log':
            say(job.report())
        elif isinstance(extra_view, tuple) and extra_view[0] == 'search':
            say(command_catalog(extra_view[1]))
        elif extra_view == 'plan':
            say('【完整逐腳計畫】\n'+describe(plan)+'\n只查看；m2 才執行。')
        elif extra_view == 'last':
            say('【本終端最近訊息】\n'+last_result)
        elif isinstance(extra_view,str) and extra_view in HELP_TOPICS:
            say(topic_help(extra_view))
        elif extra_view in ('operation','history'):
            try:
                say(runtime.operation_report(history=extra_view=='history'))
            except (ValueError, RuntimeError, OSError) as exc:
                say('本次回讀未完成：'+str(exc)+'；沒有重送動作。')
        elif isinstance(extra_view, tuple) and extra_view[0] == 'policy':
            say(policy_text(extra_view[1]))
        if page=='data' and job.record.job:
            say(job.record.message())
        elif getattr(runtime, 'stop_download_notice', '') and extra_view is None:
            say(runtime.stop_download_notice)
        refresh_tool = extra_view == 'tool-log' and job.running
        if shared and extra_view is not None:
            say_panel(panel_footer(detail=True, refresh_tool=refresh_tool))
        extra_view = None
        executing = False
        try:
            if (shared and sys.stdin.isatty() and snapshot and
                    ((snapshot.get('discovery') or {}).get('state')=='searching' or connection_id or
                     (page=='data' and job.record.job and not job.record.job.done()))):
                # Leave stdin in canonical mode; an entered command wins over a refresh.
                if not select.select([sys.stdin], [], [], .35)[0]:
                    continue
            choice = ask('輸入選項' if shared else '請選編號').lower()
            run_plan = None
            if shared:
                if choice in ('up', '回', '返回'):
                    page = {'trajectory_ref':'trajectory','trajectory_mixed':'trajectory',
                            'single':'gait', 'trajectory':'gait', 'wire_more':'wire',
                            'manual_more':'manual', 'policy_more':'policy',
                            'settings':'more', 'logs':'more'}.get(page, 'main')
                    continue
                if choice in ('u', 'single', '單腳倍率'):
                    page = 'single'
                    continue
                if choice in ('y', '軌跡'):
                    page = 'trajectory'
                    continue
                if page == 'single':
                    if choice.upper() in LEGS:
                        choice = 'single '+choice.upper()
                    elif choice.isdecimal() and choice != '0':
                        raise ValueError('請選腳名，例如 L2。整機操作請輸入 g。')
                if page == 'trajectory':
                    if choice in ('1','2'):
                        page = 'trajectory_mixed' if choice=='1' else 'trajectory_ref'
                        continue
                    if choice.isdecimal():
                        raise ValueError('請先選 1 或 2，選擇檔案不會啟動馬達。')
                    choice = {'v':'preview', 'run':'track'}.get(choice, choice)
                elif page in ('trajectory_ref','trajectory_mixed'):
                    cmd = 'ref' if page=='trajectory_ref' else 'track'
                    if choice in ('1','2','3','run'):
                        speed = {'1':'0.1','2':'0.25','3':'1','run':'0.1'}[choice]
                        choice = cmd+' '+speed
                    elif choice=='v':
                        choice = 'ref' if cmd=='ref' else 'preview'
                    elif choice.isdecimal():
                        raise ValueError('請選速度 1、2 或 3，按 up 回到檔案清單。')
                if page == 'data':
                    if re.fullmatch(r'sd(?:[+-]|t?[1-6])?',choice):
                        if demo:
                            last_result='【演練】不會連線或讀寫 SD 卡。'
                        else:
                            job.record.driver(ip,choice,job.fpga.folder)
                        continue
                    choice = {'v':'fpga', 'l':'link', 'n':'rec-start', 'c':'rec-status',
                              't':'rec-stop', 'r':'recent'}.get(choice, choice)
                if choice in ('recent', '最近錄製'):
                    page = 'data'
                    choice = recent_recordings(job.fpga.folder, Path(settings_path).parent)
                    if choice is None:
                        continue
                if choice == 'hall-turn' and not demo:
                    say('六腳架空量測｜ABAD 回位，主腳同時尋找兩次 Hall。停穩後清零。')
                    say('先完成通訊與開啟動力。請選 d 雙端錄製，其他選項不會啟動量測。')
                    say('等候時按空白鍵停止並關電。量測完成後自動關電。')
                    with stop_keys:
                        result = runtime.run_action('Calibration', data={'measure':'hall-turn'})
                    if result['status'] == 'completed':
                        runtime.run_action('Stop', cancellable=False)
                        last_result = '六腳 Hall 量測完成，已關電。資料頁輸入 recent 查看錄製。'
                    continue
                if choice in ('ready', '準備', '一鍵準備'):
                    page = 'gait'
                    last_run = None
                    workshop = False
                    last_result = prepare_robot()
                    if last_result.startswith('未完成'):
                        extra_view = 'last'
                    continue
                if choice in ('legcheck', '健檢'):
                    if demo:
                        last_result = '【演練】健檢會讀最近一場雙端錄製，列出各腳有沒有倒轉。'
                    else:
                        from .legcheck import report as leg_report
                        say('讀取最近一場雙端錄製…')
                        last_result = leg_report(job.fpga.folder, Path(settings_path).parent)
                    extra_view = 'last'
                    continue
                quick = re.fullmatch(r'(3|4|cali|stand)\s+([dyn])', choice)
                if quick and not (quick[1].isdecimal() and page.startswith(('wire','single','trajectory'))):
                    # Same action as the bare key; only the recording question is answered up front.
                    choice = quick[1]
                    record_preset = {'d':'dual','y':True,'n':False}[quick[2]]
                if choice == 'z':
                    choice = 'rec-export'
                if choice in ('tr','設倍率'):
                    value = ask('輸入 Tripod 或單腳測試要維持的 T ratio，例如 2；Enter 返回')
                    if not value or value.lower() == 'q':
                        continue
                    choice = value.lower() if value.lower() in ('s','x','e') else 'ratio '+value
                words = choice.split()
                if choice in ('i','data','資料'):
                    page='data'
                    continue
                if choice in ('fpga','encoder-view','fpga-start','fpga-stop'):
                    from .fpga_view import watch
                    page='data'
                    if choice=='fpga-start': last_result=job.fpga.begin()
                    elif choice=='fpga-stop': last_result=job.fpga.end()
                    else: watch(job.fpga,runtime,lambda message:(clear_panel(),say_panel(message)),ask)
                    continue
                if choice=='link':
                    state=snapshot or {}
                    discovered=state.get('discovery') or {}
                    extra_view='link'
                    last_result=('sbRIO '+str(discovered.get('ip','—'))+'　'+discovered.get('message','等待回報')+
                                 '。FPGA 是否持續更新請看 fpga；Bridge 回讀如下。')
                    page='data'
                    continue
                if choice in ('rec-start','rec-stop','rec-status','rec-export'):
                    page='data'
                    action=choice[4:]
                    name=ask('實驗名稱','experiment') if action=='start' else None
                    if demo:
                        last_result='【演練】原生記錄器 '+action
                    else: job.record.launch(action,name)
                    continue
                if choice=='align':
                    from .cycle_file import align
                    last_result=align(Path(settings_path).parent,runtime.site(),ask,say)
                    extra_view='last'
                    continue
                if choice in ('preview','軌跡預覽','ref'):
                    from .cycle_file import samples, PERIOD, LEGS as CYCLE_LEGS, RSLIP, table_label
                    rows=samples(RSLIP if choice=='ref' else 'mixed606')
                    title=table_label(RSLIP if choice=='ref' else 'mixed606')
                    last_result=(f'{title}　{len(rows)} 筆／週期 {PERIOD:.6f} 秒\n'
                                 '相對 Standing 的起始角度\n'+
                                 '\n'.join('　'.join(f'{CYCLE_LEGS[i]} {math.degrees(rows[0][i+1]):+.2f}°'
                                     for i in group) for group in (range(3),range(3,6))))
                    extra_view='last'
                    continue
                if words and words[0] in ('single','track','track-cad','ref'):
                    from .cycle_file import RSLIP, table_label
                    if words[0]=='ref':
                        if len(words)!=2:
                            raise ValueError('請輸入 ref 0.1、ref 0.25 或 ref 1')
                        speed=float(words[1])
                        if not 0<speed<=1: raise ValueError('速度倍率須大於 0 且最多 1')
                        selection=dict(cycle=RSLIP,speed=speed)
                    elif words[0]=='single' and len(words)==2 and words[1].upper() in LEGS:
                        selection=dict(leg=words[1].upper())
                    elif words[0] in ('track','track-cad') and len(words)<=2:
                        speed=float(words[1]) if len(words)==2 else .1
                        if not 0<speed<=1: raise ValueError('速度倍率須大於 0 且最多 1')
                        selection=dict(cycle='mixed606-cad' if words[0]=='track-cad' else 'mixed606',speed=speed)
                    else: raise ValueError('輸入 single L2 或 track 0.1')
                    if not demo and 'DiagnosticStatus' not in runtime.panel_capabilities:
                        raise RuntimeError('新增步態需要常駐面板 v7.6，請在設備停妥後載入新版。')
                    if 'leg' in selection:
                        leg = selection['leg']
                        if site and leg in site.get('disabled_legs', []):
                            raise ValueError(f'{leg} 已屏蔽，請選其他腳。')
                        say(f'本次單腳測試　{wiring.POSITIONS[leg]} {leg}，其他五個主馬達停用。')
                    else:
                        if not demo and selection['cycle']=='mixed606-cad':
                            from .cycle_file import alignment
                            alignment(Path(settings_path).parent, runtime.site())
                        reference = '實測 CAD 零位' if selection['cycle']=='mixed606-cad' else 'Tripod 站姿為零度'
                        title = table_label(selection['cycle'])
                        if selection['cycle']==RSLIP:
                            say('RSLIPref 每場獨立錄製，請選 y 或 d。略過錄製會取消追軌。')
                        say(f"本次檔案追蹤　{title}，{reference}，速率 {selection['speed']:g} 倍。")
                    ref_recording = selection.get('cycle')==RSLIP
                    try:
                        runtime.run_action('Tripod',data=selection,wait=False)
                    finally:
                        ref_recording = False
                    page='gait'
                    show_tripod()
                    continue
                if choice in ('live','步態監看'):
                    page = 'gait'
                    show_tripod()
                    continue
                if words and words[0] in ('ratio','倍率'):
                    params = (site or {}).get('parameters', {}).get('rinbo_tripod_rslip', {})
                    if len(words) == 1:
                        last_result = f'目標 T ratio 為 {params.get("target_ratio","未知")}。輸入 ratio 2 可修改。'
                    elif len(words) == 2:
                        value = float(words[1])
                        if not 0 < value <= params['start_ratio']:
                            raise ValueError(f'目標倍率必須大於 0 且不超過起步倍率 {params["start_ratio"]:g}。')
                        runtime.run_action('SetTripodRatio', data={'target_ratio':value}, cancellable=False)
                        last_result = f'已儲存。下次 Tripod 或單腳測試會降到 T ratio {value:g}，然後保持。'
                    else:
                        raise ValueError('請輸入 ratio 加上一個數字，例如 ratio 2。')
                    if page != 'single':
                        page = 'gait'
                    continue
                if len(words) == 2 and words[0] in ('j', 'k'):
                    choice = ('試 ' if words[0] == 'j' else 'abad ')+words[1]
                if choice in ('w', 'wire', '接線'):
                    if choice != 'w' or page != 'wire_more':
                        wire_leg = wire_pending = None
                    page = 'wire'
                    continue
                if choice in LIVE_ENCODERS:
                    # Read-only live table of all 12 encoders; never moves anything.
                    from . import encoder_live
                    state = snapshot or {}
                    if not state.get('sensors_on') and state.get('relay_on') is False:
                        try:
                            with stop_keys:
                                runtime.wiring_action('WireSense')
                        except (ValueError, RuntimeError, OSError) as exc:
                            say('感測器未能開電：'+str(exc))
                    last_result = encoder_live.watch(runtime, lambda text: (clear_panel(), say_panel(text)), ask)
                    continue
                if choice in wiring.GUIDED:
                    page = 'wire'
                    wire_pending = None
                    if not (snapshot and snapshot.get('motor_fresh') and snapshot.get('power_fresh')):
                        raise ValueError('通訊未就緒：先輸入 connect 建立通訊，再輸入 wire-all。')
                    executing = True
                    last_run = None
                    workshop = False
                    clear_panel()
                    say('全部接線引導　依序 L1 L2 L3 R1 R2 R3，每個關節先主腳 +5°、再側擺 +20 刻度。\n'
                        '每次試動前都要按 Enter；動作中 Q、空白或 Esc 停止並關電；提示時 s／x／e 可停止。')
                    last_result = wiring.guided(runtime, ask, say, stop_keys, wire_directions, wire_results, persist_wiring)
                    last_result += ('\n'+wire_error if wire_error else
                                    f'\n已自動存檔：{wire_saved}' if wire_saved else '')
                    extra_view = 'last'
                    continue
                if page.startswith('wire'):
                    if choice in ('其他', 'v') and wire_leg:
                        page = 'wire_more'
                        continue
                    if choice.upper() in LEGS or choice in ('1','2','3','4','5','6'):
                        wire_leg = wiring.single_leg(choice, {'disabled_legs': []})
                        wire_pending = None
                        page = 'wire'
                        continue
                    if choice.isdecimal() and choice != '0':
                        raise ValueError('選腳請填 1～6；整機操作請輸入 g。')
                    if choice in ('ok', '相符', 'bad', '異常') or choice.startswith(('看到 ', 'saw ')):
                        before = dict(wire_results)
                        try:
                            last_result = wiring.observation(choice, wire_pending, runtime.site()['hash'], wire_results)
                        finally:
                            persist_wiring(before)
                        if wire_error:
                            last_result += '\n'+wire_error
                        wire_pending = None
                        continue
                    if wire_leg and choice in ('+', '調', 'delta'):
                        main_axis = choice == '+'
                        clear_panel()
                        say(f'接線快測  /  {wiring.POSITIONS[wire_leg]} {wire_leg}')
                        value = ask(f'{wire_leg} '+('主腳相對角度（±3～90°）' if main_axis else '側擺相對刻度（±3～200）')
                                    +'，輸入後試動，Enter 返回')
                        if value.lower() in ('', 'q'):
                            continue
                        choice = ('試 ' if main_axis else 'abad ')+wire_leg+' '+value
                    choice = wiring.shortcut(choice, wire_leg)
                if choice.partition(' ')[0] in wiring.COMMANDS:
                    executing = True
                    last_run = wire_pending = None
                    workshop = False
                    page = 'wire'
                    before = dict(wire_results)
                    try:
                        last_result, wire_pending = wiring.operate(choice, runtime, ask, say, stop_keys, wire_directions, wire_results)
                    finally:
                        persist_wiring(before)
                    if choice.lower().split()[0] in ('接線結果', 'wire-status'):
                        last_result += ('\n'+wire_error if wire_error else
                                        f'\n已自動存檔：{wire_saved}' if wire_saved else '\n尚無結果，存檔會在第一筆結果後自動建立。')
                    elif wire_error and wire_results != before:
                        last_result += '\n'+wire_error
                    if wire_pending:
                        wire_leg = wire_pending[1].lstrip('s').upper()
                    else:
                        extra_view = 'last'
                    continue
                if choice:
                    wire_pending = None
                if choice in ('do', 'fav') or choice.startswith(('go ', 'do ')):
                    site = runtime.site()
                    run_plan = immediate_plan(choice, plan, site, Path(settings_path).with_name('motions.json'))
                    if run_plan is None:
                        continue
                    # Dispatch after public number translation below.
                    choice = 'go'
                if not choice and refresh_tool:
                    extra_view = 'tool-log'
                    continue
                if choice.startswith(('/', '／')):
                    extra_view = ('search', choice[1:].strip())
                    continue
                if choice in ('tools', '工具', '工具箱', 'tool-log'):
                    extra_view = 'tool-log' if choice == 'tool-log' else 'tools'
                    continue
                if choice in operator_tools.GROUPS:
                    extra_view = ('tool-group', operator_tools.GROUPS[choice])
                    continue
                if choice == 'tool-stop':
                    last_result = job.stop()
                    continue
                if choice in operator_tools.BY_KEY:
                    tool = operator_tools.BY_KEY[choice]
                    defaults = {'--master-addr': f'{ip}:{port}', '--local-ip': jetson}
                    if tool.key == 'health':
                        defaults['--duration'] = '60'
                    values = [setting_input(label+'（q 取消）', defaults.get(flag))
                              for flag, label in tool.fields]
                    last_result = job.start(tool, values, demo)
                    extra_view = 'last' if demo else 'tool-log'
                    continue
                choice = resolve_command(choice)
                if choice in ('main', 'm', 'p', 'logs', 'a', 'mmore', 'pmore', 'gait', 'more'):
                    page = {'main':'main', 'm':'manual', 'p':'policy', 'logs':'logs', 'a':'settings',
                            'mmore':'manual_more','pmore':'policy_more','gait':'gait','more':'more'}[choice]
                    continue
                if choice in ('all','plan','last') or choice in HELP_TOPICS:
                    extra_view=choice
                    continue
            if choice in ('0', 'q'):
                if shared:
                    # q／0 cut robot power: confirm so a stray key never drops power mid-run.
                    answer = ask('確定要關電並離開？輸入 y 確認，其他鍵取消（只離開不關電請用 b）')
                    if answer.lower() in ('y', 'yes', '是'):
                        runtime.safe_off()
                        return
                    # e／x／s typed here still act at once instead of being swallowed.
                    stop = resolve_command(answer.lower()) if answer.lower() in ('e', 'x', 's', '急停') else None
                    if stop is None:
                        last_result = '已取消離開，未關電。只離開不關電請用 b。'
                        continue
                    choice = stop
                else:
                    return
            if choice == 'b' and shared:
                say('已離開面板。原生實驗錄製可繼續；本終端的 FPGA 錄製已收尾。')
                return
            if choice == '':
                continue
            if choice == '1':
                if shared and not demo and sys.stdin.isatty():
                    reply = runtime.run_action('Communications', wait=False)
                    connection_id = reply['request_id'] if reply['status']=='started' else None
                    last_result = '正在建立通訊；可繼續使用選單，e 急停。' if connection_id else (
                        reply.get('operator_message') or reply.get('reason') or '通訊已就緒。')
                    continue
                say('\n第 1 步｜自動整理並檢查連線。會先正常停止可辨識的舊動作、整理過期紀錄；不會上電或啟動新動作。')
                with stop_keys:
                    print_status(runtime.reconnect(ip, port, jetson))
                say('通訊完成。w 檢查接線，g 操作整機。' if shared else
                    '連線檢查完成。接下來選 m1 設定動作；設定已確認就選 m2。')
                last_result = '連線檢查完成，已收到腳位置與電源資料。'
            elif choice == '2':
                site = runtime.site()
                updated = edit_plan(plan, site)
                apply_plan(updated)
                say('動作已儲存，尚未執行。\n'+describe(plan))
                say('接下來選 m2 看完整清單，再決定是否執行。')
                last_result = '動作設定完成，尚未執行。選 m2 執行。'
            elif choice in ('3', 'go'):
                executing = True
                site = runtime.site()
                if workshop and workshop_site != site['hash']:
                    workshop = False
                    last_run = None
                    say('現場設定已變更，這次先回到一般模式確認。')
                active_plan = run_plan if run_plan is not None else plan
                path = runtime.save_plan(active_plan, site)
                say('\n【1／5 連線】確認 sbRIO、Bridge 與新回讀；尚未上電。')
                with stop_keys:
                    runtime.ensure_connected(ip, port, jetson)
                calibrate = runtime.needs_calibration(path)
                repeat = not calibrate and (run_plan is not None or last_run == (active_plan, site['hash']))
                say('\n即將執行：\n'+describe(active_plan))
                if shared:
                    say('校正：'+runtime.calibration_reason)
                elif workshop:
                    say('校正：'+('只校正 '+' '.join(active_plan['legs']) if calibrate else '沿用所選腳的有效校正')
                        +'。'+runtime.calibration_reason)
                else:
                    say(execution_scope(active_plan, site, calibrate, runtime.calibration_reason))
                say('程式將開啟馬達電源。完成後關閉馬達電源、保留感測器供電。')
                if not repeat and not workshop:
                    say('確認機身已固定、腳可自由轉動。')
                if not repeat and not workshop and ask('輸入 1 開始執行；直接 Enter 取消（也接受 y／開始）') not in ('1', '開始', 'y', 'Y'):
                    say('已取消，沒有執行上電／校正／動作。')
                    last_result = '已取消執行，沒有開始動作。'
                    continue
                last_run = None
                if workshop:
                    say('現場調機：已按 m2 開始，本次不再詢問確認。')
                say('執行中按 Q、空白鍵、Esc 或 Ctrl+C 停止並關電；不用按 Enter。')
                with stop_keys:
                    runtime.execute(path, site['hash'], calibrate)
                if run_plan is None:
                    last_run = (copy.deepcopy(plan), site['hash'])
                    last_result = '動作完成，馬達電源已關閉。相同設定可選 m2 重做。'
                else:
                    last_result = '本次動作已完成，馬達電源已關閉。'
                say(last_result)
            elif choice == '4':
                last_run = None
                workshop = False
                okay = runtime.safe_off()
                response = getattr(runtime, 'last_response', None) or {}
                if shared and (response.get('data') or {}).get('completion_scope') == 'native_session_closed':
                    last_result = '本工作階段早已結束；目前未連線，沒有新的硬體供電回讀。'
                else:
                    last_result = '全部關電與收尾已確認。' if okay else '未確認關電成功，請查看原生原因。'
            elif shared and choice in ('16','17','18','19','20','21','22','28','30'):
                action = {'16':'PowerOn','17':'Calibration','18':'Standing','19':'Tripod',
                          '20':'StopMotion','21':'EmergencyStop','22':'ResetEmergency',
                          '28':'RLStart','30':'RLNormalStop'}[choice]
                if action == 'Tripod' and sys.stdin.isatty():
                    page = 'gait'
                    runtime.run_action(action, wait=False)
                    show_tripod()
                    last_result = '已回到整機選單。輸入 live 可再看步態。'
                    continue
                if action in ('PowerOn','Calibration','Standing','Tripod','RLStart'):
                    say('執行等待中：Q／空白／Esc／Ctrl+C 停止並關電。')
                with stop_keys:
                    reply = runtime.run_action(action, cancellable=action not in ('StopMotion','EmergencyStop'))
                last_result = ({'ready':'RL 接管就緒；按 7 送前進命令，s 停止。',
                                'running':'動作已啟動；log 查看進度，s 正常停止。',
                                'holding':'站立就緒；5 Tripod 或 6 Policy 接管，s 停止。'}.get(reply['status'])
                               or native_message(reply.get('operator_message') or '') or reply.get('reason')
                               or f"{LABELS[action]}：{STATUS.get(reply['status'], reply['status'])}")
                if action in ('StopMotion','EmergencyStop','ResetEmergency'):
                    last_run = None
                    workshop = False
            elif choice == '5':
                extra_view = 'status'
                continue
            elif shared and choice == 'models':
                from .policy_model_menu import wizard
                page='policy'
                last_result=wizard(ask,say,demo=demo)
            elif shared and choice in ('23','24'):
                page = 'policy'
                action = 'RLPrepare' if choice == '23' else 'RLStatus'
                reply = runtime.run_action(action, cancellable=False)
                last_result = 'Policy 狀態已讀回；以原生 ACK 與即時狀態顯示控制權。'
                extra_view = ('policy',reply)
                continue
            elif shared and choice in ('25','26'):
                page = 'logs'
                extra_view = 'operation' if choice == '25' else 'history'
                continue
            elif shared and choice == '27':
                from .encoder_calibration import wizard
                page = 'policy'
                last_result = wizard(runtime, Path(settings_path).parent, ask, say, demo=demo)
            elif shared and choice == '29':
                vx=float(ask('前進命令 vx（大於 0.10，最多 0.45）', 0.20))
                duration=float(ask('持續秒數（1～120）', 10))
                with stop_keys:
                    runtime.forward_policy(vx,duration)
                last_result='前進命令已結束；log 查看原生停止結果。'
            elif choice == '8':
                workshop = False
                last_result = manage_legs(runtime)
                # Mask changes are committed separately by the native tool.
                # A preference-write failure must not claim to undo that mask.
                try:
                    save_preferences()
                except RuntimeError as exc:
                    say('屏蔽名單以畫面重新讀取的結果為準；操作偏好另存失敗。'+str(exc))
            elif choice == '9':
                updated = choose_preset(plan, runtime.site())
                apply_plan(updated)
                last_result = '常用動作已套用，尚未執行。選 m2 執行。'
            elif choice == '10':
                updated = motion_library(Path(settings_path).with_name('motions.json'), plan, runtime.site())
                if updated is not None:
                    apply_plan(updated)
                    last_result = '已載入收藏動作，尚未執行。請查看本次動作，選 m2 執行。'
                else:
                    last_result = '已返回主畫面，目前動作保留。'
            elif choice == '11':
                apply_plan(quick_adjust(plan, runtime.site()))
                last_result = '快速調整已儲存。請查看本次動作，選 m2 才執行；選 m6 可復原設定。'
            elif choice == '12':
                if not history:
                    last_result = '沒有更早的動作設定。本次開啟後的修改，最多可復原 20 次。'
                    continue
                restored = copy.deepcopy(history[-1])
                save_preferences(restored)
                plan = restored
                history.pop()
                last_run = None
                last_result = '已復原上一份動作設定；實體位置、屏蔽名單與電源沒有改變。選 m2 才執行。'
            elif choice == '13':
                apply_plan(quick_power(plan, runtime.site()))
                last_result = f'出力上限已設為 {plan["max_pwm"]:g}。速度與時間保留；按 m2 執行。'
            elif choice == '15':
                from .motion_limits import edit_motion_limits
                edit_motion_limits(runtime, ask, say, numeric)
                last_run = None
                workshop = False
                last_result = '到位／追蹤限制已查看；下次啟動使用儲存的設定。'
            elif choice == '14':
                say('\n現場調機模式｜適合你在機器人旁連續調整與試動。')
                say('開啟後：主畫面按 m2 就開始，可能上電並校正所選腳；改參數或換腳後也不再多問一次。')
                say('改設定本身不會動；每次仍由你按 m2。Q 停止；關電、執行失敗、修改現場設定或重開會回到一般模式。')
                value = choose('1 開啟現場調機　2 一般模式　0 返回', ('1', '2', '0'))
                if value != '0':
                    checked_site = runtime.site()['hash'] if value == '1' else None
                    workshop = value == '1'
                    workshop_site = checked_site
                    last_result = ('現場調機已開啟：確認主畫面設定後，按 m2 直接開始。' if workshop else
                                   '已回到一般模式：新動作會先詢問確認。')
            elif choice == '6':
                say('面板會依目前網路辨認 sbRIO；這裡可設定初次使用的候選位址與通訊埠。')
                target = edit_network(ip, jetson, port, demo,
                                      lookup=lambda: runtime.panel_status().get('discovery',{}))
                save_preferences(target=target)
                if target != (ip, jetson, port):
                    last_run = None
                    workshop = False
                ip, jetson, port = target
                if shared:
                    runtime.set_target(ip, port, jetson)
                last_result = f'網路位址已儲存：sbRIO {ip}:{port}，Jetson {jetson}。'
            elif choice == '7':
                updated = edit_limits(plan, runtime.site())
                apply_plan(updated)
                say('限制已儲存，尚未執行；可選 m2 檢查動作。')
                last_result = '出力、加速度與速度上限已儲存。'
            elif shared and choice == 'help-manual':
                extra_view = 'manual-help'
                continue
            elif choice == 'h':
                extra_view = 'help'
                continue
            elif choice == 'r':
                site = runtime.site()
                updated = default_plan(site['disabled_legs'])
                validate_plan(updated, site['disabled_legs'])
                apply_plan(updated)
                say('已套用入門範例，只改設定，沒有執行動作。\n'+describe(plan))
                say('要修改選 m1；執行選 m2，會按需要校正本次選中的腳。')
                last_result = '已套用入門範例，尚未執行。'
            else:
                try:
                    updated = quick_plan(choice, plan, runtime.site()['disabled_legs'])
                except ValueError as exc:
                    # Unknown word: suggest only; the operator must type it themselves.
                    hint = shared and str(exc).startswith('請選選單項目') and suggest_command(
                        choice, (*operator_tools.BY_KEY, *operator_tools.GROUPS, *HELP_TOPICS,
                                 *wiring.COMMANDS, *wiring.GUIDED), page.startswith('wire'))
                    if hint:
                        raise ValueError(hint) from exc
                    raise
                apply_plan(updated)
                say('設定已更新，尚未執行。選 m2 執行。')
                last_result = '設定已更新，尚未執行。'
        except (Cancelled, KeyboardInterrupt):
            if executing:
                workshop = False
                last_run = None
            say('\n已取消目前操作。')
            last_result = '已取消目前操作。'
        except (ValueError, RuntimeError, OSError) as exc:
            if executing:
                workshop = False
                last_run = None
            last_result = '未完成：'+friendly_error(str(exc))
            say('\n'+last_result)
            say(f'詳細日誌：{getattr(runtime, "diagnostic_log_path", runtime.log_dir)}')


def main(argv=None):
    parser = argparse.ArgumentParser(prog='robot.sh', description='直接執行 ./robot.sh 開啟實機選單。',
                                     epilog='./robot.sh tools 可單獨使用錄製、監看、感測器、參數與模型工具。')
    parser.add_argument('--demo', action='store_true', help='純介面演練，不連線硬體，不產生校正紀錄')
    parser.add_argument('--check', action='store_true', help='只檢查安裝與現場設定，不初始化 ROS、不連線硬體')
    parser.add_argument('view', nargs='?', choices=['recent','sd'], help='recent 查本機錄製，sd 查 sbRIO SD 卡，均不啟動控制服務')
    args = parser.parse_args(argv)
    if args.view == 'sd':
        if args.demo or args.check:
            parser.error('sd 請單獨使用')
        from .driver_recording import standalone
        try:
            standalone()
        except (EOFError,KeyboardInterrupt):
            say('')
        except Exception as exc:
            say('無法取回 SD 資料。'+str(exc))
            return 1
        return 0
    if args.view == 'recent':
        if args.demo or args.check:
            parser.error('recent 請單獨使用')
        try:
            recent_recordings(Path.home()/'rinbo_logs', Path.home()/'.local/state/rinbo_control', standalone=True)
        except (KeyboardInterrupt, EOFError):
            say('')
        except OSError as exc:
            say(f'無法讀取錄製目錄：{exc}')
            return 1
        return 0
    if not args.demo and not args.check and not sys.stdin.isatty():
        parser.error('實機操作需要互動終端機；自動化檢查請用 --check，介面演練請用 --demo')
    if args.demo and args.check:
        parser.error('--demo 與 --check 請擇一使用')
    runtime = None
    temporary = tempfile.TemporaryDirectory(prefix='rinbo-demo-') if args.demo else None
    root = Path(temporary.name) if temporary else Path.home()/'.local/state/rinbo_control'
    settings_path = root/'settings.json'
    lock = None
    code = 0
    previous = {}
    def terminate(_signum, _frame):
        raise ConsoleExit
    try:
        root.mkdir(parents=True, exist_ok=True, mode=0o700)
        if args.demo:
            lock = (root/'console.lock').open('a')
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('已有一個操作台正在執行，請回到原本的視窗')
        if args.demo:
            from .demo import DemoPanelRuntime
            runtime = DemoPanelRuntime(root, say, stop_requested)
        elif args.check:
            runtime = Runtime(root, say, stop_requested)
        else:
            from .local_panel import PanelRuntime
            runtime = PanelRuntime(root, say, stop_requested)
        for sig in (signal.SIGTERM, signal.SIGHUP):
            previous[sig] = signal.signal(sig, terminate)
        if args.check:
            site = runtime.check()
            from .main_encoder import COUNTS_PER_TURN
            say(f'主腳 Hall 基準　360° = {COUNTS_PER_TURN:,.2f} 格')
            say('安裝檢查通過；沒有初始化 ROS 或連線設備。')
            say('目前禁用腳：'+(' '.join(site['disabled_legs']) or '無'))
            say(f"目前可用腳（{len(site['enabled_legs'])}/6）："+(' '.join(site['enabled_legs']) or '無'))
            return 0
        try:
            settings = load_settings(settings_path)
        except (ValueError, OSError) as exc:
            raise RuntimeError(f'無法讀取操作偏好：{exc}。請檢查 {settings_path}；未啟動硬體。')
        menu(runtime, settings, settings_path, args.demo)
    except (KeyboardInterrupt, EOFError, ConsoleExit):
        say('\n正在結束操作台 …')
    except Exception as exc:
        say('無法啟動／完成：'+friendly_error(str(exc)))
        say('請依上方第一個原因處理；沒有自動重送上電或動作。')
        code = 1
    finally:
        if runtime:
            try:
                if not runtime.close():
                    code = 2
            except Exception as exc:
                say('退出清理未完成，請確認實體電源：'+str(exc))
                code = 2
        if lock:
            lock.close()
        if temporary:
            temporary.cleanup()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return code


if __name__ == '__main__':
    raise SystemExit(main())

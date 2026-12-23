"""Compact, truthful presentation of native results. No hardware side effects."""
import difflib
import json
import re
from datetime import datetime
import math
import shutil

from .commands import ALIASES, TABLE, WORDS, rows as command_rows

LABELS = {'WireTest':'逐軸試動', 'WireSense':'感測電源', 'Communications': '建立通訊', 'PowerOn': '開啟動力', 'Calibration': '校正',
          'Standing': '站立', 'Tripod': 'Tripod', 'StopMotion': '正常停止動作',
          'Stop': '停止並關電', 'EmergencyStop': '急停', 'ResetEmergency': '急停復歸',
          'RLPrepare': '檢查 Policy', 'RLStatus': 'Policy 狀態',
          'RLStart': 'RL 接管', 'RLNormalStop': '停止 RL'}
STATUS = {'queued': '正在送出，尚未完成', 'accepted': '已接收，尚未完成', 'started': '已開始，尚未完成',
          'running': '執行中', 'native_done': '動作完成，正在收尾',
          'holding': '站立就緒，保持中', 'completed': '已完成', 'ready': 'RL 接管就緒',
          'already_satisfied': '原生判定無需重做', 'stopped': '已停止',
          'failed': '失敗', 'rejected': '未執行：原生拒絕',
          'state_unknown': '結果未知，請查回讀，不要重送',
          'not_sent': '未送出', 'unsupported': '此版本不支援'}
PENDING = {'accepted', 'started', 'running', 'native_done'}
MOTION = {'Calibration', 'Standing', 'Tripod', 'RLStart'}

# Public numbers describe the whole-robot sequence. The values are private dispatch
# IDs, so the original native action implementations do not change. Words match
# exactly: a partial hardware command is never guessed or expanded.
STEPS = {'1':'1', '2':'16', '3':'17', '4':'18', '5':'19', '6':'28', '7':'29'}
PAGES = {'main':'首頁', 'gait':'整機操作', 'single':'單腳 T ratio 測試', 'trajectory':'檔案軌跡',
         'data':'讀值與錄製', 'more':'更多功能', 'wire':'接線快測', 'wire_more':'接線設定與量測',
         'manual':'逐腳調機', 'policy':'RL / Policy', 'policy_more':'RL 工具', 'settings':'設定'}


def resolve_command(value):
    value = value.strip().lower()
    if value in STEPS:
        return STEPS[value]
    if value.isdecimal() and value != '0':
        raise ValueError('請用 1～7；逐腳用 m，設定用 a，關電用 x。all 可看全部功能。')
    return ALIASES.get(value, value)


WIRE_WORDS = ('ok', 'bad', 'saw', 'enc', 'senc', 'ccw')


def suggest_command(text, extra=(), wire=False):
    """Hint only, never executed: closest known command for a mistyped first word."""
    words = text.strip().lower().split()
    if not words or len(words[0]) < 3 or not words[0].isascii():
        return None
    known = {w for w in (*WORDS, *extra, *(WIRE_WORDS if wire else ()))
             if len(w) >= 3 and w.isascii()}
    match = difflib.get_close_matches(words[0], sorted(known), n=1, cutoff=.6)
    if not match or match[0] == words[0]:
        return None
    return f'看不懂「{text.strip()}」。你是不是要輸入 {" ".join([match[0], *text.split()[1:]])}？'


def native_message(text):
    """Translate menu references in native operator hints, never raw telemetry.

    Loaded native services may still speak v3 menu numbers. Named commands stay
    valid across versions; stored receipts and fault text remain untouched.
    """
    names = {'16':'on', '17':'cali',
             '18':'stand', '19':'tripod', '20':'stopmotion', '21':'estop',
             '22':'reset-estop', '23':'check', '24':'ps', '25':'log',
             '26':'hist', '28':'takeover', '29':'forward', '30':'stop-rl'}
    # Older services also print bare menu keys beside these exact action labels.
    for old, current in [('18 Standing', 'stand（站立）'), ('30 正常停 RL', 'stop-rl 正常停 RL'),
                         ('4 停止並關電', 'off 停止並關電'), ('24 查看狀態', 'ps 查看狀態'),
                         ('25 看原因', 'log 看原因')]:
        text = re.sub(r'(?<![\w.])' + old, current, text)
    return re.sub(r'((?:選擇|選|按下|按)\s*)('+'|'.join(names)+
                  r')(?=\s*(?:$|[。，、；！？,;!?]|送前進|接管|站立|校正|查看|停止|復歸|開啟動力))',
                  lambda m: m[1] + names[m[2]], text)


def next_hint(state):
    """Guidance only; native admission still checks every action prerequisite."""
    if state.get('emergency_latched'):
        return '急停鎖定：排除原因後輸入 reset 復歸；完成後仍保持關電。'
    if state.get('stop_blocked'):
        return '停止尚未確認：輸入 log 看原因，依原生提示處理。'
    epoch=state.get('controller_epoch')
    rows=[r for r in state.get('operations',[]) if epoch and r.get('controller_epoch')==epoch]
    active=next((r for r in rows if r.get('request_id')==state.get('active_operation') and state.get('active_operation')),None)
    if active:
        if active.get('action')=='Tripod':
            return 'Tripod 作業中：s 正常停止並保留動力。'
        if active.get('action')=='Standing' and active.get('status')=='holding':
            return '原生 Standing 保持中：5 啟動 Tripod，或 6 讓 Policy 接管。'
        return '原生作業處理中：log 看進度；s 停動作，x 關電。'
    if state.get('status_read_deferred'):
        return '原生處理中，回讀暫緩；Enter 更新，log 看進度。'
    if not (state.get('motor_fresh') and state.get('power_fresh')):
        return '回讀未就緒：1 建立通訊；若操作失敗，先用 log 看原因。'
    if state.get('relay_on') is False:
        return '動力已關閉：2 開啟動力，或 ready 一次做到站立。'
    if rows:
        row=rows[0]
        action,status=row.get('action'),row.get('status')
        if status in ('failed','rejected','state_unknown'):
            if action in ('Calibration','Standing') and re.search('opposite encoder travel|leg fell back|Hall stop drift',row.get('reason') or ''):
                return '腳的方向或零點不對：3 d 重新校正並錄製，再輸入 legcheck。先不要走 Tripod。'
            if (action=='RLStart' and 'requires current native Standing' in row.get('reason','') and
                    any(r.get('action')=='RLStart' and r.get('status')=='ready' for r in rows[1:])):
                return '可能重複接管：ps 確認原 Policy；仍就緒就按 7 前進。'
            return '最近操作未完成：log 查看原因，再決定下一步。'
        if action=='RLStart' and status in ('ready','already_satisfied'):
            return '最近紀錄：Policy 已接管；ps 確認目前狀態，7 送前進命令。'
        if action=='Standing' and status=='holding':
            return '最近紀錄：站立就緒；5 Tripod 或 6 Policy 接管，由原生再確認。'
        if action=='Calibration' and status=='completed':
            return '最近紀錄：校正完成；下一步 4 站立，由原生確認校正仍有效。'
        if status in PENDING | {'holding'}:
            return '最近作業仍在處理：log 確認進度，s 停動作。'
        if action in ('RLNormalStop','StopMotion') and status in ('completed','already_satisfied'):
            return '已停動作；Tripod 後 3 → 4，RL 正常停止後 4 → 6 → 7。'
    return '準備：3 校正 → 4 站立；或輸入 ready 一次做完。'


def short_help():
    return '\n'.join([
        '【操作說明】選一個主題，不會啟動馬達。',
        '  h1  第一次使用／Tripod',
        '  h2  RL 接管與前進',
        '  h3  換一個 Policy',
        '  h4  逐腳測試',
        '  h5  停止、離開、出錯時怎麼辦',
        '  h6  逐腳動作與快捷輸入',
        '  all 全部功能與指令',
        '每次只輸入一項，再按 Enter。',
        '完整說明書：docs/ROBOT_TERMINAL_QUICKSTART.md',
    ])


HELP_TOPICS = {
    'h1': ('第一次使用／Tripod', [
        '輸入 ready，確認後自動做完通訊、動力、校正、站立。',
        '也可以分開做：1 → 2 → 3 → 4，每一步等完成再輸入下一個。',
        '在校正與站立前，輸入 ratio 2 可設定目標倍率。',
        '站立就緒後：5 啟動 Tripod 與監看；s 正常停止，b 返回，live 再看。',
        'Tripod 停妥後：3 重新校正 → 4 站立。',
        '每次動作前選 d、y 或 n 決定錄不錄；直接按 Enter 是取消。',
        '結束使用：q 停止、關電並離開。']),
    'h2': ('RL 接管與前進〔固定架空〕', [
        '先完成 1 → 2 → 3 → 4，等站立就緒。',
        '6 接管，等「RL 接管就緒」；ps 查看控制權。',
        '7 前進；依序輸入速度與秒數，Enter 用預設值。',
        '預設是 0.20 m/s 命令、10 秒；不是實測走速。',
        's 正常停止；再試一次：4 → 6 → 7。',
        '目前僅固定架空；姿態與 ABAD 是假設。']),
    'h3': ('換 Policy', [
        '把新 .onnx 放進 ~/redrhex_models/incoming/。',
        'models → 1 匯入 → 選檔案 → 1 選用。',
        '若格式說明不足，依提示附上同名 .policy.json。',
        '舊 RL 正在執行：先 s 停妥，再 4 → 6 → 7。',
        'ps 看「本次已載入」；選新檔不會即時替換舊模型。',
        'models → 2 可切回舊版；models → 4 看診斷報告。']),
    'h4': ('逐腳測試', [
        '按 1 建立通訊。輸入「w」依腳位選，或「jog L2 +5」立即小轉。',
        'abad L2 +20 測側擺；「counts」看六隻腳的主馬達與 ABAD。',
        'dir L2 教順時針；「jog L2 cw 90」從現在的位置順轉。',
        '多腳計畫用 m1 選腳和動作 → m2 看完整計畫、執行。',
        'm3 有小角度／低速範例；m4 可存成收藏。',
        'plan 查看完整計畫；m5 到 m9 是調整工具。',
        'L2 +5：把計畫改成 L2 相對轉 5 度，尚未執行。',
        'm2 才執行；完成後會關電。',
        'h6 可查看四種動作與全部快捷輸入。']),
    'h5': ('停止／離開／故障', [
        's 正常停動作，保留動力；x 停止並關電。',
        'e 急停鎖定；排除原因後 reset 復歸。',
        'q 或 0：停止、關電、離開。',
        'b：只離開面板；動作和動力可能繼續。',
        '等待中和監看畫面不用按 Enter：s、x、e 意思相同，空白和 Esc 是關電。',
        '失敗先 log 看原因，再用 d 看通訊與 Hall。']),
    'h6': ('逐腳動作與快捷輸入', [
        '馬上動：jog L2 +5、jog L2 cw 90、abad L2 +20。最小範圍，不校正。',
        '執行一次、不改計畫：go L2 v 10。可能先校正。',
        '只改計畫，不會動：L2 +5 小轉；L2 a 90 移到角度；L2 v 10 每秒 10 度；L2 p 180 10 先對齊相位再轉。',
        '也只改計畫：time 5 秒數；pwm 30 出力上限；speed 20 速度上限；acc 20 加速度。',
        '改好後 plan 看內容，m2 才執行，完成後關電。',
        '小轉是從現在轉幾度；移到角度是以校正零點為準，可能大幅移動。',
        '相位旋轉：兩腳都填 0 是同步，0 和 180 相差半圈，速度要相同。',
        '範圍：小轉 ±30°，速度最多 90 度／秒，保持 1～60 秒。',
        'm8 現場模式開啟後，m2 不再詢問；關電、失敗、改設定或重開會回到一般模式。',
        'm6 可退回最近 20 份計畫；只改設定，不會讓腳倒退。']),
}


def topic_help(topic):
    topic = 'h6' if topic == 'help-manual' else topic
    title, steps = HELP_TOPICS[topic]
    return '\n'.join(['【'+title+'】', '']+[f'{i}. {step}' for i,step in enumerate(steps,1)])


def command_catalog(query=''):
    if query:
        from .operator_tools import catalog
        matches = [f'{group}　{keys} {text}' for group, keys, text in command_rows(query)]
        tools = catalog(query)
        return '\n'.join(['【指令搜尋】'+query, *(matches+[tools] if tools else matches)]
                         if matches or tools else ['【指令搜尋】'+query, '找不到相符指令。輸入 all 看全部功能。'])
    width = panel_width()
    lines = ['【全部功能】輸入 /關鍵字 可找指令，例如 /校正。']
    for group, items in TABLE:
        lines.append('◇ '+group)
        row = ' '
        for keys, text, _ in items:
            entry = f' {keys} {text}'
            if cell_width(row) > 1 and cell_width(row+' ｜'+entry) > width:
                lines.append(row)
                row = ' '
            row += (' ｜' if cell_width(row) > 1 else '')+entry
        lines.append(row)
    return '\n'.join(lines)


def brief(row):
    """Retain original status/fault; never infer completion from exit_code=0."""
    data = row.get('data') or {}
    reason = row.get('reason') or data.get('first_fault') or ''
    return dict(request_id=row.get('request_id'), action=row.get('action'),
                label=LABELS.get(row.get('action'), row.get('action')),
                status=row.get('status'), status_label=STATUS.get(row.get('status'), row.get('status')),
                exit_code=row.get('exit_code'), reason=reason,
                operator_message=row.get('operator_message') or data.get('operator_message') or '',
                updated_at_ns=row.get('updated_at_ns'), controller_epoch=row.get('controller_epoch'),
                controller_version=row.get('controller_version'))


def operation_detail(operation, events):
    """Only attribute raw lines when the matching admission boundary is present."""
    rid, action = operation.get('request_id'), operation.get('action')
    start = end = None
    for event in events:
        line = event.get('line', '')
        if not line.startswith('RSLIP_ACTION_STATUS='):
            continue
        try:
            item = json.loads(line.split('=', 1)[1])
        except ValueError:
            continue
        if item.get('request_id') == rid:
            if item.get('status') in ('started', 'accepted') and start is None:
                start = event['sequence']
            elif start is not None and item.get('status') not in PENDING:
                end = event['sequence']
                break
    if start is None:
        return dict(lines=[], phase='本次日誌起點不在記憶範圍；只顯示原生操作結果。',
                    calibration_note=None, scope='unavailable')
    rows = [e for e in events if e['sequence'] > start and (end is None or e['sequence'] < end)
            and e.get('kind') == action and not e.get('line', '').startswith(('RSLIP_ACTION_STATUS=', '{'))]
    lines = [r['line'] for r in rows]
    phases = {'SERVO_HOMING': '伺服定位', 'WAIT_SERVO': '等待伺服到位',
              'DC_SPINNING': '主馬達尋找 Hall 零點', 'DONE': '零位確認完成'}
    phase = ''
    for line in lines:
        for key, value in phases.items():
            if ('State: '+key) in line:
                phase = value
        if 'STANDING HANDOFF READY' in line:
            phase = '站立就緒，保持中'
    note = None
    if action == 'Calibration' and operation.get('status') == 'completed':
        note = '已完成原生歸零確認；校正不是每次都必須轉一圈。'
        # A transition marker at t=0 and a homed servo are evidence, not proof
        # that no physical motion occurred. Do not label the hardware tested.
        hall_at_start = set()
        entered = False
        first_tick = False
        for line in lines:
            if 'State: DC_SPINNING' in line:
                entered = True
            if entered and not first_tick:
                match = re.search(r'\b([LR][123]): Hall detected!', line)
                if match:
                    hall_at_start.add(match[1])
            if entered and 'DC_SPINNING |' in line:
                first_tick = True
        if hall_at_start:
            note = ('開始尋零時 '+ '、'.join(sorted(hall_at_start)) +
                    ' 已觸發 Hall，這些腳可能沒有明顯轉動；仍以原生歸零回讀判定完成。')
    return dict(lines=lines[-60:], phase=phase, calibration_note=note, scope='matched_request')


def compact_line(text, width=76):
    """Bound terminal cells (Chinese uses two), leaving the full result in last."""
    import unicodedata
    text=' '.join(str(text).split())
    result=''; cells=0
    for c in text:
        size=2 if unicodedata.east_asian_width(c) in ('W','F') else 1
        if cells+size>width-2:return result+'…'
        result+=c;cells+=size
    return result


def cell_width(text):
    import unicodedata
    return sum(2 if unicodedata.east_asian_width(c) in ('W','F') else 1 for c in text)


def panel_width():
    return max(24, min(90, shutil.get_terminal_size(fallback=(80, 24)).columns - 1))


def fit_lines(text, width):
    """Wrap full text by terminal cells, including CJK characters."""
    lines = []
    for line in text.split('\n'):
        while cell_width(line) > width:
            cut = 0
            cells = 0
            for c in line:
                size = cell_width(c)
                if cells + size > width:
                    break
                cells += size
                cut += 1
            gap = line.rfind(' ', 0, cut + 1)
            if gap > cut // 2:
                cut = gap
            lines.append(line[:cut].rstrip())
            line = '  '+line[cut:].lstrip()
        lines.append(line.rstrip())
    return '\n'.join(lines)


def panel_footer(*, detail=False, refresh_tool=False, width=None):
    width = width or panel_width()
    enter = ('Enter 更新工具／main 返回' if refresh_tool else 'Enter 返回') if detail else 'Enter 更新'
    return fit_lines('─'*min(64,width)+'\n[s] 停動作，保留動力   [x] 停止並關電   [e] 急停'
                     +'\n[q] 關電離開   [b] 只離開   '+enter, width)


def color_panel(text, *, enabled=False):
    if not enabled:
        return text
    def key(match):
        color = '31' if match[1] in ('e', 'x') else '36'
        return f'\033[1;{color}m{match[0]}\033[0m'
    lines = []
    for line in text.splitlines():
        if line.startswith('Rinbo') or line in ('想做什麼？', '要測哪隻腳？', '立即試動', '準備機器人', '站立就緒後', '執行動作', '編輯計畫',
                                                '看讀值', '錄製', '場次資料', '會轉動的量測'):
            line = '\033[1m'+line+'\033[0m'
        elif line.startswith('!'):
            line = '\033[1;31m'+line+'\033[0m'
        elif line.startswith('─'):
            line = '\033[2m'+line+'\033[0m'
        else:
            line = re.sub(r'\[([^\[\]]{1,18})\]', key, line)
            line = line.replace('動力 開啟', '\033[1;33m動力 開啟\033[0m')
        lines.append(line)
    return '\n'.join(lines)


def t_ratio(site):
    params = ((site or {}).get('parameters') or {}).get('rinbo_tripod_rslip', {})
    return str(params.get('target_ratio', '—'))


def native_dashboard(site, snapshot, last_result, *, demo=False, plan=None, workshop=False,
                     page='main', detail=False, width=None, wire_leg=None, wire_pending=None, track=None):
    from .wiring import POSITIONS
    width = width or panel_width()
    def columns(left, right=''):
        if not right:
            return '  '+left
        split = min(33, width//2, width-2-cell_width(right))
        if 2 + max(split, cell_width(left)+2) + cell_width(right) > width:
            return '  '+left+'\n  '+right
        return '  '+left+' '*max(2, split-cell_width(left))+right
    state = snapshot or {}
    relay = {True:'開啟', False:'關閉'}.get(state.get('relay_on'), '未知') if state.get('power_fresh') else '未知'
    v = state.get('voltage')
    voltage = f' CH7 {v:.2f} V' if state.get('power_fresh') and isinstance(v,(int,float)) and math.isfinite(v) else ''
    v0 = state.get('voltage_ch0')
    if state.get('power_fresh') and isinstance(v0,(int,float)) and math.isfinite(v0):
        voltage = f' CH0 {v0:.2f} V' + voltage
    link = ('處理中' if state.get('status_read_deferred') else
            '就緒' if state.get('motor_fresh') and state.get('power_fresh') else '未就緒')
    mask = site['disabled_legs'] if site is not None else None
    legs = '腳位未知' if mask is None else f'可用腳 {6-len(mask)}/6'
    title = PAGES.get(page, page)
    if page.startswith('wire') and wire_leg:
        title += '  /  '+POSITIONS[wire_leg]+' '+wire_leg
    # Beside a not-ready link, name the key that connects. On wire pages a bare
    # 1 selects leg L1, so those pages point to the named command instead.
    connect_key = 'connect' if page.startswith(('wire','trajectory','single')) else '1'
    if width < 52:
        heading = title+(' 〔演練〕' if demo else '')
        count = f'腳 {6-len(mask)}/6' if mask is not None else legs
        hint = f' [{connect_key}]連線' if link == '未就緒' else ''
        status = f'通訊 {link}{hint}  動力 {relay}{voltage}  {count}'
    else:
        heading = 'Rinbo  /  '+title+('　〔離線演練〕' if demo else '')
        hint = f' → [{connect_key}] 建立通訊' if link == '未就緒' else ''
        status = f'通訊 {link}{hint}   動力 {relay}{voltage}   {legs}'
    if voltage and cell_width(status)>width:
        lines = [heading, status.replace(voltage,''), voltage.strip()]
    else:
        lines = [heading, status]
    if state.get('command_lock'):
        lines.append('! '+state['command_lock'])
    elif link == '就緒' and state.get('sensor_valid') is False:
        lines.append('感測回讀無效，請檢查供電並重新校正' if state.get('sensors_on') else '感測已關閉，腳位暫不可用')
    discovery = state.get('discovery') or {}
    if discovery:
        label = discovery['message']
        if discovery.get('ip'):
            label += f"　{discovery['ip']}:{discovery['port']} ← {discovery['local_ip']}"
        lines.append(label)
    if mask:
        lines.append('屏蔽 '+'、'.join(mask))
    lines.append('─'*min(64,width))
    alert = state.get('emergency_latched') or state.get('stop_blocked')
    epoch = state.get('controller_epoch')
    current = [r for r in state.get('operations',[]) if epoch and r.get('controller_epoch')==epoch]
    failed = current and current[0].get('status') in ('failed','rejected','state_unknown')
    if alert:
        lines.append('! '+next_hint(state))
    if detail:
        return fit_lines('\n'.join(lines), width)
    if page == 'main':
        def task(key, description):
            return columns(key, description) if width >= 55 else '  '+key
        lines.extend(['想做什麼？',
            task('[g] 操作整機', '連線、上電、站立及行走'),
            task('[w] 動一隻腳', '馬上小轉或側擺，檢查接線'),
            task('[m] 多腳計畫', '先編好動作，再校正並執行'),
            task('[p] 模型控制', 'RL 接管與前進'),
            task('[i] 讀值與錄製', '即時編碼器、電源與場次資料'),
            task('[z] 打包最近錄製', '產生壓縮檔與筆電下載指令'),
            task('[a] 設定', '網路、屏蔽、限制與 T ratio'),
            task('[more] 更多功能', '結果、工具、說明與完整指令'),
            '', '直接試動　[j L2] 主腳 +5°　[k L2] 側擺 +20 刻度'])
    elif page == 'gait':
        lines.extend(['準備機器人',
            '  [ready] 一鍵準備：確認一次，1 到 4 依序做完',
            columns('[1] 建立通訊', '[2] 開啟動力'),
            columns('[3] 校正', '[4] 站立'),
            '站立就緒後',
            columns('[5] Tripod 三腳步態', '[6] RL 接管'),
            columns('[u] 單腳 T ratio 測試', '[7] RL 前進（固定架空）'),
            columns('[y] 依檔案走軌跡', '[live] 看倍率與停止原因'),
            columns('[r] 場次清單', '[legcheck] 看各腳有沒有倒轉'),
            '[tr] 設目標 T ratio　目前 '+t_ratio(site),
            '3、4、5 後加 d 直接雙端錄製，例如 3 d'])
    elif page == 'single':
        lines += ['架空機身。站立就緒後，選要出力的主腳。',
                  '其他五個主馬達停用。接著可選是否錄資料。', '']
        for i in range(1,4):
            def foot(side):
                leg = f'{side}{i}'
                return f'[{leg}] {POSITIONS[leg]}'+('（已屏蔽）' if mask and leg in mask else '')
            lines.append(columns(foot('L'),foot('R')))
        lines += ['', '[tr] 設目標倍率　[z] 下載最近錄製　[g] 回整機']
    elif page == 'trajectory':
        from .cycle_file import PERIOD, RSLIP, table_label
        for key, table, note in (('1','mixed606','RL 訓練軌跡，12/12 實驗使用'),
                                 ('2',RSLIP,'純 R-SLIP，A、B 組相差半個週期')):
            lines += [f'[{key}] {table_label(table)}'+('　← 已選' if table == track else ''), '    '+note]
        lines.append('')
        if track:
            lines += ['以 Standing 為零，先對位再加速。',
                      '[v] 預覽起始角度', *(columns(f'[run {speed:g}]', f'{note}　每圈 {PERIOD/speed:.3f} 秒')
                       for speed, note in ((.1,'慢速'),(.25,'慢速'),(1,'原速'))),
                      '速度可自訂，例如 run 0.5。']
            if track == RSLIP:
                lines.append('這個檔案每場都要錄製，選 y 或 d。')
        else:
            lines.append('先選 1 或 2。選檔不會啟動馬達。')
    elif page == 'data':
        lines.extend(['看讀值',
                      columns('[counts] 即時 12 路編碼器','[v] 位置、電壓與暫存器'),
                      columns('[d] 通訊、供電與 Hall'),
                      '錄製',
                      columns('[n] 開始錄製','[t] 結束錄製'),
                      columns('[c] 查看進度','動作前選 d 或 y 會自動錄'),
                      '場次資料',
                      '  [r] 場次清單：下載、健檢各腳、補取 sbRIO 資料',
                      columns('[z] 打包最近一場','[sd] SD 卡上的全部場次'),
                      '會轉動的量測',
                      columns('[hall-turn] 架空六腳量一圈','[r3] R3 單軸診斷')])
    elif page == 'more':
        lines.extend([columns('[log] 結果與紀錄', '[tools] 工具箱'),
                      columns('[h] 使用說明', '[all] 完整指令表'),
                      columns('[a] 設定', '輸入 /關鍵字 搜尋')])
    elif page.startswith('wire'):
        if not wire_leg:
            lines.append('要測哪隻腳？')
            for i, leg in enumerate(('L1','L2','L3')):
                right = 'R'+leg[1]
                left_label = f'[{i+1}] {POSITIONS[leg]}  {leg}'
                right_label = f'[{i+4}] {POSITIONS[right]}  {right}'
                lines.append(columns(left_label+(' ×' if mask and leg in mask else ''),
                                     right_label+(' ×' if mask and right in mask else '')))
            lines.extend(['','直接試動可輸入「jog L2」或「abad L2」。',
                          '[counts] 即時 12 路編碼器　[wire-status] 本次紀錄',
                          '[wire-all] 全部關節逐一引導'])
        elif page == 'wire_more':
            lines.extend(['主腳轉動', columns('[dir] 手轉教順時針', '[cw 90] 順轉 90°'),
                columns('[ccw 90] 逆轉 90°', '[+10] 相對轉 10°'),
                '側擺（ABAD）', columns('[a -20] 減少 20 刻度', '[to 2565] 到指定刻度'),
                '手動核對編碼器', columns('[enc] 主腳回讀', '[senc] 側擺回讀'),
                '[w] 返回快測'])
        else:
            lines.extend(['立即試動', columns('[j] 主腳轉 +5°', '[k] 側擺 +20 刻度'),
                columns('[+] 自訂主腳角度', '[delta] 自訂側擺刻度'),
                columns('[v] 順逆轉、定位、手轉檢查', '[counts] 即時編碼器'),
                '輸入腳名換腳，例如 R2。 [w] 腳位表',
                '[wire-all] 全部關節逐一引導'])
        if not wire_leg and link == '未就緒':
            lines.append('[connect] 建立通訊後可試動')
    elif page=='manual':
        lines.extend(['執行動作', columns('[m2] 執行目前計畫','[do] 設定後執行'),
                      columns('[fav] 執行收藏','[w] 只動一隻腳'),
                      '編輯計畫', columns('[m1] 編輯動作','[m3] 常用範例'),
                      columns('[m4] 管理收藏','[m6] 復原上一份'),
                      columns('[m5] 反轉、倍速、複製','[m0] 入門預設'),
                      columns('[m9] 出力、速度、加速度','[m7] 只調出力'),
                      columns('[m8] 現場模式','[plan] 完整計畫'),
                      'go L2 v 10 執行一次；L2 v 10 只改計畫　[h6] 教學'])
        if plan:
            lines.append('目前計畫　'+' '.join(plan['legs'])+f'　{plan["duration_s"]:g} 秒')
    elif page=='policy':
        from .policy_models import selection_label
        lines.extend([
            columns('[6] 接管 Policy','[7] 發送前進命令'),
            columns('[ps] 查看控制權','[models] 更換模型'),
            columns('[pmore] 診斷與量測','[h2] 操作教學'),
            '  下次模型  '+compact_line('DEMO' if demo else selection_label(),54),
            '  固定架空實驗；姿態與 ABAD 是假設。',
        ])
    elif page=='policy_more':
        lines.extend([
            columns('[check] 模型診斷','[ps] 即時狀態'),
            columns('[models] 模型庫與報告','[measure] Encoder 量測'),
            columns('[h3] 換模型教學','[p] 返回 RL'),
            '  新檔案放 ~/redrhex_models/incoming/',
            '  模型庫內選 4 可產生 Sim2Real 報告。',
            '  [model-tools] 模型分析與回放，較少用到',
        ])
    elif page=='settings':
        from .plans import motion_pwm_cap
        lines.extend(['  [c1] sbRIO 候選位址（平常會自動找到）',
                      '  [c2] 腳位屏蔽　'+(('已屏蔽 '+'、'.join(mask)) if mask else '六腳可用' if mask is not None else '未知'),
                      '  [c3] 到位與追蹤限制',
                      '  [c4] 和基準參數比對（只讀）',
                      '  [tr] 目標 T ratio　'+t_ratio(site)])
        if plan:
            cap = motion_pwm_cap(site) if (site or {}).get('parameters') else plan['max_pwm']
            lines.append(f'  [m9] 逐腳計畫上限　出力 {min(plan["max_pwm"], cap):g}　速度 {plan["max_speed_deg_s"]:g}　加速度 {plan["acceleration_deg_s2"]:g}')
        lines.append('  [models] 選用 RL 模型')
    lines.append('')
    if failed:
        from .plans import friendly_error
        row = current[0]
        # Drop the ROS log prefix so the short line shows the cause, not a timestamp.
        reason = re.sub(r'^(?:\[[^\]]*\]:?\s*)+', '', row.get('reason') or '')
        lines.append('! '+compact_line(LABELS.get(row.get('action'),str(row.get('action')))+'　'+
                     (friendly_error(reason) if reason else STATUS.get(row['status'],row['status'])), max(20,width-14))+'  [log] 詳情')
        if not alert and page in ('main', 'gait'):
            lines.append('→ '+next_hint(state))
    elif workshop:
        lines.append('! 現場模式開啟　m2 可直接上電及執行。')
    elif last_result and last_result != '尚未從本終端執行動作。':
        if page.startswith('wire') and wire_pending:
            lines.extend(last_result.splitlines())
            lines.append('目視相符 [ok]　不符「saw R1」或「bad」')
        else:
            lines.append(compact_line(last_result, max(15,width-10))+'  [last]')
            if not alert and not wire_pending and page in ('main', 'gait'):
                lines.append('→ '+next_hint(state))
    elif not alert and page in ('main', 'gait'):
        lines.append(next_hint(state))
    if page != 'main':
        lines.append('[up] 上一層   [main] 首頁   [log] 結果與原因')
    lines.append(panel_footer(width=width))
    return fit_lines('\n'.join(lines), width)


def policy_text(response):
    data=response.get('data') or {}
    mask=data.get('mask') or {}
    lines=['\nPolicy 狀態（原生回讀）',
           '模型：'+str(data.get('model_path','未提供')),
           'SHA256：'+str(data.get('model_sha256','未提供')),
           f'運算中：{data.get("policy_computing",False)}｜馬達控制權：{data.get("motor_authority",False)}',
           '原生屏蔽：'+('、'.join(mask['disabled_legs']) if 'disabled_legs' in mask else '未取得'),
           '結果：'+STATUS.get(response.get('status'),response.get('status','未知')),
           '階段：'+str(data.get('state','inactive'))+'｜vx='+str(data.get('vx',0)),
           'Action 飽和比例：'+str(data.get('clip_fraction',(data.get('diagnostic') or {}).get('clip_fraction','未知'))),
           '僅固定架空：姿態／ABAD 為假設，相對 Standing 座標；未驗證落地行走。']
    selected=data.get('selected_model')
    loaded=data.get('loaded_model')
    if selected:lines.append('下次接管選用：'+selected['id'])
    if loaded:lines.append('本次已載入：'+loaded['id'])
    if data.get('inspected_model'):lines.append('本次 CPU 檢查：'+data['inspected_model']['id'])
    for warning in (data.get('diagnostic') or {}).get('warnings',[]):lines.append(warning)
    if data.get('selection_error'):lines.append('下次選用有誤：'+data['selection_error'])
    if data.get('model_identity_source')=='selected_for_next_start':
        lines.append('上方模型為下次選用；目前沒有運行中的 Policy。')
    lines.append('換模型：models；4 Standing → 6 接管 → 7 前進；s 停 RL，x 關電。')
    lines.append('Sim2Real 差異檢查：models → 4 報告（離線，不轉馬達）。')
    if response.get('reason'):
        lines.append('原因：'+response['reason'])
    return '\n'.join(lines)


def report_text(logs, *, history=False, request_id=None):
    epoch=logs.get('controller_epoch')
    rows=logs.get('operations',[])
    current=[r for r in rows if epoch and r.get('controller_epoch')==epoch]
    if history:
        lines=['此控制服務的操作紀錄（記錄成功不代表現在仍已校正／已上電）：']
        for op in current[:12]:
            row=brief(op)
            lines.append(f'{row["action"]}｜{row["status_label"]}｜{row["request_id"]}')
            if row['reason']:lines.append('  '+row['reason'])
        lines.append(f'另有 {len(rows)-len(current)} 筆舊控制服務結果，未混入本次結果。')
        return '\n'.join(lines)
    op=next((r for r in current if r['request_id']==request_id),None) if request_id else (current[0] if current else None)
    if not op:return '目前沒有可對應的本次操作結果。'
    row=brief(op);detail=operation_detail(op,logs.get('events',[]))
    lines=[f'\n{row["action"]}｜{row["status_label"]}', '操作編號：'+row['request_id']]
    if row['reason']:lines.append('第一原因：'+row['reason'])
    if detail['calibration_note']:lines.append(detail['calibration_note'])
    if detail['phase']:lines.append(detail['phase'])
    lines.extend(detail['lines'][-10:])
    return '\n'.join(lines)

"""The one list of panel commands. Help, search, typing hints and the printed
command table in docs/ROBOT_TERMINAL_COMMANDS.md are all built from it.

Each row: (what to type, what it does, {accepted word: private dispatch id}).
An id of None means the menu handles that word itself, before dispatch.
"""


def _own(*words):
    return dict.fromkeys(words)


TABLE = (
    ('整機', (
        ('1', '建立通訊', {'connect': '1', '通訊': '1'}),
        ('2', '開啟動力', {'on': '16', '動力': '16'}),
        ('3', '校正', {'cali': '17', 'calibration': '17', '校正': '17'}),
        ('4', '站立', {'stand': '18', 'standing': '18', '站立': '18'}),
        ('5', 'Tripod 三腳步態', {'tripod': '19'}),
        ('ready', '確認一次，1 到 4 依序做完，失敗就停', _own('ready', '準備', '一鍵準備')),
        ('3 d', '3、4、5 後加 d 雙端錄製，y 只錄 Orin，n 不錄，不再詢問', {}),
        ('live', '監看步態、倍率與停止原因', _own('live', '步態監看')),
        ('tr', '設定目標 T ratio，也可輸入 ratio 2', _own('tr', '設倍率', 'ratio', '倍率')),
        ('u', '單腳 T ratio 測試，也可輸入 single L2', _own('u', 'single', '單腳倍率')),
    )),
    ('軌跡', (
        ('y', '選檔案、預覽、播放', _own('y', '軌跡')),
        ('track 0.1', '播放 mixed606，數字是速度；只打 track 是預覽', _own('track', 'preview', '軌跡預覽')),
        ('ref 0.1', '播放純 R-SLIP；只打 ref 是預覽', _own('ref')),
        ('track-cad 0.1', '依實測 CAD 零位播放 mixed606', _own('track-cad')),
        ('align', '儲存 CAD 對照，先用 measure 量角', _own('align')),
    )),
    ('停止與離開', (
        ('s', '停動作，保留動力', {'s': '20', 'stopmotion': '20', '停動作': '20'}),
        ('x', '停止並關電', {'x': '4', 'off': '4', 'stop': '4', '關電': '4'}),
        ('e', '急停', {'e': '21', 'estop': '21', '急停': '21'}),
        ('reset', '急停復歸', {'reset': '22', 'reset-estop': '22'}),
        ('q', '關電並離開，會先確認；0 相同', {}),
        ('b', '只離開面板，動作和動力可能繼續', {'detach': 'b'}),
    )),
    ('動一隻腳，馬上動', (
        ('w', '選腳後快測主腳、側擺與接線', _own('w', 'wire', '接線')),
        ('j L2', '主腳轉 +5°', _own('j')),
        ('k L2', '側擺 +20 刻度', _own('k')),
        ('jog L2 +5', '主腳指定角度，也可用 cw 90、ccw 90', _own('jog', '試')),
        ('abad L2 +20', '側擺相對刻度；abad L2 to 2565 到指定刻度', _own('abad')),
        ('dir L2', '手轉教順時針方向', _own('dir', 'direction', '方向')),
        ('encoder SL2', '手動核對編碼器通道', _own('encoder', '讀線')),
        ('wire-all', '逐一引導六腳主腳與側擺，每次 Enter 才動', _own('wire-all', '全部接線')),
        ('wire-status', '本次接線紀錄', _own('wire-status', '接線結果')),
    )),
    ('多腳計畫，先編再執行', (
        ('m', '逐腳計畫頁', {'m': 'm', 'manual': 'm', '逐腳': 'm', 'mmore': 'm'}),
        ('m1', '編輯動作', {'m1': '2'}),
        ('m2', '檢查並執行目前計畫', {'m2': '3'}),
        ('m3', '常用範例', {'m3': '9'}),
        ('m4', '管理收藏', {'m4': '10'}),
        ('m5', '反轉、半速、倍速、複製', {'m5': '11'}),
        ('m6', '復原上一份計畫', {'m6': '12'}),
        ('m7', '只調出力上限', {'m7': '13'}),
        ('m9', '出力、速度與加速度上限', {'m9': '7'}),
        ('m8', '現場模式，開啟後 m2 直接開始', {'m8': '14'}),
        ('m0', '換成入門預設計畫', {'m0': 'r'}),
        ('plan', '查看完整計畫', _own('plan')),
        ('do', '設定後直接執行', _own('do')),
        ('fav', '選收藏後執行', _own('fav')),
        ('go L2 v 10', '執行一次，不改計畫', _own('go')),
        ('L2 +5', '只改計畫，不會動；另有 L2 v 10、L2 a 90、L2 p 180 10', {}),
        ('time 5', '只改計畫；另有 pwm 30、speed 20、acc 20', {}),
    )),
    ('模型', (
        ('p', 'RL 頁', {'p': 'p', 'policy': 'p', 'rl': 'p'}),
        ('6', 'RL 接管', {'takeover': '28'}),
        ('7', 'RL 前進', {'forward': '29'}),
        ('stop-rl', '正常停止 RL', {'stop-rl': '30'}),
        ('models', '模型匯入、切換與 Sim2Real 報告', {'models': 'models', '模型': 'models'}),
        ('check', '檢查模型', {'check': '23', 'check-policy': '23'}),
        ('ps', '查看 RL 控制權', {'ps': '24', 'policy-status': '24'}),
        ('measure', '用量角器量 Encoder', {'measure': '27'}),
        ('pmore', 'RL 工具頁', {'pmore': 'pmore'}),
    )),
    ('讀值，只讀不動', (
        ('counts', '即時 12 路編碼器', _own('counts', 'encoders', '讀值', '編碼器')),
        ('fpga', 'FPGA 位置、方向、電壓電流與暫存器', _own('fpga', 'encoder-view')),
        ('d', '通訊、供電、Hall 與版本', {'d': '5', 'status': '5', 'link': '5'}),
    )),
    ('錄製與資料', (
        ('i', '讀值與錄製頁', _own('i', 'data', '資料')),
        ('r', '場次清單：下載、健檢、補取；recent 相同', _own('r', 'recent', '最近錄製')),
        ('z', '打包最近一場', _own('z', 'rec-export')),
        ('legcheck', '最近一場雙端錄製，各腳有沒有倒轉', _own('legcheck', '健檢')),
        ('rec-start', '開始具名錄製', _own('rec-start')),
        ('rec-status', '查看錄製進度', _own('rec-status')),
        ('rec-stop', '結束錄製並關檔', _own('rec-stop')),
        ('sd', '查 sbRIO SD 卡上的全部場次', _own('sd')),
        ('fpga-start', '另存 FPGA 原始資料', _own('fpga-start')),
        ('fpga-stop', 'FPGA 資料關檔', _own('fpga-stop')),
        ('hall-turn', '架空六腳量一圈，會轉動，需雙端錄製', _own('hall-turn')),
        ('r3', 'R3 單軸診斷的執行方式', _own('r3')),
    )),
    ('設定', (
        ('a', '設定頁', {'a': 'a', 'settings': 'a', '設定': 'a'}),
        ('c1', 'sbRIO 候選位址，平常會自動找到', {'c1': '6'}),
        ('c2', '腳位屏蔽與解除', {'c2': '8'}),
        ('c3', '到位與追蹤限制', {'c3': '15'}),
        ('c4', '和基準參數比對，只讀', _own('c4')),
    )),
    ('結果與紀錄', (
        ('log', '最近結果、原因與本次訊息', {'log': '25', 'result': '25', 'logs': '25', '紀錄': '25'}),
        ('hist', '較早的操作', {'hist': '26', 'history': '26'}),
        ('last', '本終端完整訊息', _own('last')),
    )),
    ('工具', (
        ('tools', '工具箱', _own('tools', '工具', '工具箱')),
        ('record', '錄製與網頁監看', _own('record')),
        ('sensors', '感測器與診斷', _own('sensors')),
        ('config-tools', '設定與基準', _own('config-tools')),
        ('model-tools', '模型分析，少用', _own('model-tools')),
        ('tool-log', '看工具輸出', _own('tool-log')),
        ('tool-stop', '結束本終端工具', _own('tool-stop')),
    )),
    ('頁面與說明', (
        ('main', '首頁', {'main': 'main', 'home': 'main', 'back': 'main'}),
        ('g', '整機操作', {'g': 'gait', '整機': 'gait', '流程': 'gait', 'check-link': 'gait'}),
        ('more', '更多功能', {'more': 'more', '更多': 'more'}),
        ('up', '上一層', _own('up', '回', '返回')),
        ('h', '主題教學', {'help': 'h', '?': 'h'}),
        ('help-manual', '逐腳動作與快捷輸入', _own('help-manual')),
        ('all', '全部指令；輸入 /關鍵字 搜尋', _own('all')),
    )),
)

ALIASES = {word: target for _, rows in TABLE for _, _, words in rows
           for word, target in words.items() if target is not None}
WORDS = {word for _, rows in TABLE for _, _, words in rows for word in words}


def rows(query=''):
    """(group, keys, text) entries matching a search word in any part, aliases included."""
    query = query.casefold()
    for group, items in TABLE:
        for keys, text, words in items:
            if query in ' '.join((group, keys, text, *words)).casefold():
                yield group, keys, text


def markdown():
    lines = []
    for group, items in TABLE:
        lines += ['### '+group, '', '| 輸入 | 功能 | 也可輸入 |', '|---|---|---|']
        for keys, text, words in items:
            other = '、'.join(f'`{word}`' for word in words if word != keys.split()[0])
            lines.append(f'| `{keys}` | {text} | {other or "—"} |')
        lines.append('')
    return '\n'.join(lines)


if __name__ == '__main__':
    print(markdown())

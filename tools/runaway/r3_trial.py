"""One finite R3 observation using the shared panel. Never play captured commands."""
from pathlib import Path
import fcntl
import os
import re
import signal
import sys
import time
from rinbo_control import driver_recording, experiment
from rinbo_control.local_panel import PanelRuntime
from rinbo_control.panel_protocol import ROOT, target
from rinbo_control.terminal import stop_keys

LOG = Path.home() / 'rinbo_logs'
MARK = ROOT / 'r3-last-sweep'
TRIAL = dict(leg='R3', kind='r3_sweep', value=-90)
DESCRIPTION = """R3 右後主腳  |  獨立診斷，單次，不循環
從目前位置順時針 90°（站在右後腳外側正對主軸），不自動轉回。
2 秒起步 → 3 次 9 → 3 → 9 °/s → 減速到停，16 秒移動、1 秒到位。
共用動力繼電器會開啟。僅使能 R3 主腳，其他主腳和 ABAD 全部停用。
採用接線測試控制器，PWM 上限 80。啟動前自動開 Orin 和 sbRIO 錄製。
Q、空白、Esc 或 Ctrl+C 要求停止。異常請直接用現場獨立急停。"""


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def idle(rt, epoch=None):
    s = rt.panel_status()
    require(not rt.last_response.get('exit_code') and s.get('controller_epoch')
            and not s.get('active_operation') and s.get('stop_blocked') is False
            and s.get('emergency_latched') is False
            and {'DiagnosticStatus', 'WireTest'} <= rt.panel_capabilities,
            '面板忙碌、鎖定或狀態未知，取消診斷。')
    if epoch is None:
        require(not s.get('controller_target') and s.get('reason') == 'communications_not_established',
                '已有通訊或狀態不明。請用原面板正常停止並結束通訊後再操作。')
    else:
        require(s['controller_epoch'] == epoch and s.get('controller_target')
                and tuple(s['controller_target']) == target(rt.request_target)
                and s.get('readiness') == 'ready' and not s.get('command_lock')
                and s.get('motor_fresh') and s.get('power_fresh')
                and s.get('writers') == [] and s.get('bridge_count') == 1
                and s.get('relay_on') is False and s.get('sensors_on') is False,
                '連線、關電回讀或控制權未確認，取消診斷。'+str(s.get('reason','')))
    return s['controller_epoch']


def verified(reply):
    data = (reply or {}).get('data') or {}
    return (reply and reply.get('action') == 'Stop' and not reply.get('exit_code')
            and data.get('verified_off') is True and data.get('native_owned_services_cleanup') == 'completed')


def run(rt):
    epoch = idle(rt)
    require(experiment.call('status')['recording'] is False, '已有 Orin 錄製。')
    site = rt.site()
    check = rt.query('rinbo_fsm', 'rinbo_manual', '--wire', 'R3', 'r3_sweep', '-90', site['hash'])
    require(check.returncode == 0 and 'WIRE CHECK ONLY' in check.stdout, 'R3 預檢失敗，未送動作。')
    require(not rt.cancel(), '已取消。')
    rt.choose_recording = lambda action: 'dual' if action == 'WireTest' else False
    try:
        connected = rt.run_action('Communications')
        require((connected.get('data') or {}).get('recovery_verified') is True, '建立通訊時未確認關電。')
        idle(rt, epoch)
        rows = driver_recording.catalog(rt.request_target['sbrio_ip'])
        require(not any(r['state'] in driver_recording.ACTIVE for r in rows), 'sbRIO 另有錄製。')
        idle(rt, epoch)
        require(not rt.cancel(), '已取消。')
        result = rt.run_action('WireTest', dict(TRIAL, site_hash=site['hash']))
        require((result.get('data') or {}).get('relay_off') is True, '動力關閉狀態未知。')
    finally:
        # The panel client already sends Stop for a key cancellation. Never retry it.
        reply = rt.last_operation or {}
        if reply.get('action') != 'Stop':
            reply = rt.run_action('Stop', cancellable=False)
        require(verified(reply), '未確認關電及結束通訊，請立即使用獨立急停並檢查現場。')
        print('面板已確認關電與結束通訊。')


def locate(label):
    require(re.fullmatch(r'WireTest-[0-9a-f]{32}|[0-9]{8}_[0-9]{6}', label), '場次格式有誤。')
    matches = list(LOG.glob('*_'+label+'_*' if label.startswith('WireTest') else label+'_WireTest-*'))
    require(len(matches) == 1, '找不到唯一的測試資料夾，請檢查面板資料頁。')
    return matches[0]


def analyze(label, wait=0):
    from r3_report import report
    path = locate(label)
    print(experiment.transfer(path, directory=True))
    deadline = time.monotonic()+wait
    while not (path/'sbrio/driver.csv').exists() and time.monotonic() < deadline:
        time.sleep(1)
    report(path)


def launch():
    print(DESCRIPTION)
    require(sys.stdin.isatty() and sys.stdout.isatty(), '請從本機或 SSH 互動終端執行。')
    with (ROOT/'r3-sweep.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        print('確認機身固定架空、全程淨空、實體防護到位、所有人位於防護外、專人掌控獨立急停。')
        if input('ESCON 若需錄製請先準備好。現場確認後輸入 R3，其他輸入取消  ').strip() != 'R3':
            return
        rt = PanelRuntime(ROOT, cancel=stop_keys.requested)
        original = rt.transport
        pending = []
        def transport(req, **kwargs):
            if req['action'] == 'WireTest':
                require(not pending and req.get('dual') and req.get('record'), '取消重複或沒有雙端錄製的要求。')
                name = 'WireTest-'+req['request_id']
                pending.append(name)
                tmp = MARK.with_suffix('.tmp')
                tmp.write_text(name+'\n')
                os.replace(tmp, MARK)
                print('本場', name)
            return original(req, **kwargs)
        rt.transport = transport
        def interrupt(*_):
            raise KeyboardInterrupt()
        for sig in (signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, interrupt)
        try:
            with stop_keys:
                run(rt)
        finally:
            if pending:
                print('重新查詢這一場  ./r3.sh analyze', pending[0])
                if verified(rt.last_operation):
                    try:
                        analyze(pending[0], 60)
                    except Exception as exc:
                        print('資料尚未齊全，請用上行指令重查，不須重跑動作。', exc)


def main(args):
    if not args or args == ['preview']:
        print(DESCRIPTION)
        print('目前僅預覽。執行 ./r3.sh run    查本次 ./r3.sh analyze    匯入 ./r3.sh escon 檔案.zip')
    elif args == ['run']:
        launch()
    elif args[0] == 'analyze' and len(args) in (1,2):
        if len(args)==1:
            require(MARK.exists(), '尚無本工具的場次。')
        analyze(args[1] if len(args)==2 else MARK.read_text().strip())
    elif args[0] == 'escon' and len(args)==2:
        from r3_report import escon
        escon(Path(args[1]).expanduser())
    else:
        raise ValueError('用法  ./r3.sh [preview|run|analyze [場次]|escon 檔案.zip]')


if __name__ == '__main__':
    try:
        main(sys.argv[1:])
    except (Exception, KeyboardInterrupt) as exc:
        print('未完成。', exc or '中斷', file=sys.stderr)
        if sys.argv[1:] == ['run']:
            print('如未收到關電確認，請用現場獨立急停。請勿自動重試。', file=sys.stderr)
        sys.exit(1)

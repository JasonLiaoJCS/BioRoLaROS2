"""Operator-facing entry points for the workspace's maintained utilities."""
from dataclasses import dataclass
from itertools import groupby
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile


@dataclass(frozen=True)
class Tool:
    number: int  # Published t-number. Keep existing shortcuts stable.
    key: str
    group: str
    title: str
    command: tuple
    fields: tuple = ()  # (option, prompt), in operator input order
    ros: bool = False

    def usage(self):
        return ' '.join([self.key, *(f'<{label}>' for _, label in self.fields)])


def python_script(path, *args):
    return (sys.executable, path, *args)


def ros_run(package, program, *args):
    return ('ros2', 'run', package, program, *args)


RECORD = '錄製與監看'
DIAG = '感測器與診斷'
CONFIG = '設定與基準'
MODEL = '模型與回放'
REC = 'tools/rinbo_recorder_client.py'
BASE = 'tools/parameter_baseline.py'
SIM = 'tools/sim2real_cli.py'
AUDIT = 'tools/sim2real/runtime_audit.py'
FAULT = ros_run('redrhex_lowlevel_bridge', 'biorola_fault_diag')
MONITOR = ros_run('rinbo_monitor', 'rinbo_monitor')
LEGS = ros_run('rinbo_fsm', 'rinbo_legs')
TOOLS = (
    Tool(1, 'rec-status', RECORD, '查看錄製狀態與資料夾', python_script(REC, 'status', '--no-start')),
    Tool(2, 'rec-start', RECORD, '開始具名錄製，必要時啟動記錄服務', python_script(REC, 'start'), (('--name', '錄製名稱'),)),
    Tool(3, 'rec-stop', RECORD, '結束錄製並確認關檔', python_script(REC, 'stop', '--no-start')),
    Tool(4, 'rec-export', RECORD, '將錄製快照匯出為壓縮檔', python_script(REC, 'export', '--no-start')),
    Tool(5, 'monitor', RECORD, '本機網頁監看六腳、電源與命令', MONITOR, ros=True),
    Tool(6, 'monitor-lan', RECORD, '區網網頁監看，使用輸出的金鑰連結', MONITOR + ('--host', '0.0.0.0'), ros=True),
    Tool(7, 'fault', DIAG, '擷取馬達與電源故障快照', FAULT + ('snapshot',), ros=True),
    Tool(8, 'watch', DIAG, '短時間記錄馬達與電源回讀', FAULT + ('watch',), ros=True),
    Tool(9, 'bringup', DIAG, '檢查 sbRIO 通訊與 ROS 回讀', ros_run('redrhex_lowlevel_bridge', 'rinbo_bringup_check'),
         (('--master-addr', 'sbRIO位址:通訊埠'), ('--local-ip', 'Jetson位址')), ros=True),
    Tool(10, 'cv7', DIAG, '讀取 CV7 加速度與角速度（預設 10 秒）', python_script('tools/read_cv7.py')),
    Tool(11, 'imu-align', DIAG, '量測靜止 IMU 安裝方向', ros_run('redrhex_rl_controller', 'imu_alignment_tool'), ros=True),
    Tool(12, 'uart', DIAG, '查看可讀的 UART 腳位配置', ('bash', 'tools/uart_pinmux_readonly.sh')),
    Tool(13, 'health', DIAG, '記錄 Jetson 負載、溫度及網路回應', python_script('tools/orin_health_record.py'),
         (('--duration', '秒數1～3600'),)),
    Tool(14, 'site', CONFIG, '列出現場各模式完整有效參數', LEGS + ('status', '--json'), ros=True),
    Tool(15, 'baseline', CONFIG, '比對六腳基準、控制參數與程式版本', python_script(BASE, 'check'), ros=True),
    Tool(16, 'restore-preview', CONFIG, '預覽恢復基準的設定差異', python_script(BASE, 'restore'), ros=True),
    Tool(17, 'tripod-preview', CONFIG, '預覽 Tripod 步態與增益調整', LEGS + ('tune-tripod', '--dry-run'), (('', '參數名=數值'),), ros=True),
    Tool(18, 'heartbeat-preview', CONFIG, '預覽通訊心跳逾時設定', LEGS + ('heartbeat-timeout',), (('', '秒數'),), ros=True),
    Tool(19, 'v13-check', MODEL, '以 CPU 核對 V13 模型輸出', python_script(SIM, 'v13-check')),
    Tool(20, 'v13-replay', MODEL, '用校準後的 JSONL 資料回放 V13', python_script(SIM, 'v13-replay'),
         (('--input', '輸入JSONL'), ('--output', '新輸出JSONL'))),
    Tool(21, 'inspect-model', MODEL, '核對固定版本的 legacy56 ONNX 模型', python_script(SIM, 'inspect')),
    Tool(22, 'shadow', MODEL, '收集原始編碼器回讀至 JSONL', python_script(SIM, 'shadow'),
         (('--output', '新輸出JSONL'), ('--duration', '秒數')), ros=True),
    Tool(23, 'shadow-policy', MODEL, '用校準檔與指定姿態假設執行影子推論', python_script(SIM, 'shadow'),
         (('--calibration', '校準JSON'), ('--assumption', 'upright_negative_y或upright_negative_z'),
          ('--duration', '秒數'), ('--output', '新輸出JSONL')), ros=True),
    Tool(24, 'bridge-hash', MODEL, '核對模型使用的 Bridge 設定雜湊',
         ros_run('redrhex_rl_controller', 'bridge_config_hash'), (('--bridge-config', 'Bridge設定YAML'),), ros=True),
    Tool(25, 'audit', MODEL, '匯出目前原生 Policy 的診斷報告', python_script(AUDIT, 'audit'), (('--output', '輸出報告JSON'),)),
    Tool(26, 'compare', MODEL, '比對訓練向量與原生模型輸出', python_script(AUDIT, 'compare'),
         (('--vectors', '訓練向量NPZ'), ('--output', '輸出報告JSON'))),
    Tool(27, 'feedback-report', MODEL, '分析實驗回讀和追蹤誤差', python_script(AUDIT, 'feedback'),
         (('--recording', '回讀紀錄'), ('--output', '輸出報告JSON'))),
)
BY_KEY = {key: tool for tool in TOOLS for key in (tool.key, f't{tool.number}')}
GROUPS = {'record': RECORD, 'sensors': DIAG, 'config-tools': CONFIG, 'model-tools': MODEL}
GROUPS.update({'錄製': RECORD, '監看': RECORD, '感測器': DIAG, '診斷': DIAG,
               '基準': CONFIG, '模型分析': MODEL})


def catalog(query=''):
    rows = []
    for group, items in groupby(TOOLS, key=lambda tool: tool.group):
        matches = [tool for tool in items if query.casefold() in
                   f'{group} t{tool.number} {tool.key} {tool.title}'.casefold()]
        if matches:
            rows.append(f'【{group}】')
            rows.extend(f'  [t{tool.number}] {tool.title}（{tool.key}）' for tool in matches)
    return '\n'.join(rows)


def workspace():
    for parent in Path(__file__).resolve().parents:
        if (parent / 'robot.sh').is_file():
            return parent
    raise RuntimeError('找不到包含 robot.sh 的工作區，請從工作區啟動。')


def command(tool, values):
    if len(values) != len(tool.fields):
        raise ValueError('用法：./robot.sh tools ' + tool.usage())
    root = workspace()
    argv = [str(root / part) if part.startswith('tools/') else part for part in tool.command]
    if REC in tool.command:
        argv.extend(['--domain', os.environ.get('ROS_DOMAIN_ID') or '99'])
    for (flag, label), value in zip(tool.fields, values):
        if not value.strip() or value.startswith('-'):
            raise ValueError(f'{label} 必須有值；若檔名以 - 開頭，可用 ./ 開頭的路徑。')
        if flag:
            argv.append(flag)
        argv.append(os.path.expanduser(value) if value.startswith('~/') else value)
    if tool.key == 'heartbeat-preview':
        argv.append('--dry-run')  # Native syntax places the numeric value first.
    if tool.ros:
        return ['bash', '-ec', 'source "$1/tools/robot_ros_env.bash" "$1"; shift; exec "$@"',
                'rinbo-tool', str(root), *argv]
    return argv


class ToolJob:
    """Run one helper independently of the panel input and its motor-stop keys."""
    def __init__(self):
        self.process = self.output = self.tool = None

    @property
    def running(self):
        return self.process is not None and self.process.poll() is None

    def start(self, tool, values, demo):
        if self.running:
            raise ValueError(f'{self.tool.key} 執行中；tool-log 看輸出，tool-stop 結束工具。')
        argv = command(tool, values)
        if demo:
            return f'【演練】{tool.title}。實機指令：' + shlex.join(['./robot.sh', 'tools', tool.key, *values])
        self.close()
        self.output = tempfile.TemporaryFile()
        try:
            self.process = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=self.output,
                                           stderr=subprocess.STDOUT, start_new_session=True,
                                           env=dict(os.environ, PYTHONUNBUFFERED='1'))
        except OSError:
            self.close()
            raise
        self.tool = tool
        return f'{tool.key} 已啟動。輸入 tool-log 查看結果。'

    def report(self):
        if not self.process:
            return '本終端尚未啟動工具。'
        code = self.process.poll()
        status = '執行中' if code is None else f'已結束，代碼 {code}'
        if code == 2 and self.tool.key in ('baseline', 'restore-preview'):
            status = '已完成比對，有差異待核對'
        size = os.fstat(self.output.fileno()).st_size
        start = max(0, size - 8192)
        tail = os.pread(self.output.fileno(), size-start, start).decode(errors='replace')
        if self.tool.group == RECORD and self.tool.key.startswith('rec-') and code is not None:
            for line in reversed(tail.splitlines()):
                try:
                    result = json.loads(line)
                except ValueError:
                    continue
                if isinstance(result, dict) and 'recording' in result:
                    state = {True: '錄製中', False: '未錄製'}.get(result['recording'], '未知')
                    note = ['錄製狀態：'+state]
                    for key, label in [('name','名稱'), ('run_dir','資料夾'), ('reason','原因'),
                                       ('disk_error','磁碟錯誤')]:
                        if result.get(key):
                            note.append(label+'：'+str(result[key]))
                    rows = result.get('rows') or {}
                    if 'summary' in rows:
                        note.append(f"已寫入摘要 {rows['summary']} 筆，事件 {rows.get('events', '未知')} 筆。")
                    if result.get('files_closed') is True:
                        note.append('記錄器已確認關檔。')
                    if result.get('export'):
                        note.append('匯出檔：'+str(result['export']['path']))
                    return f'{self.tool.title}｜{status}\n' + '\n'.join(note)
        return f'{self.tool.title}｜{status}\n' + ('（只顯示最後 8 KiB）\n' if start else '') + tail

    def stop(self):
        if self.running:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
            except ProcessLookupError:
                self.process.wait()
            return '已結束本終端的工具。錄製狀態請用 rec-status 確認；結束錄製請用 rec-stop。'
        return '目前沒有執行中的工具。'

    def close(self):
        self.stop()
        if self.output:
            self.output.close()
        self.process = self.output = self.tool = None


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if not args or args == ['--help'] or args == ['-h']:
        print('用法：./robot.sh tools 工具名 [參數]。用「工具名 --help」查看輸入格式。')
        print(catalog())
        if args or not sys.stdin.isatty():
            return 0
        try:
            key = input('輸入 t 編號或工具名，Enter 離開：').strip()
            if key in ('', 'q', '0'):
                return 0
            tool = BY_KEY.get(key)
            if not tool:
                raise ValueError('未知工具：'+key)
            args = [key]
            for _, label in tool.fields:
                value = input(label+'（Enter 取消）：').strip()
                if not value:
                    return 0
                args.append(value)
        except (KeyboardInterrupt, EOFError):
            return 0
    tool = BY_KEY.get(args[0])
    if not tool:
        raise ValueError('未知工具：'+args[0]+'。執行 ./robot.sh tools 查看清單。')
    if args[1:] in (['--help'], ['-h']):
        print(tool.title+'\n用法：./robot.sh tools '+tool.usage())
        return 0
    argv = command(tool, args[1:])
    os.execvpe(argv[0], argv, dict(os.environ, PYTHONUNBUFFERED='1'))


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, OSError) as exc:
        sys.exit('工具未啟動：'+str(exc))

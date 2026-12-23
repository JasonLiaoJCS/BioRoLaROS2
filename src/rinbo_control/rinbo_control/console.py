"""Entry point of ./robot.sh: arguments, locks, signals and cleanup. The menu is panel_menu."""
import argparse
import fcntl
from pathlib import Path
import signal
import sys
import tempfile

from .panel_menu import menu
from .plans import friendly_error, load_settings
from .runtime import Runtime
from .screen import ask, draw_page, say
from .terminal import stop_keys


class ConsoleExit(BaseException):
    pass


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
            from .driver_recording import fetch_for_run, saved_ip
            from .legcheck import report_for
            from .recording_history import browse
            browse(Path.home()/'rinbo_logs', Path.home()/'.local/state/rinbo_control', ask, draw_page, standalone=True,
                   check=report_for, fetch=lambda run: fetch_for_run(saved_ip(), run.folder))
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
            runtime = DemoPanelRuntime(root, say, stop_keys.requested)
        elif args.check:
            runtime = Runtime(root, say, stop_keys.requested)
        else:
            from .local_panel import PanelRuntime
            runtime = PanelRuntime(root, say, stop_keys.requested)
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

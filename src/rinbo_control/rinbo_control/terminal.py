"""Single-key stop while running; restore normal line editing afterwards.

This table is the only place that decides what a stop key means. Every waiting
or live screen uses it, so one key never changes meaning between screens.
"""
import os
import re
import select
import sys
import termios


STOP_KEYS = {'s': 'StopMotion', 'x': 'Stop', ' ': 'Stop', '\x1b': 'Stop', '\x03': 'Stop', 'e': 'EmergencyStop'}
STOP_WORDS = {**STOP_KEYS, 'stopmotion': 'StopMotion', '停動作': 'StopMotion', 'off': 'Stop', 'stop': 'Stop',
              '停止': 'Stop', '關電': 'Stop', 'estop': 'EmergencyStop', '急停': 'EmergencyStop'}
PRIORITY = {'StopMotion': 1, 'RLNormalStop': 1, 'Stop': 2, 'EmergencyStop': 3}
SENT = {'StopMotion': '停動作', 'Stop': '停止並關電', 'EmergencyStop': '急停'}
WAIT_HINT = '等待中不用按 Enter：[s] 停動作，保留動力　[x]／空白／Esc 關電　[e] 急停'
ARROWS = re.compile('\x1b[\\[O][0-9;]*[A-Za-z~]')


def stop_action(text, *, q='Stop'):
    """Strongest stop among raw key presses. q cuts power only while something may be moving."""
    found = [STOP_KEYS[key] for key in text.lower() if key in STOP_KEYS]
    if q and 'q' in text.lower():
        found.append(q)
    return max(found, key=PRIORITY.get, default=None)


def requested_stop(cancel):
    """A cancel callback may name the stop, or only say yes, which means power off."""
    answer = cancel()
    return answer if answer in PRIORITY else 'Stop' if answer else None


class StopKeys:
    def __init__(self):
        self.fd = None
        self.saved = None

    def __enter__(self):
        if not sys.stdin.isatty():
            return self
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)
        mode = termios.tcgetattr(self.fd)
        # Keep ISIG so Ctrl+C still raises KeyboardInterrupt.
        mode[3] &= ~(termios.ICANON | termios.ECHO)
        mode[6][termios.VMIN] = 1
        mode[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, mode)
        return self

    def __exit__(self, *exc):
        if self.saved is not None:
            try:
                # A stop key or accidental typing must not become a menu action.
                termios.tcflush(self.fd, termios.TCIFLUSH)
            finally:
                termios.tcsetattr(self.fd, termios.TCSANOW, self.saved)
                self.fd = self.saved = None

    def requested(self):
        if self.fd is not None:
            if select.select([self.fd], [], [], 0)[0]:
                keys = os.read(self.fd, 256)
                # End of input means the operator's terminal is gone.
                return stop_action(keys.decode(errors='ignore')) if keys else 'Stop'
            return None
        if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            word = line.strip().lower()
            return 'Stop' if not line or word == 'q' else STOP_WORDS.get(word)
        return None


stop_keys = StopKeys()

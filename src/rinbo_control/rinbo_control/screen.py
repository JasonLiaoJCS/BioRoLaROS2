"""Terminal prompts and drawing shared by the menu and its editors."""
import os
import sys

from .panel_view import color_panel
from .plans import number
from .runtime import Cancelled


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


def draw_page(text):
    clear_panel()
    say_panel(text)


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


def choose(prompt, choices, default=None):
    while True:
        value = ask(prompt+'（q 取消）', default).lower()
        if value == 'q':
            raise Cancelled('已取消設定')
        if value in choices:
            return value
        say('請選 '+ '、'.join(choices)+'；前面填的內容仍保留。')

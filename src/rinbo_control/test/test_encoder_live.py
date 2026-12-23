import builtins

from rinbo_control import encoder_live, live_view
from rinbo_control.demo import DemoPanelRuntime
from rinbo_control.panel_menu import menu


class Fake:
    def __init__(self, samples):
        self.samples, self.closed = list(samples), False

    def poll(self):
        return self.samples.pop(0) if len(self.samples) > 1 else self.samples[0]

    def close(self):
        self.closed = True


def sample(**over):
    raw = {f: 1000.0 for f in encoder_live.FIELDS}
    raw.update(over)
    return dict(t=0, fresh=True, sensors_on=True, relay_on=False, voltage=24.0, raw=raw)


def test_render_shows_all_twelve_channels_and_marks_moved_ones():
    start = sample()['raw']
    text = encoder_live.render(dict(sample(l1=1000 + encoder_live.COUNTS_PER_TURN / 36, sr3=1010), relay_on=True), start, color=False)
    for leg in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3'):
        assert leg in text
    assert '*' + f'{-10:+8.2f}°' in text          # L1 reversed sign, 10° moved
    assert '*' + f'{10:+6.0f}' in text            # SR3 moved 10 counts
    assert text.count('*') == 2                   # nothing else highlighted


def test_watch_zero_stop_keys_and_exit_never_move(monkeypatch):
    actions = []
    class Runtime:
        def run_action(self, action, **kwargs):
            actions.append(action)
    replies = iter(['z', 'e', 'b'])
    frames = []
    source = Fake([sample(), sample(l2=2000)])
    final = live_view.watch(Runtime(), frames.append, lambda _: next(replies), None, encoders=source)
    assert actions == ['EmergencyStop'] and source.closed
    assert 'Δ 已歸零' in frames[1] and '急停要求已送達' in frames[2]
    assert 'L2' in final


def test_counts_opens_live_view_from_home_page_in_demo(tmp_path, monkeypatch, capsys):
    runtime = DemoPanelRuntime(tmp_path)
    started = []
    original = runtime.run_action
    def watch_actions(action, *args, **kwargs):
        started.append(action)
        return original(action, *args, **kwargs)
    monkeypatch.setattr(runtime, 'run_action', watch_actions)
    commands = iter(['1', 'counts', 'b', 'b'])
    monkeypatch.setattr(builtins, 'input', lambda _: next(commands))
    menu(runtime, {}, tmp_path/'settings.json', demo=True)
    out = capsys.readouterr().out
    assert '即時編碼器　12 路' in out and '左前 L1' in out and '右後 R3' in out
    assert not {'PowerOn', 'Manual', 'WireTest', 'Calibration', 'Standing', 'Tripod'} & set(started)


def test_live_encoders_listed_on_data_and_wire_pages_not_home():
    from rinbo_control.panel_view import native_dashboard
    site = dict(disabled_legs=[])
    home = native_dashboard(site, {}, '', width=80)
    assert '[counts]' not in home and '即時編碼器' in home    # home names it under [i]
    assert '[counts] 即時 12 路編碼器' in native_dashboard(site, {}, '', width=80, page='data')
    assert '[counts]' in native_dashboard(site, {}, '', width=80, page='wire')


def test_abad_marked_frozen_when_motor_power_off():
    start = sample()['raw']
    off = encoder_live.render(sample(sr3=1010), start, color=False)
    assert '凍結' in off and '只在「動力開啟」時回報位置' in off
    assert '*' + f'{10:+6.0f}' not in off           # no fake ABAD movement shown
    on = encoder_live.render(dict(sample(sr3=1010), relay_on=True), start, color=False)
    assert '凍結' not in on and '*' + f'{10:+6.0f}' in on

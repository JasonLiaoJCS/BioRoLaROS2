import csv
from pathlib import Path
import pytest
import sbrio_recorder as sb
from direction_windows import Windows, correlate


def fixture(folder, count, old=False, gap=False):
    fmt,keys = (sb.OLD_FRAME,sb.OLD_KEYS) if old else (sb.FRAME,sb.KEYS)
    frames = []
    for i in range(count):
        d = dict.fromkeys(keys,0)
        t = (i+1)*1000000
        direction = int(not 60<=i<62)
        d.update(session=42, start_ns=t, acq_ns=t, end_ns=t+50, seq=i+int(gap and i>=70),
                 digital_req=1, signal_req=1, enable_l1=1, pwm_l1=40, valid_motor=1,
                 bridge=50, command=i, request=i, updated=1, enc_l1=i, direction_l1=direction,
                 dir_write_ns_l1=t+10, pwm_write_ns_l1=t+20, fast_read_ns_l1=t+30,
                 fast_dir_l1=direction if i!=61 else 1, fast_input_l1=40, fast_status_l1=-1 if i==63 else 0)
        frames.append(fmt.pack(*(d[k] for k in keys)))
    path = folder/'00000000.bin'
    path.write_bytes(sb.encode(0,b''.join(frames),fmt))
    with Windows(folder) as index:
        assert sb.convert(folder,folder/'driver.csv',True,index)
    with (folder/'direction_events.csv').open() as f:
        return list(csv.DictReader(f))


def test_two_ms_switch_and_matching(tmp_path):
    folder=tmp_path/'sbrio'
    folder.mkdir()
    events=fixture(folder,430)
    assert [r['event'] for r in events]==['switch','opposite_delta','register_direction','switch','read_error']
    assert [events[0][k] for k in ('first_row','row','last_row','full_before','full_after')]==['11','61','411','1','1']
    (tmp_path/'transport.csv').write_text(
        'bridge,command,request,enqueue_ns,send_start_ns,send_done_ns,ok,dir_mask,is_send\n'
        '50,60,60,0,0,0,0,7,0\n50,60,60,1,2,3,1,7,1\n50,61,61,2,3,4,1,0,1\n'
        '50,61,61,2,4,5,1,0,1\n51,62,62,3,4,5,1,7,1\n50,63,63,4,5,6,0,0,1\n')
    assert '1/4' in correlate(folder)
    with (folder/'direction_sends.csv').open() as f:
        rows=list(csv.DictReader(f))
    assert [r['send_done_ns'] for r in rows]==['3','','','']
    assert [r['attempts'] for r in rows]==['1','2','0','1']


@pytest.mark.parametrize('old',[True,False])
def test_gaps_and_legacy(tmp_path,old):
    events=fixture(tmp_path,100,old,True)
    assert all(e['full_after']=='0' and e['last_row']=='70' for e in events)
    with (tmp_path/'driver.csv').open() as f:
        row=next(csv.DictReader(f))
    assert row['fast_read_ns_l1']==('' if old else '1000030')
    if old:
        assert not any(e['event'].startswith('register') for e in events)
    path=tmp_path/'00000000.bin'
    raw=path.read_bytes()
    path.write_bytes(raw[:-1]+bytes([raw[-1]^1]))
    with pytest.raises(ValueError):
        list(sb.decode(path))

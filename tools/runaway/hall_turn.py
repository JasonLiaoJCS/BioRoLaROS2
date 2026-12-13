"""Measure one main-axis revolution from two Hall entries in a dual recording.

Offline only. Count the travel to rest after the calibration edge, account
for a confirmed stationary encoder reset and count to the next entry. Do
not interpret the nominal 360 degree command or final position as a scale.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

LEGS = "l1 l2 l3 r1 r2 r3".split()


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def transitions(x):
    return np.flatnonzero(x[1:] != x[:-1]) + 1


def sensor_window(digital, signal):
    # Switching off the sensor rail can pull all six Hall inputs low together.
    # Do not concatenate separate power periods or accept those as crossings.
    rows = np.flatnonzero((digital == 1) & (signal == 1))
    require(len(rows) > 0 and rows[-1]-rows[0]+1 == len(rows), "感測供電不連續")
    return slice(int(rows[0]), int(rows[-1])+1)


def one_turn(raw, hall, reset, sign):
    """Signed raw counts, active-low Hall and reset request sampled at driver rate."""
    pos = sign * np.asarray(raw, dtype=np.int64)
    hall, reset = np.asarray(hall), np.asarray(reset)
    require(len(pos) == len(hall) == len(reset), "陣列長度不符")
    require(np.isin(hall, [0, 1]).all() and np.isin(reset, [0, 1]).all(), "無效的數位訊號")
    edges = transitions(hall)
    require(len(edges) >= 3, "缺少兩次進入 Hall 的紀錄")
    require(np.diff(np.r_[0, edges, len(pos)]).min() >= 5, "Hall 抖動或邊緣不完整")
    falls = edges[hall[edges] == 0]
    require(len(falls) >= 2, "需兩次進入 Hall")
    a, b = int(falls[0]), int(falls[-1])
    # A small rollback at the first stop can cause an extra entry into
    # the same pulse. Reject all ambiguous intermediate triggers.
    if len(falls) > 2:
        require(not reset[a:b].any() and all(abs(pos[j]-pos[a]) <= 500 and
                np.max(abs(pos[a:j]-pos[a])) <= 500 for j in falls[1:-1]),
                "出現額外 Hall 觸發")
    require(50000 < pos[b] - pos[a] < 60000 or reset[a:b].any(), "位置差不符或缺少清零紀錄")
    resets = np.flatnonzero(reset[:b])
    offset = 0
    if len(resets):
        require(a < resets[0] <= resets[-1] < b, "清零與 Hall 順序不符")
        # The FPGA can report zero in the command frame or just afterwards.
        lo, hi = int(resets[0]), int(resets[-1]) + 12
        require(lo > a + 10 and hi < b and hi-lo < 500, "清零區間不明")
        require(np.ptp(pos[lo-10:lo]) <= 2 and np.max(abs(pos[hi-5:hi])) <= 2,
                "清零前未停穩或缺少零點回授")
        offset = int(pos[lo-1])
        band = pos[lo:hi]
        require(np.all((abs(band-offset) <= 2) | (abs(band) <= 2)), "清零時發生移動")
        pos = pos.copy()
        pos[lo:hi] = offset
        pos[hi:] += offset
    diff = np.diff(pos[a-1:b+1])
    require(np.max(abs(diff)) <= 64, "編碼器不連續")
    require(np.max(np.maximum.accumulate(pos[a-1:b+1])-pos[a-1:b+1]) <= 500,
            "兩次進入 Hall 之間有反向位移")
    for k in (a, b):
        require(pos[k+4] > pos[k-5] and pos[k] >= pos[k-1], "Hall 方向無法確認")
    lower = int(pos[b-1] - pos[a])
    upper = int(pos[b] - pos[a-1])
    require(50000 < lower <= upper < 60000, "週期與兩個既有比例均不符，需另查")
    return dict(first_row=a, second_row=b, raw_first=int(raw[a]), raw_second=int(raw[b]),
                signed_reset_offset=offset, lower=lower, upper=upper, counts=(lower+upper)/2)


def analyze(folder):
    source = folder / "sbrio"
    info = json.loads((source / "status.json").read_text())
    link = json.loads((folder / "driver-run.json").read_text())
    require(info["run"] == link["run"] and info["state"] == "closed", "底層場次不符或尚未關檔")
    n = int(info["frames"])
    require(n > 0 and f"frames {n} damaged 0 sequence gaps 0 clean close True" in
            (source / "report.txt").read_text(), "底層資料不完整")
    columns = ["seq", "acq_ns", "valid_motor", "digital_req", "signal_req"] + [
        key+"_"+leg for leg in LEGS for key in ("enc", "hall", "reset", "ep_status", "hall_status")]
    columns.extend(key+"_"+leg for leg in LEGS for key in ("enable", "pwm"))
    with (source / "driver.csv").open() as f:
        titles = next(csv.reader(f))
        session = next(csv.reader(f))[titles.index("session")]
        f.seek(0)
        next(f)
        data = np.loadtxt(f, dtype=np.int64, delimiter=",", usecols=[titles.index(k) for k in columns], ndmin=2)
    require(len(data) == n and np.all(np.diff(data[:, 0]) % 2**32 == 1), "取樣缺號")
    require(np.all((np.diff(data[:, 1]) > 0) & (np.diff(data[:, 1]) < 10000000)), "取樣時間中斷")
    window = sensor_window(data[:, 3], data[:, 4])
    # Only the two initial, output-disabled samples may precede a window.
    start = window.start
    while start < min(window.stop, window.start+2) and data[start, 2] == 0:
        require(not data[start, 7:35:5].any() and not data[start, 35:].any(), "暖機期間有輸出或重設")
        start += 1
    window = slice(start, window.stop)
    require(start < window.stop and np.all(data[window, 2] == 1), "有無效的馬達資料")
    # The clocks on the two computers are not synchronized. Match using
    # acquisition session, sample sequence and hardware timestamp instead.
    matched = set()
    epochs = set()
    with (folder / "motor_samples.csv").open() as f:
        for row in csv.DictReader(f):
            i = (int(row["message_seq"]) - int(data[0, 0])) % 2**32
            if i >= n:
                continue
            prefix = f"acq:{session}:{data[i, 1]}"
            clock = row["source_clock"]
            if clock != prefix:
                tag, _, epoch = clock.rpartition(":")
                require(tag == prefix and epoch.isdecimal() and int(epoch) <= data[i, 1] and
                        bool(int(epoch)) == bool(data[i, 2]), "兩端來源或有效性不符")
                if window.start <= i < window.stop:
                    epochs.add(int(epoch))
            elif window.start <= i < window.stop:
                epochs.add(None)  # legacy recording
            require(len(epochs) <= 1, "感測期間改變")
            require(all(float(row["motor_pos_raw_"+leg]) == data[i, 5+5*j]
                        for j, leg in enumerate(LEGS)), "兩端編碼器讀值不一致")
            matched.add(i)
    require(matched, "兩端無共同樣本")
    results = {}
    for i, leg in enumerate(LEGS):
        p, h, r, ep, hs = data[window, 5+i*5:10+i*5].T
        try:
            require(not ep.any() and not hs.any(), "感測器讀取錯誤")
            turn = one_turn(p, h, r, -1 if i < 3 else 1)
            missing = []
            for name in ("first_row", "second_row"):
                turn[name] += window.start
                k = turn[name]
                if k not in matched or k-1 not in matched:
                    missing.append(name)
                    require(k-2 in matched and k+1 in matched, "Orin 無法核對 Hall 切換前後的編碼器讀值")
            if missing:
                turn["orin_bracket_only"] = missing
            results[leg] = dict(turn, matched_samples=len(matched))
        except ValueError as error:
            results[leg] = dict(error=str(error))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    result = analyze(parser.parse_args().recording)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(int(any("error" in r for r in result.values())))

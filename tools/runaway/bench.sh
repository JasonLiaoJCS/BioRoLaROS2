#!/bin/bash
set -eu
cd "$(dirname "$0")"
: "${DRIVER_SRC:?point at patched rinbo_fpga_driver/src}"
out=$(mktemp -d)
echo "$out"
export RSLIP_TRACE_ROOT="$out/runs"
g++ -std=c++17 -O2 -pthread -I"$DRIVER_SRC" -I../../src/rinbo_fsm/src -I../../src/rinbo_data_recorder/src probe.cpp -o "$out/probe"
cli() { python3 sbrio_recorder.py "$@"; }
"$out/probe" 3000 -2 "$out"
cli start bench
"$out/probe" 4000 -1 "$out"
sleep .3
cli stop
cli verify
run=$(cli latest)
cli export "$run" "$out/test.csv"
head -2 "$out/test.csv"|tail -1|cut -c1-140
for ms in 0 100 250 1000;do
 mkdir "$out/$ms"
 "$out/probe" 2500 "$ms" "$out/$ms"
done
cp -r "$run" "$out/truncated"
truncate -s -11 "$out/truncated/00000003.bin"
if cli verify "$out/truncated"; then exit 2; fi
cli recover "$out/truncated" "$out/partial.csv"
python3 sbrio_recorder.py record kill > "$out/kill.log" &
pid=$!
sleep .25
"$out/probe" 1600 -1 "$out" &
producer=$!
sleep 1.25
kill -KILL "$pid"
wait "$pid" || true
wait "$producer"
cli recover "$(cli latest)" "$out/killed.csv"
mkdir "$out/cut"
"$out/probe" 2500 250 "$out/cut" > "$out/kill-orin.log" &
pid=$!
sleep 1.36
kill -KILL "$pid"
wait "$pid" || true
cat "$out/cut/checkpoint"
wc -c "$out/cut/commands.csv"
if RSLIP_TRACE_ROOT=/dev/null/test cli record; then exit 3; fi
echo 'done'

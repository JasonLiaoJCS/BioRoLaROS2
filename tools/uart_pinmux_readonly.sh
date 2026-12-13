#!/usr/bin/env bash
# Read-only privileged diagnosis: no register writes, pin changes or services.
set -u
date -Is
for root in /sys/kernel/debug/pinctrl/*; do
    [ -d "$root" ] || continue
    for item in pinmux-pins pinconf-pins pins pinconf-groups; do
        file="$root/$item"
        [ -r "$file" ] || continue
        echo "FILE $file"
        if [[ "$item" == pinconf-groups ]]; then
            cat "$file"
        else
            grep -iE 'uart[ab123]|uart1|uart2|pr\.0[2345]|px\.0[4567]' "$file" || true
        fi
    done
done
for file in /proc/tty/driver/serial /sys/kernel/debug/tegra_pinctrl_reg; do
    [ -r "$file" ] || continue
    echo "FILE $file"
    if [[ "$file" == */serial ]]; then cat "$file";
    else grep -iE 'uart[ab123]|uart1|uart2' "$file" || true; fi
done
echo 'END read-only UART report'

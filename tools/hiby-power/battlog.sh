#!/bin/sh
# Battery drain logger for HiBy Linux players (R1...).
#
# Appends one CSV line every INTERVAL seconds, so battery life of two builds
# can be compared over the same kind of session (screen off, playing):
#   capacity (%), battery voltage (uV), USB online, CPU busy/total jiffies
#   from /proc/stat, Rockbox CPU jiffies and context switches, timer IRQs.
#
# Usage (from the PC, then unplug USB):
#   adb push battlog.sh /usr/data/mnt/sd_0/battlog.sh
#   adb shell 'nohup sh /usr/data/mnt/sd_0/battlog.sh >/dev/null 2>&1 &'
# Plug back in afterwards and fetch / stop it:
#   adb pull /usr/data/mnt/sd_0/battlog.csv
#   adb shell 'pkill -f battlog.sh'
#
# Costs one wakeup and a few forks per INTERVAL: negligible.

OUT=${1:-/usr/data/mnt/sd_0/battlog.csv}
INTERVAL=${2:-60}
B=/sys/class/power_supply/battery
U=/sys/class/power_supply/usb

[ -s "$OUT" ] || echo "date,uptime_s,capacity,voltage_uv,usb_online,cpu_busy,cpu_total,rb_cpu,rb_vcsw,timer_irqs" > "$OUT"

while :; do
    P=$(pidof rockbox.r1 rockbox 2>/dev/null | cut -d' ' -f1)
    RB_CPU=; RB_CSW=
    if [ -n "$P" ]; then
        RB_CPU=$(cut -d' ' -f14,15 /proc/$P/stat | awk '{print $1+$2}')
        RB_CSW=$(cat /proc/$P/task/*/status 2>/dev/null |
                 awk '/^voluntary_ctxt_switches/ {s+=$2} END {print s}')
    fi
    CPU=$(awk '/^cpu / {b=$2+$3+$4+$7+$8; t=b+$5+$6; print b "," t}' /proc/stat)
    TMR=$(awk '/timer/ {s+=$2} END {print s}' /proc/interrupts)
    echo "$(date +%Y-%m-%dT%H:%M:%S),$(cut -d' ' -f1 /proc/uptime),$(cat $B/capacity),$(cat $B/voltage_now),$(cat $U/online),$CPU,$RB_CPU,$RB_CSW,$TMR" >> "$OUT"
    sleep "$INTERVAL"
done

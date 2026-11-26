#!/bin/bash
# 临时诊断：定位 ros_probe 的 CPU 来源
P=${1:-1189}
echo "== tools =="
which py-spy strace gdb perf 2>/dev/null
echo "== children =="
cat /proc/$P/task/$P/children
echo
echo "== stat utime/stime/cutime/cstime =="
cut -d' ' -f14-17 /proc/$P/stat
echo "== threads =="
for t in /proc/$P/task/*; do
  tid=$(basename "$t")
  read -r _ comm _ < "$t/stat" 2>/dev/null
  echo "$tid $(cat "$t/comm")"
done | sort -k1 -n | tail -8
echo "== per-thread ticks (sample 3s) =="
declare -A A
for t in /proc/$P/task/*; do
  tid=$(basename "$t")
  A[$tid]=$(cut -d' ' -f14,15 "$t/stat")
done
sleep 3
for t in /proc/$P/task/*; do
  tid=$(basename "$t")
  cur=$(cut -d' ' -f14,15 "$t/stat")
  set -- ${A[$tid]} $cur
  d=$(( ($3 + $4) - ($1 + $2) ))
  [ "$d" -gt 0 ] && echo "tid=$tid delta_ticks=$d"
done
echo "== io =="
cat /proc/$P/io 2>/dev/null | head -4
echo "== net connections =="
ss -tnp 2>/dev/null | grep "pid=$P" | head -10

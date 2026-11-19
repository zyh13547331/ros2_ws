#!/usr/bin/env bash
set +e
LOG=/var/log/syslog
if [ -r "$LOG" ]; then
  echo "== syslog 中的 ModemManager（后 30 行） =="
  grep -i modemmanager "$LOG" | tail -30
else
  echo "syslog 不可读，试 journald"
  journalctl -u ModemManager -n 30 --no-pager 2>&1 | tail -30
fi
echo
echo "== D-Bus 上的 ModemManager 对象 =="
busctl --user list 2>/dev/null | grep -i modem
busctl list 2>/dev/null | grep -i modem
echo
echo "== MM 是否持有 cdc-wdm0 =="
fuser -v /dev/cdc-wdm0 2>&1

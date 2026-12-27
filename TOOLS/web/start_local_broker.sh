#!/usr/bin/env bash
# 免 sudo 启动本地 MQTT broker（解包的 mosquitto，跑在 ~/opt/mosquitto）
#   bash TOOLS/web/start_local_broker.sh          # 启动 1883
#   bash TOOLS/web/start_local_broker.sh --stop
set -u
PREFIX="$HOME/opt/mosquitto"
CONF=/tmp/mosquitto_local.conf

if [ "${1:-}" = "--stop" ]; then
  pkill -f "$PREFIX/usr/sbin/mosquitto" 2>/dev/null && echo "broker 已停止" || echo "broker 未在运行"
  exit 0
fi

if [ ! -x "$PREFIX/usr/sbin/mosquitto" ]; then
  echo "缺少 $PREFIX/usr/sbin/mosquitto"
  echo "重新准备： cd /tmp && apt-get download mosquitto libdlt2 && dpkg -x ... $PREFIX"
  exit 1
fi

printf 'listener 1883 0.0.0.0\nallow_anonymous true\npersistence false\nlog_dest file /tmp/mosquitto_local.log\n' > "$CONF"

if pgrep -f 'sbin/mosquitto -c' >/dev/null; then
  echo "broker 已在运行 (pid $(pgrep -f 'sbin/mosquitto -c' | head -1))"
else
  : > /tmp/mosquitto_local.log
  export LD_LIBRARY_PATH="$PREFIX/usr/lib/aarch64-linux-gnu"
  nohup "$PREFIX/usr/sbin/mosquitto" -c "$CONF" >/tmp/mosquitto_stdout.log 2>&1 &
  sleep 1
fi

if mosquitto_pub -h 127.0.0.1 -p 1883 -t probe/broker -m ok -q 1; then
  echo "broker OK  127.0.0.1:1883"
else
  echo "broker 起不来，看 /tmp/mosquitto_stdout.log"
  tail -5 /tmp/mosquitto_stdout.log 2>/dev/null
  tail -5 /tmp/mosquitto_local.log 2>/dev/null
  exit 1
fi

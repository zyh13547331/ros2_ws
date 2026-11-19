#!/usr/bin/env bash
# 网页链路自检：面板 -> MQTT -> 假设备 -> 回执 -> 面板，全自动跑一遍
#   bash TOOLS/web/smoke_test.sh [host] [port] [camport]
set -u
HOST=${1:-127.0.0.1}
PORT=${2:-8080}
CAM=${3:-8090}
BASE="http://$HOST:$PORT"

echo "== 1. 面板存活 =="
curl -s -o /tmp/panel.html -w "  http=%{http_code} bytes=%{size_download}\n" --max-time 3 "$BASE/"

echo "== 2. 遥测是否到达面板 =="
curl -s --max-time 3 "$BASE/api/state" > /tmp/state.json
python3 - <<'EOF'
import json
s = json.load(open('/tmp/state.json'))
print('  connected =', s.get('connected'))
print('  telemetry =', json.dumps(s.get('telemetry'), ensure_ascii=False))
EOF

echo "== 3. 发 follow.start 命令 =="
curl -s --max-time 3 -X POST -H 'content-type: application/json' \
  -d '{"command_type":"follow.start"}' "$BASE/api/command"; echo

echo "== 4. 按住前进（teleop）+ 看位姿变化 =="
curl -s --max-time 3 -X POST -H 'content-type: application/json' \
  -d '{"command_type":"teleop.enable"}' "$BASE/api/command" >/dev/null
for i in 1 2 3 4 5; do
  curl -s --max-time 2 -X POST -H 'content-type: application/json' \
    -d '{"vx":0.18,"wz":0}' "$BASE/api/teleop" >/dev/null
  sleep 0.2
done
curl -s --max-time 3 "$BASE/api/state" | python3 -c \
  "import json,sys; t=json.load(sys.stdin).get('telemetry',{}); print('  pose =', t.get('pose'), ' vel =', t.get('vel'))"

echo "== 5. 松手停车 + 回执 =="
curl -s --max-time 3 -X POST -H 'content-type: application/json' \
  -d '{"vx":0,"wz":0}' "$BASE/api/teleop" >/dev/null
curl -s --max-time 3 -X POST -H 'content-type: application/json' \
  -d '{"command_type":"teleop.disable"}' "$BASE/api/command" >/dev/null
sleep 1
curl -s --max-time 3 "$BASE/api/state" | python3 -c \
  "import json,sys; s=json.load(sys.stdin); print('  acks =', s.get('acks')[:2]); print('  events =', s.get('events')[:2])"

echo "== 6. 急停 =="
curl -s --max-time 3 -X POST -H 'content-type: application/json' \
  -d '{"command_type":"safety.estop"}' "$BASE/api/command" >/dev/null
sleep 1
curl -s --max-time 3 "$BASE/api/state" | python3 -c \
  "import json,sys; t=json.load(sys.stdin).get('telemetry',{}); print('  mode =', t.get('mode'), ' estop =', t.get('estop'))"
curl -s --max-time 3 -X POST -H 'content-type: application/json' \
  -d '{"command_type":"safety.clear_estop"}' "$BASE/api/command" >/dev/null

echo "== 7. 视频流 =="
timeout 4 curl -s -o /tmp/frame.mjpeg --max-time 3 "http://$HOST:$CAM/stream.mjpg"
python3 - <<'EOF'
import os
body = open('/tmp/frame.mjpeg', 'rb').read() if os.path.exists('/tmp/frame.mjpeg') else b''
soi = b'\xff\xd8'
print('  bytes = %d  frames = %d' % (len(body), body.count(soi)))
EOF

#!/usr/bin/env bash
set +e
echo "== fake_device 日志 =="
tail -4 /tmp/web_demo_fake.log
echo
echo "== panel 日志 =="
tail -2 /tmp/web_demo_panel.log
echo
echo "== 遥测里的传感器字段 =="
curl -s --max-time 4 http://127.0.0.1:8080/api/state | python3 -c \
  "import json,sys; t=json.load(sys.stdin).get('telemetry',{}); print(' sensors =', t.get('sensors')); print(' pose    =', t.get('pose'))"
echo
echo "== 视频 =="
timeout 3 curl -s -o /tmp/f2.mjpeg --max-time 2 http://127.0.0.1:8090/stream.mjpg
stat -c '  bytes=%s' /tmp/f2.mjpeg

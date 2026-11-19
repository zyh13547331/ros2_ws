#!/usr/bin/env bash
set +u
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -u
echo "== 进程 =="
pgrep -af 'fake_chassis|remote_bridge|panel.py' | sed 's/^/  /'
echo
echo "== 遥测（真实 bridge 发出） =="
curl -s --max-time 4 -o /tmp/state.json http://127.0.0.1:8080/api/state
python3 - <<'EOF'
import json
s = json.load(open('/tmp/state.json'))
t = s.get('telemetry') or {}
print('  connected =', s.get('connected'))
for k in ('mode', 'estop', 'teleop', 'pose', 'sensors', 'power', 'net', 'cpu', 'mem'):
    print(f'  {k} =', json.dumps(t.get(k), ensure_ascii=False))
print('  acks =', json.dumps(s.get('acks', [])[:2], ensure_ascii=False))
EOF

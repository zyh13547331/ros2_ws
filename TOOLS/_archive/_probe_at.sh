#!/usr/bin/env bash
set +e
echo "== ModemManager udev 规则 =="
ls /usr/lib/udev/rules.d/ /lib/udev/rules.d/ 2>/dev/null | grep -i modem

echo
echo "== ModemManager 最近日志 =="
journalctl -u ModemManager -n 20 --no-pager 2>/dev/null | tail -20

echo
echo "== 串口 AT 探测（哪个口回 AT） =="
python3 - <<'EOF'
import serial, time
for dev in ('/dev/ttyUSB1', '/dev/ttyUSB2', '/dev/ttyUSB3', '/dev/ttyUSB4'):
    try:
        s = serial.Serial(dev, 115200, timeout=1)
    except Exception as e:
        print(f'  {dev}: 打不开 {e}')
        continue
    out = []
    for cmd in (b'AT\r', b'ATI\r', b'AT+CPIN?\r', b'AT+CSQ\r', b'AT+COPS?\r'):
        s.reset_input_buffer()
        s.write(cmd)
        time.sleep(0.4)
        r = s.read(256).decode('utf-8', 'replace').strip().replace('\r\n', ' | ')
        out.append(r)
    s.close()
    if any('OK' in o for o in out):
        print(f'  {dev}:')
        for o in out:
            print(f'    {o}')
EOF

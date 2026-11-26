#!/bin/bash
# 判定麦克风在哪张卡、能否与放音双工
echo "=== /proc/asound/cards ==="
cat /proc/asound/cards
echo "=== default 映射 ==="
grep -rE 'defaults.pcm|ctl.name' /etc/asound.conf 2>/dev/null | head
python3 - <<'PY'
import subprocess, wave, numpy as np, os

def rms(path):
    try:
        w = wave.open(path)
        a = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)
        return int(np.sqrt((a.astype(float) ** 2).mean())), len(a)
    except Exception as e:
        return "ERR " + str(e), 0

for dev, tag in [("default", "default"), ("plughw:0,0", "card0-voicehat"), ("plughw:1,0", "card1-duplex")]:
    out = "/tmp/r_%s.wav" % tag
    p = subprocess.run(["arecord", "-D", dev, "-f", "S16_LE", "-r", "16000", "-c", "1", "-d", "2", out],
                       capture_output=True, text=True)
    if p.returncode != 0:
        print("%-14s 录失败: %s" % (tag, p.stderr.strip().splitlines()[-1] if p.stderr else "?"))
    else:
        r, n = rms(out)
        print("%-14s RMS=%s samples=%s" % (tag, r, n))
PY
echo "=== 录 card1 同时放 card0（双工验证）==="
arecord -D plughw:1,0 -f S16_LE -r 16000 -c 1 -d 3 /tmp/dup.wav 2>/tmp/dup_rec.log &
RPID=$!
sleep 1
aplay -D plughw:0,0 ~/ros2_ws/src/cerberus_voice_cpp/media/zaide_16k.wav 2>/tmp/dup_play.log
echo "play_exit=$?"
wait $RPID
echo "rec_exit=$?"
tail -1 /tmp/dup_rec.log

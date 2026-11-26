#!/bin/bash
# 干净的音频设备诊断：先杀光所有占声卡的进程，再逐设备测录/放/双工
pkill -9 -f voice_control_node 2>/dev/null
sleep 1
echo "voice 残留进程数: $(pgrep -cf voice_control_node)"
W=~/ros2_ws/src/cerberus_voice_cpp/media/zaide_16k.wav

probe() {
  local dev=$1 act=$2
  if [ "$act" = rec ]; then
    arecord -D "$dev" -f S16_LE -r 16000 -c 1 -d 2 /tmp/p.wav >/tmp/o.log 2>&1
    if [ $? -eq 0 ]; then
      local r=$(python3 -c "import wave,numpy as np;w=wave.open('/tmp/p.wav');a=np.frombuffer(w.readframes(w.getnframes()),dtype=np.int16);print(int((a**2).mean()**0.5))" 2>/dev/null)
      echo "  录 $dev: OK RMS=$r"
    else
      echo "  录 $dev: FAIL $(tail -1 /tmp/o.log)"
    fi
  else
    if aplay -D "$dev" "$W" >/tmp/o.log 2>&1; then
      echo "  放 $dev: OK"
    else
      echo "  放 $dev: FAIL $(tail -1 /tmp/o.log)"
    fi
  fi
}

echo "=== 单设备录 ==="
for d in default plughw:0,0 plughw:1,0; do probe "$d" rec; done
echo "=== 单设备放 ==="
for d in default plughw:0,0 plughw:1,0; do probe "$d" play; done
echo "=== 双工：录 X 同时放 Y ==="
for pair in "plughw:1,0 plughw:0,0" "plughw:1,0 plughw:1,0" "default default"; do
  set -- $pair; rec=$1; pla=$2
  arecord -D "$rec" -f S16_LE -r 16000 -c 1 -d 3 /tmp/d.wav >/tmp/dr.log 2>&1 &
  RP=$!; sleep 1
  if aplay -D "$pla" "$W" >/tmp/dp.log 2>&1; then pr=OK; else pr="FAIL:$(tail -1 /tmp/dp.log)"; fi
  wait $RP 2>/dev/null
  if [ -s /tmp/d.wav ]; then rc=OK; else rc="FAIL:$(tail -1 /tmp/dr.log)"; fi
  echo "  录$rec=$rc 放$pla=$pr"
done
echo DIAG_DONE

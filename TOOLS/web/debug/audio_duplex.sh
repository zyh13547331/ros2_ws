#!/bin/bash
pkill -9 -f voice_control_node 2>/dev/null
sleep 1
W=~/ros2_ws/src/cerberus_voice_cpp/media/zaide_16k.wav
for dev in plughw:0,0 plughw:1,0 default; do
  arecord -D "$dev" -f S16_LE -r 16000 -c 1 -d 3 /tmp/d.wav >/tmp/dr.log 2>&1 &
  RP=$!
  sleep 1
  aplay -D "$dev" "$W" >/tmp/dp.log 2>&1
  pp=$?
  wait $RP 2>/dev/null
  rc=$?
  echo "$dev : 录rc=$rc 放rc=$pp  | rec:$(tail -1 /tmp/dr.log | cut -c1-30) | play:$(tail -1 /tmp/dp.log | cut -c1-30)"
done
echo DUPLEX_DONE

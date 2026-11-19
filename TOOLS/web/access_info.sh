#!/usr/bin/env bash
# 回答两个问题：1) 数据发没发出去 2) 外面能不能访问
#   bash TOOLS/web/access_info.sh
set -u

echo "===== 1. 本机在监听什么（0.0.0.0 才代表外部可连） ====="
ss -lntp 2>/dev/null | grep -E ':8080|:8090|:1883' || echo "  端口没起来"

echo
echo "===== 2. 本机所有地址 ====="
ip -4 addr show | grep -E 'inet ' | grep -v 127.0.0.1 | awk '{print "  "$2"  dev "$NF}'

echo
echo "===== 3. 数据到底发没发出去（真实抓 MQTT，3 条） ====="
timeout 8 mosquitto_sub -h 127.0.0.1 -t 'cerberus/#' -v -C 3 2>&1 | cut -c1-140 | sed 's/^/  /'
echo "  ^ 空=没人发；有 telemetry 行=车端在往外发"

echo
echo "===== 4. 本机自测两个端口 ====="
for p in 8080 8090; do
  code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "http://127.0.0.1:$p/" || echo ERR)
  echo "  http://127.0.0.1:$p  -> $code"
done

echo
echo "===== 5. 各网卡地址对应的访问 URL ====="
for ip in $(ip -4 addr show | grep -E 'inet ' | grep -v 127.0.0.1 | awk '{print $2}' | cut -d/ -f1); do
  code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 2 "http://$ip:8080/" || echo ERR)
  echo "  http://$ip:8080/  面板  -> $code"
  echo "  http://$ip:8090/  视频  -> (流式，用浏览器试)"
done

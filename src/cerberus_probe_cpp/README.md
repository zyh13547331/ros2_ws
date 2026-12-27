# cerberus_probe_cpp

本机 ROS 探针 `ros_probe_cpp`：给网页控制台提供「建图 / 地图 / 系统总览」
三张卡片背后的 HTTP 接口。原 Python 版（`TOOLS/web/ros_probe.py`）已移植为
C++，实测 CPU 显著下降。只监听 `127.0.0.1:8095`，panel 经 `/probe/*` 反代。

## 可执行

```bash
ros2 run cerberus_probe_cpp ros_probe_cpp --host 127.0.0.1 --port 8095
# 加 --read-only 则禁用起停建图/保存/删除，只读
```

【SV-4】绑定非回环地址（`--host 0.0.0.0` 或其他网卡 IP）时，所有 POST
控制路由必须带共享 token：启动时用 `--token <tok>` 或环境变量
`CERBERUS_PROBE_TOKEN` 配置，请求带 `X-Probe-Token: <tok>` 或
`Authorization: Bearer <tok>`。未配置 token 时控制路由一律返回 403（只读退化为
可继续做只读查询）。本机调试仍用 `--host 127.0.0.1`（无需 token，配合 panel Basic Auth 使用）。

由 `cerberus-probe.service` 常驻（见 `TOOLS/migrate_x5/install_autostart.sh`）。

## HTTP 接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/status` | 建图状态、地图列表、探索进度（透传 `/cerberus/explore/state`） |
| GET | `/maps` | 已保存地图清单（含 .pgm/.posegraph 是否齐全、mtime） |
| GET | `/map/meta` | 地图坐标系元数据：`width/height/resolution/origin_x/origin_y` + `robot{x,y,yaw_deg}`。网页靠它把点击像素换算成 map 系米制坐标；不渲染 PNG，开销可忽略 |
| GET | `/map.png` | 渲染 `/map` 预览（叠加车位姿）。**吃 CPU**，panel 侧已限流 |
| GET | `/pose` | 车在 **map 系**的位姿（x/y/yaw_deg）+ odom 基准位姿。odom 优先取 EKF 融合（`/odometry/filtered`，与 TF `odom->base` 同源），没有才退回 `/odom`。网页位置以它为准 |
| POST | `/mapping/start` | 起建图（backend/use_task/explore/restore_stack） |
| POST | `/mapping/stop` | 停建图，可选恢复整机栈 |
| POST | `/map/save` | 保存当前地图 |
| POST | `/map/delete` | 删除地图 |
| POST | `/modules` | 读写模块配置（见下） |
| POST | `/stack/start` `/stack/stop` | 起停 `cerberus-stack.service` |
| GET | `/system` | 节点/话题/服务清单与传感器频率 |

## 模块配置

`/modules` 读写 `/etc/default/cerberus-modules`（`MODULE_ARGS=...`），
被 `cerberus-stack.service` 的 EnvironmentFile 加载。语义：

- 栈在跑 → 保存后 **restart**（stop→start）让新配置生效
- 栈没跑 → 保存后 **start**（2026-11 改：点「应用负载设置」就该把车起起来，
  否则用户以为按钮坏了）

## 源文件

`probe_node`（ROS 侧：订 /map /odom /scan 等）、`process_ctl`（systemd/pgrep
起停建图与栈）、`module_config`（读写 MODULE_ARGS）、`map_render`/`png`
（/map → PNG）、`map_store`（保存/列表/删除）、`pose`（位姿换算）、`main`。

## 注意

- `/map.png` 渲染一次实测吃 ~26% CPU，panel 已多处节制（缓存、低分辨率档）。
- 判「建图在跑」不能用 `pgrep -f mapping.launch.py`：popen 起的 shell 自身
  命令行含该串会自匹配。已改为遍历 /proc 自查并排除自身。
- 探针默认只监听本机，别直接暴露到公网；对外走 panel 的 Basic Auth 或 VPN。
  如确需 `--host 0.0.0.0`，务必同时配置 `--token`/`CERBERUS_PROBE_TOKEN`，否则控制路由会拒绝执行。

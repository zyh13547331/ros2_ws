# _archive — 已完成使命的一次性脚本

2026-11-19 整理。以下脚本对应的验证/调试已收尾，从 `TOOLS/`、`TOOLS/web/`
和工作区根目录移入此处，不再维护；需要时按说明取回。

## 底盘测速与里程计标定（已完成：极性修正、轮径 54mm、误差 <3%）

| 文件 | 原用途 |
|---|---|
| `verify_ros_chain.sh` | 端到端链路脚本；依赖的 `chassis_ros_check.py` 从未存在，实际不可用 |
| `chassis_test.py` / `chassis_direct_test.sh` | 定速定时驱动 + 轮速回读 |
| `chassis_diag.py` | 串口/固件诊断读数 |
| `speed_watch.py` | 实时速度监视 TUI |

## 语义避障验收（已完成）

| 文件 | 原用途 |
|---|---|
| `check_global_semantic.py` | 全局语义代价图覆盖率验收 |
| `verify_semantic.sh` | 视觉语义链路自检 |
| `view_semantic_cloud.py` | 终端 ASCII 看 `/semantic_obstacles` |
| `probe_depth.py` | 检测框内深度有效点数 |
| `check_extrinsics.py` | 相机外参（离地高/俯仰）检查 |

## 网页/4G 联调残留（`_` 前缀为当时的临时排查）

| 文件 | 原用途 |
|---|---|
| `fake_device.py` | 绕过 remote_bridge 直发 MQTT 的旧模拟器（已被 fake_chassis + 真 bridge 取代） |
| `smoke_test.sh` | 网页链路自检（依赖 fake_device，已失效） |
| `_probe_*.sh` `_status*.sh` `_net_status.sh` `_4g_state.sh` `_restart_bridge.sh` `_patch_net*.py` | 网页/桥/4G 排查一次性脚本 |
| `start_astracam.sh` / `start_usbcam.sh` | 被 `restart_cam.sh` / `start_cam_from_ros.sh` 取代 |
| `fix_cam_lidar.sh` | 空文件 |

## 环境/硬件自检与杂项

| 文件 | 原用途 |
|---|---|
| `check_web_env.sh` / `hw_inventory.sh` / `_ver.sh` | 装环境时的一次性检查 |
| `enable_ec25.sh` | EC25 旧拨号方案（现用 `dial_4g_qmi.sh`） |
| `pkg_create` | 早期包规划草稿（与实际包结构已不符） |
| `robot_localization_debug.txt` | EKF 调试输出残留 |
| `.tmp_fix_eol.py` | CRLF→LF 一次性修复脚本 |
| `.tmp_fp_test.py` | 语义投影节点加载测试残留 |

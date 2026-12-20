# X5 ROS2 远程升级（Phase 1）

目标：让开发机交叉编译出的 `cerberus_*` ROS2 包可以经网页/HTTP 远程升级
到 RDK X5 板端，无需 SSH 手工替换二进制。固件（GD32）升级暂不在此目录。

## 文件

| 文件 | 运行位置 | 用途 |
|---|---|---|
| `make_release.py` | 开发机 | 从 `build/cross/install` 打 OTA 包（tar.gz + manifest + sha256） |
| `ota_apply.py` | 板端 | 校验、停栈、备份、替换、启动、健康检查、失败自动回滚 |
| `../web/panel.py` | 板端 | `/api/ota/upload`、`/api/ota/start`、`/api/ota/status` |

## 1. 开发机打包

先确保交叉编译产物是最新的：

```bash
./tools/cerberus.sh cross
./tools/cerberus.sh release          # 等价于 python3 TOOLS/ota/make_release.py
```

默认输出到 `releases/`：

```
releases/cerberus-<version>-aarch64.tar.gz
releases/cerberus-<version>-aarch64.tar.gz.sha256
```

只打包 `cerberus_*` 包；`astra_camera` / `astra_camera_msgs` /
`ydlidar_ros2_driver` 被强制排除，避免交叉 ABI 导致相机崩溃。包内只包含
运行时需要的 `lib/<pkg>/`、`lib/*.so*`、`share/<pkg>` 数据文件，不覆盖板端
已有的 colcon/ament 环境脚本，也不包含 `astra_camera`。

## 2. 板端手动升级（先测试）

把包传到板子或通过 panel 上传后：

```bash
# 板上（root）
python3 /root/ros2_ws/TOOLS/ota/ota_apply.py \
  --ws-root /root/ros2_ws \
  --probe http://127.0.0.1:8095 \
  --archive /root/ros2_ws/.ota/incoming/cerberus-xxx.tar.gz
```

升级器会自动：

1. 校验 manifest、架构、逐文件 sha256
2. 检查探针状态：未建图、未探索、模式为 `idle`/`estop`
3. 停 `cerberus-stack`、`cerberus-probe`
4. 备份当前被替换包到 `/root/ros2_ws/.ota/backups/<run-id>/`
5. 覆盖运行时文件
6. 启动 `cerberus-probe` → 启动 `cerberus-stack`
7. 等待 `/status` 的 `stack_active`、`/health` 的 `odom`/`mode` 为 `ok`、
   `/system` 节点数 ≥ `--min-nodes`（默认 8）
8. 失败自动恢复备份并重启旧版本

状态写入 `/root/ros2_ws/.ota/state.json`，日志在
`/root/ros2_ws/.ota/logs/`。

## 3. 面板/远程接口

板端 `panel.py` 新增：

- `GET /api/ota/status`：当前版本、升级状态、进度、备份、上传包列表
- `POST /api/ota/upload?filename=xxx.tar.gz`：上传升级包（raw body）
- `POST /api/ota/start`：
  ```json
  {"archive": "upload-xxx.tar.gz", "sha256": "可选"}
  ```
  或
  ```json
  {"url": "http://<开发机IP>:8899/cerberus-xxx.tar.gz", "sha256": "可选"}
  ```

远程触发示例（开发机起临时 HTTP 服务）：

```bash
cd releases
python3 -m http.server 8899 --bind 0.0.0.0
# 另开终端，经车上的 panel 触发（假设车 IP 为 <board-ip>）
curl -s -X POST http://<board-ip>:8080/api/ota/start \
  -H 'Content-Type: application/json' \
  -d '{"url":"http://<dev-ip>:8899/cerberus-xxx-aarch64.tar.gz"}'
curl -s http://<board-ip>:8080/api/ota/status | python3 -m json.tool
```

也可以先上传再触发：

```bash
curl -s -X POST \
  'http://<board-ip>:8080/api/ota/upload?filename=cerberus-xxx-aarch64.tar.gz' \
  --data-binary @releases/cerberus-xxx-aarch64.tar.gz
curl -s -X POST http://<board-ip>:8080/api/ota/start \
  -H 'Content-Type: application/json' \
  -d '{"archive":"upload-....tar.gz"}'
```

安全约定：`/api/ota/start` 在 panel 和 `ota_apply.py` 两处都会检查车辆状态；
建图、探索、保存地图、导航目标中、人工接管或非 `idle`/`estop` 模式都会拒绝。
面板当前无认证，只应暴露在可信局域网/VPN 内；对外暴露前必须给 panel 加
`--auth-user/--auth-pass`。

# 在电脑上开发 cerberus（等同板子原生体验）

## 结论：不用 Docker、不用 SSH 做日常开发

| 需求 | 谁来做 | 延迟 |
|---|---|---|
| 打字就报错、跳转、补全、悬停看类型 | **clangd**（本地读 sysroot） | **0（即时）** |
| 编译验证 | `cerberus build`（x86） | 1~3 秒 |
| 出板上产物 | `cerberus cross`（增量） | **6 秒** |
| 部署 + 跑 | `cerberus install` | 十几秒 |

对比板子编译（实测）：**改一个 cpp 要 41 秒，连无改动都要 39 秒**。原因不在网络，是 RK3588 CPU 差一个数量级。

---

## 一次性配置

### 0. 先跑 bootstrap

```bash
./tools/cerberus.sh bootstrap     # 装依赖 + 问一次板子 IP + 拉 sysroot + 建构建树
```

幂等，可重复跑。下面的步骤 bootstrap 都会自动处理，此处保留作原理说明。

### 1. VSCode 用 Remote-WSL 打开工程

```
\\wsl$\Ubuntu-22.04\home\<你的用户名>\cerberus\src
```

或在 WSL 终端里 `cd ~/cerberus/src && code .`

### 2. 装两个扩展

- **clangd**（`llvm-vs-code-extensions.vscode-clangd`）
- **CMake Tools** 可选，但要在设置里关掉 configure

**不要装** Microsoft C/C++ 的 IntelliSense（`.vscode/settings.json` 里已禁用）。

### 3. 配置已经写好了

```
src/.vscode/settings.json    clangd 参数
src/.vscode/tasks.json       编译/部署任务（Ctrl+Shift+B）
src/.clangd                  补 -std=c++17 等
```

关键参数说明：

```jsonc
"clangd.path": "/usr/bin/clangd-14",
"clangd.arguments": [
  "--compile-commands-dir=${workspaceFolder}/../build/cross/build",  // 用相对路径，工程可搬动
  "--query-driver=/usr/bin/aarch64-linux-gnu-*",   // 让 clangd 用交叉编译器
  "--background-index",
  "--clang-tidy=false"
]
```

`--query-driver` 是核心：没有它 clangd 会用 x86 的默认 include 解析，报一堆假的
"找不到 <bits/xxx.h>"；有了它 clangd 会去问 `aarch64-linux-gnu-g++` 要真实的
系统头文件列表。

### 4. 生成索引（第一次用）

```bash
cerberus cross
```

这会把 18 个包的 `compile_commands.json` 合并成一份（35 个编译单元）。
之后改代码时 `cerberus cross` 会自动更新它。

clangd 会花几十秒建后台索引，之后就一直可用。

---

## 验证过的事实

clangd 拿到的解析参数（实测日志）：

```
got target: "aarch64-linux-gnu"
-triple aarch64-unknown-linux-gnu
-std=c++17
-isystem <工程根>/sysroot/opt/ros/humble/include/rclcpp
... 共 138 个 ROS include
```

故意写错代码，clangd 立刻报：

```
[missing_type_specifier] Line 13: C++ requires a type specifier for all declarations
```

---

## 日常循环

```bash
# 1. VSCode 里改代码，clangd 即时给红波浪线
# 2. Ctrl+Shift+B → "cerberus: 交叉编译"（6 秒，错误进 Problems 面板）
# 3. 看板上效果
cerberus deploy cerberus_probe_cpp     # 推二进制到 /tmp/xbuild
cerberus install cerberus_probe_cpp    # 停栈替换 + 重启
cerberus status                       # 看栈/节点/端口
```

F5 调试目前**不支持真正的板上断点**（那需要 gdbserver + 网络往返）。
但你可以：
- `cerberus build` 后本地跑 x86 版本调试**算法逻辑**（不碰硬件）
- 板上用 `ros2 topic echo` / `stack.log` 看行为

---

## 为什么不用 Docker

| Docker 方案 | 能解决 | 代价 |
|---|---|---|
| x86 容器 | 依赖隔离（已手动解决完） | 挂载源码跨文件系统更慢 |
| aarch64 + QEMU | ❌ 编不了 hbDNN / OpenNI2 / ydlidar（板子专有闭源） | **慢 10~20 倍**，6 秒变 1~2 分钟 |
| buildx | ❌ 还是要 sysroot | 和现在一样 |

**交叉编译的坑全在目标板上**（sysroot 缺库、ROS 导出路径写死、板子专有 .so），
镜像里不会有这些东西，除非把板子文件系统打进镜像——那就是换个形式存 sysroot，
问题一个没少。

---

## 为什么不用 SSH 做日常开发

- **板子编译本身就要 41 秒**，SSH 快慢无关紧要，瓶颈在 CPU
- Remote-SSH 的 IntelliSense 跑在板子上，索引 35 个编译单元 + 138 个 include
  目录，RK3588 上会持续吃 1~2 核
- 你现在 WSL→板子 `ssh board` 已经 0.6 秒，需要时随时可用，但日常不必依赖它

---

## 目录

```
<工程根>/            ← 可放在任意路径、任意用户名下
├── tools/          工具链 + 脚本 + 文档
│   ├── cerberus.sh ← 统一入口（软链到 /usr/local/bin/cerberus）
│   ├── board.env   板子地址（本机私有，不进仓库）
│   ├── sync-sysroot.sh
│   └── fix-abs-paths.py
├── sysroot/        aarch64 目标根文件系统（~730M，从自己板子拉）
├── src/        ← VSCode 打开这里（17 个目录 / 18 个 ROS 包）
│   ├── .vscode/    clangd / tasks 配置
│   └── .clangd
├── build/native/      x86 构建树
└── build/cross/       交叉构建树
    └── build/compile_commands.json  ← clangd 索引来源
```

> 所有脚本都从自身位置反推工程根，**没有硬编码绝对路径**。
> 换电脑、改目录名、换用户名都不需要修改任何文件。

---

## 命令速查

| 命令 | 作用 | 耗时 |
|---|---|---|
| `cerberus build [pkg]` | x86 编译（快速语法检查） | 1~3 秒 |
| `cerberus cross [pkg]` | 交叉编译 aarch64 | 增量 6 秒 |
| `cerberus deploy [pkg]` | cross + 推到板子 /tmp/xbuild | ~10 秒 |
| `cerberus install [pkg]` | cross + 停栈替换 + 重启 | ~20 秒 |
| `cerberus status` | 栈/节点/端口 | 1 秒 |
| `cerberus sync` | 从板子拉全部源码 | ~10 秒 |
| `cerberus push [pkg]` | 源码推回板子 | ~5 秒 |
| `cerberus sysroot-add <路径>` | 从板子补文件进 sysroot | 视大小 |
| `cerberus board [set <host>]` | 查看/设置板子地址（每人不同） | 1 秒 |
| `cerberus bootstrap` | 新机器一键配环境（幂等） | 5~10 分 |

不带包名 = 全部 18 个 ROS 包，按依赖顺序编译。
（`src/` 下是 17 个目录，其中 `ros2_astra_camera/` 内含
`astra_camera` 与 `astra_camera_msgs` 两个包。）

### 板子地址怎么配

每人 Tailscale IP 不同，只需配一次：

```bash
cerberus board set root@<你的板子IP>   # 写入 tools/board.env（不进仓库）
cerberus board                        # 查看配置与连通性
```

生效优先级：环境变量 `BOARD_HOST` > `tools/board.env` > `~/.config/cerberus/board.env`。
若 `~/.ssh/config` 里有 `Host board`，优先用它（可自定义密钥/端口）。

---

## 已解决的板子专有库（都在 sysroot 里）

| 库 | 来源 | 备注 |
|---|---|---|
| hbDNN | `/usr/include/dnn` + `/usr/lib/libdnn.so` | BPU 推理，只有 aarch64 |
| OpenNI2 | `/usr/include/openni2` + `/usr/lib/.../libOpenNI2.so` | Astra 深度相机 |
| ydlidar_sdk | `/usr/local/lib/libydlidar_sdk.a` | 激光雷达，静态库 |
| libuvc | `/usr/local/...` | USB 相机，补了 .pc |
| glog | `/usr/lib/.../libglog.so` | astra 依赖 |

`x86 原生编译` 时这些都是 aarch64 版，用不了，所以：
- `ydlidar` 我单独从 GitHub 编了 x86 版装到 `/usr/local`
- `hbDNN` 在 x86 上直接跳过（`CMakeLists.txt` 里改成 WARNING + return）
- `OpenNI2` 在 x86 上装的是系统 apt 版
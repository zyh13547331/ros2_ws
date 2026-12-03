# 快速上手（5 分钟）

## 第 0 步：一条命令配好环境（新机器必做）

```bash
git clone <仓库地址> ~/cerberus
cd ~/cerberus
./tools/cerberus.sh bootstrap
```

它会依次检查系统、装依赖、问一次**你自己板子的 IP**、从板子拉 sysroot、
建构建树，最后试编一个包验证。

**依赖缺失时**会自动提示，加上 `--install-deps` 让它用 apt 装（需要 sudo）：

```bash
./tools/cerberus.sh bootstrap --install-deps
```

> ROS 2 Humble 需要先加 ROS 源，脚本**不会**代加源（避免改动系统配置），
> 缺 ROS 时会打印完整安装指引后退出。

> 板子 IP 每人不同（Tailscale 地址），只需填一次，存在 `tools/board.env`（不进仓库）。
> 之后用 `cerberus board` 随时查看，`cerberus board set <user@ip>` 可改。

`bootstrap` 是**幂等**的——中途失败、断了、换板子了，直接再跑一遍即可。

---

## 第 0.5 步：进 WSL（仅 Windows）

Windows 终端里：

```powershell
wsl -d Ubuntu-22.04
```

或直接用 VSCode 的 Remote-WSL 打开工程（见第 2 步）。

---

## 第 1 步：确认命令能用

```bash
cerberus doctor
```

逐项检查目录 / 工具链 / 板子连通 / 编辑器配置，全绿即可开工。

**如果提示 `command not found`**：

```bash
# 让 bootstrap 装好的软链生效，或临时用绝对路径
export PATH=$PATH:/usr/local/bin
./tools/cerberus.sh doctor
```

> 软链在 `/usr/local/bin/cerberus`（bootstrap 会提示你创建）。

---

## 第 2 步：VSCode 打开工程

### 方式 A：Remote-WSL（推荐）

1. VSCode 装 **Remote - WSL** 扩展
2. `Ctrl+Shift+P` → `WSL: Connect to WSL`
3. `Ctrl+K Ctrl+O` 打开文件夹：
   ```
   ~/cerberus/src          （或你 clone 到的任意路径）
   ```

### 方式 B：Windows 路径直接打开

```
\\wsl$\Ubuntu-22.04\home\<你的用户名>\cerberus\src
```

> ⚠️ 方式 B 能看能改，但比方式 A 慢（跨 9p 文件系统）。长期用建议 A。

### 再装一个扩展

**clangd** —— 扩展 ID：`llvm-vs-code-extensions.vscode-clangd`

装完右下角会提示下载 clangd 语言服务器，**点"取消"**（我们已经装了 `/usr/bin/clangd-14`，
配置里已指定路径）。

---

## 第 3 步：第一次建索引

```bash
cd ~/cerberus/build/cross
cerberus cross
```

看到 `合并 compile_commands.json: 35 个编译单元` 就成了。

然后回 VSCode，底部状态栏会出现 clangd 的索引进度，等它跑完（约 30 秒）。

之后**打字就报错、Ctrl+点击跳转、悬停看类型**全部可用。

---

## 日常三条命令

```bash
# 改完代码，先快速查语法（1~3 秒）
cerberus build cerberus_probe_cpp

# 出板上产物（增量 4 秒）
cerberus cross cerberus_probe_cpp

# 部署到板子并重启（约 30 秒）
cerberus install cerberus_probe_cpp
```

**不是每次都要全跑**：clangd 已经在你打字时实时检查了，`build` 只是二次确认。

### 什么时候不用交叉编译

交叉编译是日常首选（开发机上快得多）。但下面几种情况要直接在板子上编
（`cerberus board-build`）：

| 场景 | 为什么交叉编译不行 |
|---|---|
| 板端新装了库/改了系统头文件 | sysroot 是快照，不会自动跟着变；先 `cerberus sysroot-add` 也行 |
| 需要真机验证第三方位 | 交叉链接靠 `--allow-shlib-undefined` 放过了运行时缺库 |
| 排查“板上跑的版本和编的不一致” | 板端 `colcon build` 产物直接覆盖 install/ |

```bash
cerberus board-build                    # 板端全量编译
cerberus board-build cerberus_msgs      # 只编指定包（含其依赖）
```

板端编译约 15 秒/小包，全量 41 秒~2 分钟（RK3588 八核）。
它会自动 source `/opt/ros/humble` 与 `/opt/tros/humble`（BPU 运行时），
用 `--symlink-install` 避免反复拷文件。

---

## VSCode 里怎么做（不用记命令）

`Ctrl+Shift+B` 打开任务列表：

| 任务 | 等价命令 |
|---|---|
| cerberus: 交叉编译（当前工程） | `cerberus cross` |
| cerberus: 交叉编译全部 18 包 | `cerberus cross` |
| cerberus: 部署到板子 | `cerberus deploy` |
| cerberus: 部署并重启栈 | `cerberus install` |
| **cerberus: 板子状态** | `cerberus status` |
| cerberus: x86 语法快检 | `cerberus build` |
| cerberus: 环境自检 | `cerberus doctor` |

编译错误会出现在 **Problems 面板**（`Ctrl+Shift+M`），点一下跳到源码行。

---

## 具体场景怎么操作

### 场景 1：改一个 C++ 节点

```bash
# 1. VSCode 里改 src/cerberus_probe_cpp/src/poi_store.cpp
#    → 打字时 clangd 就报错了，先修到没有红波浪线
# 2. 编译确认
cerberus cross cerberus_probe_cpp
# 3. 上车
cerberus install cerberus_probe_cpp
```

### 场景 2：改 Python（面板、launch）

Python 不需要编译。`panel.py` 在板子上是**直接运行的**：

```bash
# 把改好的 panel.py 推到板子
cerberus push         # 推全部源码
# 或只推面板
ssh board 'systemctl restart cerberus-panel'
```

> `panel.py` 路径：`src/TOOLS/web/panel.py`

### 场景 3：加了新的系统库

比如代码里 `#include <newlib/foo.h>` 编不过：

```bash
# 从板子上取（如果板子上有）
cerberus sysroot-add /usr/include/newlib /usr/lib/aarch64-linux-gnu/libnewlib.so

# 如果是 x86 也要用，另外装 apt
sudo apt install libnewlib-dev
```

### 场景 4：从板子拉最新代码

板子上直接改过东西？拉回来：

```bash
cerberus sync
```

> ⚠️ 这会用**板子上的源码覆盖**本地 `src/` 下所有包。你的改动如果只在 WSL 没推到板子，会丢。
> 脚本会先要求输入 `yes` 确认；非交互环境直接中止。
> 先用 `cerberus push` 推上去，或者先 `git status` 看看。

### 场景 5：只想看板子什么状态

```bash
cerberus status
```

输出：

```
栈:   active
节点: 41
probe: 200 0.034s
video: 200 0.001s
panel: 200 0.004s
```

---

## 出了问题怎么查

### clangd 满屏红波浪线，但能编译通过

```bash
# 重新生成索引
cd ~/cerberus/build/cross && cerberus cross
# 然后在 VSCode 里 Ctrl+Shift+P → clangd: Restart language server
```

### clangd 提示找不到 <bits/xxx.h>

`.vscode/settings.json` 里的 `--query-driver` 丢了。检查：

```bash
grep query-driver ~/cerberus/src/.vscode/settings.json
# 应该有：--query-driver=/usr/bin/aarch64-linux-gnu-*
```

### 编译报 "cannot find -lxxx"

sysroot 里缺库。从板子补：

```bash
cerberus sysroot-add /usr/lib/aarch64-linux-gnu/libxxx.so
```

然后清缓存重编：

```bash
cd ~/cerberus/build/cross && rm -rf build/<包名> && cerberus cross <包名>
```

### `cerberus install` 后栈没起来

```bash
ssh board 'systemctl status cerberus-stack --no-pager | head -15'
ssh board 'tail -30 /var/log/cerberus/stack.log'
```

### ssh board 连不上

```bash
# 看 WSL 有没有多余的 tailscaled 抢路由
ps -ef | grep [t]ailscaled
# 有就杀掉
sudo pkill tailscaled

# 验证
ssh -o BatchMode=yes board hostname
```

---

## 目录为什么这么大？（1.6G → 可清到 0.86G）

`cerberus` 里有 5 个目录，**源码只占 45M**：

| 目录 | 大小 | 是什么 | 能删吗 |
|---|---|---|---|
| `sysroot/` | ~730M | aarch64 目标根文件系统（板子的 ROS + 系统库 + 头文件） | ❌ 交叉编译必需 |
| `build/cross/` | 415M | 交叉编译的 build + install | ✅ `cerberus clean` |
| `build/native/` | 382M | x86 编译的 build + install | ✅ `cerberus clean` |
| `src/` | **45M** | **你的源码**（17 目录 / 18 个 ROS 包） | ❌ 这是本体 |
| `cross/` | 60K | 脚本 + 文档 | ❌ |

### 各占大头的具体文件

**`sysroot/` ~730M**

```
438M  usr/include        头文件
  └ 162M  boost           （PCL/astra 依赖）
  └  24M  c++             （交叉 C++ 头）
  └  23M  aarch64-linux-gnu（系统头）
  └  13M  pcl-1.12
  └ 9.7M  eigen3
  └ 7.6M  opencv4
283M  opt/ros/humble     板子的 ROS 库与头文件
 41M  root/ros2_ws/install/cerberus_msgs
```

**`build/cross/build/astra_camera` 约 200M** —— 这一个包就占了一半构建量，其中
`libastra_camera.so` 自己就 48M（它静态吃进了大量 OpenCV/PCL 符号）。

**源码里也藏了 33M 的"非代码"**：

```
19M  cerberus_vision_cpp/models   YOLO 模型文件
14M  cerberus_mapping/maps        PGM 栅格地图
```

这两个是从板子同步过来的真实数据，不是构建产物，删了板子会少东西。

### 清理命令

```bash
cerberus size            # 看各目录占用
cerberus clean           # 清中间产物（1.4G → 0.86G，省 550M）
cerberus clean --all     # 连 CMake 缓存一起清（更彻底，但下次要全量重编）
```

`clean` 之后第一次编译 30 秒左右，之后增量仍是 1~4 秒。

### 已经清掉的冗余（62M）

- `ws-*/log/` 里的 1811 个历史构建日志文件（26M）
- `sysroot/usr/include/vtk-9.1`（25M）+ `vulkan`（11M）—— 全仓 0 处引用，
  是同步 sysroot 时 `rsync` 顺带拉过来的

---

## 命令速查（完整）

| 命令 | 作用 |
|---|---|
| `cerberus help` | 列出所有子命令 |
| `cerberus doctor` | **环境自检**：目录/工具链/板子/编辑器逐项检查 |
| `cerberus size` | 看各目录占用 |
| `cerberus build [pkg]` | x86 编译（1~3 秒，快速语法检查） |
| `cerberus cross [pkg]` | 交叉编译 aarch64（增量 4 秒） |
| `cerberus deploy [pkg]` | cross + 推到板子 /tmp/xbuild |
| `cerberus install [pkg]` | cross + 停栈替换 + 重启 |
| `cerberus status` | 板子栈/节点/端口 |
| `cerberus clean [--all]` | 清构建产物 |
| `cerberus sync` | 从板子拉全部源码（⚠️ 覆盖本地） |
| `cerberus push [pkg]` | 源码推回板子 |
| `cerberus sysroot-add <路径>` | 从板子补文件进 sysroot |
| `cerberus board` | **查看**板子地址配置与连通性 |
| `cerberus board set <user@ip>` | **设置**自己板子的地址（每人不同） |
| `cerberus board-build [pkg]` | **板端原生编译**（交叉编译的备用方案） |
| `cerberus bootstrap [--install-deps]` | **新机器一键配环境**（幂等，可重复跑） |

---

## 目录速查

```
cerberus/                       ← 仓库根 = 工程根
├── src/        ← 17 个目录 / 18 个 ROS 包（VSCode 打开这个）
├── TOOLS/          板端运维脚本（stack/web/check/bench/test/migrate_x5）
├── sysroot/        aarch64 目标根文件系统（~730M，从自己板子拉，不入库）
├── build/          编译产物（不入库）
│   ├── native/     x86 编译树
│   └── cross/      aarch64 编译树
│       └── build/compile_commands.json  ← clangd 读这个
├── .github/workflows/lint.yml    CI（shell/python/json/卫生检查）
└── tools/
    ├── cerberus.sh      统一命令
    ├── aarch64-toolchain.cmake  交叉编译工具链
    ├── board.env        你的板子地址（本机私有，不入库）
    ├── board.env.example 配置模板
    ├── sync-sysroot.sh  从板子拉 sysroot
    ├── fix-abs-paths.py 修补 sysroot 里的绝对路径
    ├── ci/check-json.py CI 用（支持 JSONC 注释）
    ├── README-dev.md    完整技术文档（含所有坑）
    └── README-quick.md  本文件
```

> 工程可放在任意路径、任意用户名下——所有脚本都从自身位置反推根目录，
> 没有硬编码的绝对路径。换电脑/J 级目录迁移都不需要改文件。

换电脑重建 sysroot 时看 `README-dev.md`（工具链原理与踩坑记录）。
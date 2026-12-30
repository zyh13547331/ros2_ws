#!/bin/bash
# cerberus 统一工具（在 WSL 里跑）
#
# 本文件是 tools/cerberus.sh，全局命令名是 `cerberus`（软链到 /usr/local/bin）。
# 没有建软链时用相对路径调用：./tools/cerberus.sh <子命令>
#
# 用法（下面统一写 `cerberus`，即 ~/cerberus/tools/cerberus.sh）：
#   cerberus sync              从板子拉全部源码
#   cerberus push [pkg...]     把源码推回板子
#   cerberus build [pkg...]    x86 原生编译（3 秒级，查语法）
#   cerberus cross [pkg...]    交叉编译 aarch64（出板上产物）
#   cerberus deploy [pkg...]   交叉编译 + 推板上 + 校验依赖
#   cerberus install [pkg...]  交叉编译 + 停栈替换 + 重启 + 验证
#   cerberus release [args]    从 build/cross/install 打 OTA 发布包（releases/）
#   cerberus status            看板子状态
#   cerberus sysroot-add <路径...>  往 sysroot 补文件
#   cerberus size              看各目录占用
#   cerberus clean [--all]     清构建产物（--all 连 install 一起清）
#   cerberus doctor            环境自检（依赖/配置/连通性）
#   cerberus board [set <host>] 查看/设置板子地址（每人不同）
#   cerberus board-build [--stop-stack] [-j<N>] [pkg...]
#                              在板子上原生 colcon build（交叉编译的备用方案）
#                              默认并发按内存自动估算；--stop-stack 先停栈腾内存
#   cerberus bootstrap [--install-deps] 新机器一条命令配好环境（幂等）
set -eo pipefail

# 工程根目录由脚本自身位置反推：本脚本在 <root>/tools/ 下。
# 这样整套工具可以放在任意路径、任意用户名下运行，无需改脚本。
SELF_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
ROOT="$(cd "$(dirname "$SELF_PATH")/.." && pwd)"

SRC=$ROOT/src                  # 你的源码（唯一需要打开的地方）
SYSROOT=$ROOT/sysroot          # 板子文件系统副本
BUILD=$ROOT/build              # 全部编译产物（可随时删）
NATIVE=$BUILD/native           # x86 编译工作区
CROSS=$BUILD/cross             # aarch64 编译工作区
TOOLCHAIN=$ROOT/tools/aarch64-toolchain.cmake

# ---- sherpa_onnx 路径（语音包依赖）----
# 不要写死 python3.10：换 Python 版本 / 用 venv / conda 都会失效。
# 优先级：环境变量 SHERPA_ROOT_X86 > sherpa_onnx 自带查找 > 常见 dist-packages 扫描
# 找不到时不报错（只影响 cerberus_voice_cpp），交给 CMake 决定。
detect_sherpa_x86() {
  if [ -n "${SHERPA_ROOT_X86:-}" ]; then
    echo "$SHERPA_ROOT_X86"; return
  fi
  local p
  for p in $(python3 -c 'import sherpa_onnx,os;print(os.path.dirname(sherpa_onnx.__file__))' 2>/dev/null) \
           /usr/local/lib/python3.*/dist-packages/sherpa_onnx \
           /usr/lib/python3/dist-packages/sherpa_onnx \
           "$HOME"/.local/lib/python3.*/site-packages/sherpa_onnx; do
    [ -d "$p" ] || continue
    echo "$p"; return
  done
  echo ""
}
SHERPA_X86="$(detect_sherpa_x86)"
# 板端 sysroot 内的路径同样按 python3.* 通配，不锁定小版本
SHERPA_ARM=""
if [ -n "${SHERPA_ROOT_ARM:-}" ]; then
  SHERPA_ARM="$SHERPA_ROOT_ARM"
else
  for p in "$SYSROOT"/root/.local/lib/python3.*/site-packages/sherpa_onnx \
           "$SYSROOT"/usr/lib/python3/dist-packages/sherpa_onnx; do
    [ -d "$p" ] && { SHERPA_ARM="$p"; break; }
  done
fi
export ROS_DOMAIN_ID=99

# ---- 板子配置（每人不同，不进仓库）----
# 优先级：环境变量 BOARD_HOST > tools/board.env > ~/.config/cerberus/board.env
BOARD_CONF_LOCAL="$ROOT/tools/board.env"
BOARD_CONF_USER="${XDG_CONFIG_HOME:-$HOME/.config}/cerberus/board.env"
if [ -z "${BOARD_HOST:-}" ]; then
  for _c in "$BOARD_CONF_LOCAL" "$BOARD_CONF_USER"; do
    if [ -f "$_c" ]; then
      # shellcheck disable=SC1090
      . "$_c"
      [ -n "${BOARD_HOST:-}" ] && break
    fi
  done
fi
# 板子在 ~/.ssh/config 里的别名（有就优先用，便于各人自定义密钥/端口）
BOARD_ALIAS="${BOARD_ALIAS:-board}"
# 判定别名是否真的在 ~/.ssh/config 里定义过：
# 未定义时 `ssh -G <名>` 会把 hostname 原样返回成这个名字；定义过则返回真实主机。
_ssh_alias_defined() {
  ssh -G "$1" 2>/dev/null \
    | awk -v n="$1" '$1=="hostname"{print ($2!=n)?"yes":"no"; found=1; exit}
                     END{if(!found) print "no"}'
}
if [ "$(_ssh_alias_defined "$BOARD_ALIAS")" = "yes" ]; then
  BOARD="$BOARD_ALIAS"
else
  BOARD="${BOARD_HOST:-$BOARD_ALIAS}"
fi
# $CROSS/install/* 很关键：astra_camera_msgs 这类"只在本地编"的包，
# 产物落在 build/cross/install/<pkg>/share/<pkg>/cmake，是每包一个子目录，
# 不能只给 build/cross/install 一个总前缀。
#
# 必须在「编译前」实时重算，不能在脚本启动时算一次：
# toolchain 里 CMAKE_FIND_ROOT_PATH_MODE_PACKAGE=ONLY 会把 find_package
# 限制在 CMAKE_FIND_ROOT_PATH 内，colcon 自己往 CMAKE_PREFIX_PATH 里加的
# install 路径因此无效，只能靠 CERBERUS_LOCAL_PREFIX 显式列出。
# 若在启动时算，clean 之后 install 为空 → 前缀丢失 → astra_camera 找不到
# 同一次构建里刚编出来的 astra_camera_msgs。
compute_prefix_path() {
  LOCAL_PREFIXES=""
  for d in "$CROSS"/install/*/; do
    [ -d "$d" ] || continue
    # 去掉每个条目末尾的 /，拼接时才不会出现 //；末项后面不留 ;，
    # 避免 PREFIX_PATH 以分隔符结尾（CMake 能容忍，但空条目会出现在
    # 列表里，export 到环境变量后也容易误导排查）。
    d="${d%/}"
    LOCAL_PREFIXES="${LOCAL_PREFIXES:+$LOCAL_PREFIXES;}$d"
  done
  PREFIX_PATH="$SYSROOT/opt/ros/humble;$SYSROOT/root/ros2_ws/install/cerberus_msgs;$SYSROOT/usr;$SYSROOT/usr/share"
  # 注意：不能写成 `[ -n "$LOCAL_PREFIXES" ] && PREFIX_PATH=...`。
  # 在 set -e 下，条件为假时整条语句返回 1，脚本会当作错误直接退出
  # （表现为 cerberus cross 从零构建时静默 exit 1、无任何输出）。
  if [ -n "$LOCAL_PREFIXES" ]; then
    PREFIX_PATH="$PREFIX_PATH;$LOCAL_PREFIXES"
  fi
}

# 构建树懒创建：colcon 需要 <build树>/src 指向源码目录。
# 本脚本在 <root>/tools/ 下，<root>/build/<树>/src 到 <root>/src 正好是 ../../src，
# 与工程路径无关。
ensure_build_trees() {
  for t in native cross; do
    mkdir -p "$BUILD/$t"
    if [ ! -e "$BUILD/$t/src" ]; then
      ln -s ../../src "$BUILD/$t/src"
    fi
  done
}

# 包列表直接取源码目录（不依赖构建树，首次运行也能用）
# 注意：这里列的是"传输目录名"，用于 sync/push 与 deploy/install 的遍历。
# ros2_astra_camera 目录本身不是 ROS 包（其中 astra_camera/、astra_camera_msgs/
# 才是），所以不能只按 package.xml 过滤，否则整目录会被漏掉、astra_camera
# 找不到依赖。colcon build 不加选择时会自己递归找包。
ALL_PKGS=""
for d in "$SRC"/*/; do
  [ -d "$d" ] || continue
  case "$(basename "$d")" in
    __pycache__) continue ;;
  esac
  ALL_PKGS="$ALL_PKGS$(basename "$d") "
done

# colcon 的 --packages-up-to 只认"包名"，不认传输目录名。
# ros2_astra_camera 不是包名，直传会报
# "Package 'ros2_astra_camera' specified with --packages-up-to was not found"，
# 且 colcon 把它当空集合处理 → 构建什么都不做、退出码 0（静默失败）。
# 所以构建类命令的默认值必须用真实包名列表，不能用 ALL_PKGS。
list_build_pkgs() {
  local out=""
  local p
  for p in $(cd "$SRC" && find . -maxdepth 3 -name package.xml -printf '%h\n' \
                        | sed 's|^\./||' | xargs -r -n1 basename); do
    out="$out$p "
  done
  echo "$out"
}
BUILD_PKGS="$(list_build_pkgs)"

# ---- 板端工作区路径（可在 tools/board.env 里覆盖）----
BOARD_WS="${BOARD_WS:-/root/ros2_ws}"

# colcon 的退出码必须原样返回。
# 不能写 `colcon ... | grep ...`：① 管道里 colcon 的退出码会被 grep 掩盖；
# ② head 提前关闭管道会给 grep/colcon 发 SIGPIPE，配合 set -o pipefail
#    让整条链返回非 0，于是"编译成功"也报失败；反过来 colcon 真失败时，
#    只要输出里能 grep 到 Summary 也可能看起来正常。两种误判都会发生。
# 因此：colcon 全量输出重定向到日志文件，只把关键行筛出来显示，
#       最后显式返回 colcon 自己的退出码。
run_colcon() {
  local log="$1"; shift
  local rc=0
  # colcon 自己会建 log/，但首次运行（或 log 已被 clean）时父目录可能不存在，
  # 重定向会先于 colcon 执行而失败。这里先确保目录存在。
  mkdir -p "$(dirname "$log")"
  # 只保留最近 10 份构建日志，避免长期使用后 build/*/log 膨胀。
  # 必须 || true：没有旧日志时 ls 返回非 0，配合 set -e/pipefail 会终止脚本。
  { ls -1t "$(dirname "$log")"/build-*.log 2>/dev/null \
      | tail -n +11 | xargs -r rm -f ; } || true
  colcon "$@" >"$log" 2>&1 || rc=$?
  grep -E "Finished|Failed|error:|Error|Summary|not found" "$log" | head -60 || true
  # 没筛到任何关键行时，把日志末尾打出来，避免"静默无输出"
  if ! grep -qE "Summary|Failed|error:|Error|not found" "$log" 2>/dev/null; then
    echo "    （未匹配到关键行，日志末尾）"
    tail -20 "$log" 2>/dev/null | sed 's/^/    /' || echo "    （日志为空）"
  fi
  if [ "$rc" -ne 0 ]; then
    echo "    完整日志: $log"
  fi
  return $rc
}

case "${1:-help}" in

sync)
  shift
  ensure_build_trees
  # 危险操作：逐包 rm -rf 本地源码，再整体覆盖。必须显式确认。
  # 非交互环境（脚本/CI）用 -y / --yes 或 CERBERUS_YES=1 跳过。
  CONFIRM=0
  for arg in "$@"; do
    case "$arg" in
      -y|--yes) CONFIRM=1 ;;
      *)
        echo "用法: cerberus sync [-y|--yes]" >&2
        exit 2
        ;;
    esac
  done
  if [ "$CONFIRM" != "1" ] && [ "${CERBERUS_YES:-0}" != "1" ]; then
    echo "⚠️  这会用板子上的源码【覆盖】本地 $SRC 下的全部包："
    echo "     $(echo $ALL_PKGS | tr ' ' '\n' | head -5 | tr '\n' ' ') ... 共 $(echo $ALL_PKGS | wc -w) 个"
    echo "    本地未提交/未推送的改动会丢失。"
    if [ -t 0 ]; then
      printf "  继续？(yes/no) "
      read -r _ok || _ok=""
      case "$_ok" in
        yes|y|Y|YES) ;;
        *) echo "  已取消"; exit 1 ;;
      esac
    else
      echo "  非交互环境，已中止。确认无误后加 -y：cerberus sync -y" >&2
      exit 1
    fi
  fi
  if ! ssh -o BatchMode=yes -o ConnectTimeout=8 "$BOARD" "test -d $BOARD_WS/src" 2>/dev/null; then
    echo "✗ 板端 $BOARD_WS/src 不存在或 ssh 不通，已中止（未改动本地）" >&2
    exit 1
  fi
  echo "==> 从板子拉源码（$BOARD:$BOARD_WS/src）"
  for p in $ALL_PKGS; do
    rm -rf "$SRC/$p"
    ssh $BOARD "cd $BOARD_WS/src && tar czf - --exclude=__pycache__ $p" \
      | tar xzf - -C "$SRC"
    printf "    %s\n" "$p"
  done
  ;;

push)
  shift; PKGS=${*:-$ALL_PKGS}
  if ! ssh -o BatchMode=yes -o ConnectTimeout=8 "$BOARD" "test -d $BOARD_WS/src" 2>/dev/null; then
    echo "✗ 板端 $BOARD_WS/src 不存在或 ssh 不通" >&2
    exit 1
  fi
  echo "==> 推源码到板子（$BOARD:$BOARD_WS/src）"
  # 注意：这里的参数是**传输目录名**（src/ 下的子目录），不是 colcon 包名。
  # 两者常常不同：ros2_astra_camera 目录里装的是 astra_camera 包。
  # 【2026-12-12 修复】原来用 `[ -d ] || continue` 静默跳过不存在的目录，
  # 打错名字时一行输出都没有、退出码 0，看上去“推成功了”，
  # 实际板上源码还是旧的 → 再 board-build 出来的自然也是旧代码。
  # 现在改为显式报错、返回非 0。
  PUSHED=0; MISSING=""
  for p in $PKGS; do
    if [ ! -d "$SRC/$p" ]; then MISSING="$MISSING $p"; continue; fi
    tar czf - --owner=0 --group=0 --numeric-owner -C "$SRC" "$p" \
      | ssh $BOARD "tar xzf - --no-same-owner -C $BOARD_WS/src/"
    printf "    %s\n" "$p"
    PUSHED=$((PUSHED + 1))
  done
  if [ -n "$MISSING" ]; then
    echo "✗ 本地 $SRC 下不存在这些目录:$MISSING" >&2
    echo "  可用目录（前 20 个）：" >&2
    ls -1 "$SRC" | head -20 | sed 's/^/    /' >&2
    [ "$PUSHED" -eq 0 ] && exit 1
  fi
  ;;

build)
  shift; PKGS=${*:-$BUILD_PKGS}
  ensure_build_trees
  cd "$NATIVE"
  source /opt/ros/humble/setup.bash
  echo "==> x86 原生编译"
  # 全量时不加 --packages-select，让 colcon 按 package.xml 依赖顺序自己排
  # （vision 依赖 astra_camera_msgs / astra_camera，手写顺序会失败）
  if [ $# -eq 0 ]; then SEL=""; else SEL="--packages-up-to $PKGS"; fi
  SHERPA_ARGS=()
  # 不能写 `[ -n "$SHERPA_X86" ] && SHERPA_ARGS=...`：set -e 下条件为假
  # 会让整句返回 1 而直接退出脚本。
  if [ -n "$SHERPA_X86" ]; then SHERPA_ARGS=(-DSHERPA_ROOT="$SHERPA_X86"); fi
  run_colcon "$NATIVE/log/build-$(date +%Y%m%d-%H%M%S)-$$.log" build $SEL \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                 "${SHERPA_ARGS[@]}" \
    --event-handlers console_direct-
  ;;

release)
  shift
  exec python3 "$ROOT/TOOLS/ota/make_release.py" "$@"
  ;;

cross)
  shift; PKGS=${*:-$BUILD_PKGS}
  ensure_build_trees
  compute_prefix_path
  cd "$CROSS"
  source /opt/ros/humble/setup.bash
  echo "==> 交叉编译 aarch64"
  export CERBERUS_LOCAL_PREFIX="$LOCAL_PREFIXES"
  # 全量：不加选择，让 colcon 自己排依赖序
  # 指定包：用 --packages-up-to，把它的依赖一起编（astra_camera 依赖
  # astra_camera_msgs，vision 依赖 astra_camera，只 select 一个必然失败）
  if [ $# -eq 0 ]; then SEL=""; else SEL="--packages-up-to $PKGS"; fi
  SHERPA_ARGS=()
  if [ -n "$SHERPA_ARM" ]; then SHERPA_ARGS=(-DSHERPA_ROOT="$SHERPA_ARM"); fi
  time run_colcon "$CROSS/log/build-$(date +%Y%m%d-%H%M%S)-$$.log" build $SEL \
    --cmake-args \
      -DCMAKE_TOOLCHAIN_FILE=$TOOLCHAIN \
      -DCMAKE_PREFIX_PATH="$PREFIX_PATH" \
      "${SHERPA_ARGS[@]}" \
      -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  # 汇总 compile_commands.json 到 build/ 根：clangd 的 --compile-commands-dir
  # 只接受单一路径，而 colcon 会按包分散写。合并后编辑器才能全仓跳转。
  python3 - "$CROSS" <<'PYEOF'
import json, glob, os, sys
root = sys.argv[1]
out = []
for f in glob.glob(os.path.join(root, "build", "*", "compile_commands.json")):
    try:
        out.extend(json.load(open(f, encoding="utf-8")))
    except Exception:
        pass
if out:
    dst = os.path.join(root, "build", "compile_commands.json")
    json.dump(out, open(dst, "w", encoding="utf-8"), ensure_ascii=False)
    print(f"    合并 compile_commands.json: {len(out)} 个编译单元")
PYEOF

  # 剥掉交叉机构建目录和 sysroot 路径。
  # 不能只扫 */lib/*：Python 的 ROSIDL .so 在
  # local/lib/python3.*/dist-packages 下，之前会漏掉。
  fixed_n=0
  while IFS= read -r f; do
    rp=$(patchelf --print-rpath "$f" 2>/dev/null || true)
    [ -n "$rp" ] || continue
    clean_rp=""
    IFS=':' read -ra parts <<< "$rp"
    for part in "${parts[@]}"; do
      [ -n "$part" ] || continue
      case "$part" in
        "$SYSROOT"*|"$CROSS/build"*|"$CROSS/install"*|"$ROOT/build/cross"*)
          continue ;;
      esac
      if [ -n "$clean_rp" ]; then clean_rp="$clean_rp:$part"; else clean_rp="$part"; fi
    done
    if [ "$rp" != "$clean_rp" ]; then
      patchelf --set-rpath "$clean_rp" "$f" 2>/dev/null || continue
      fixed_n=$((fixed_n + 1))
      echo "    修正 rpath: $f"
    fi
  done < <(find "$CROSS/install" -type f 2>/dev/null)
  if [ "$fixed_n" -gt 0 ]; then
    echo "    共修正 $fixed_n 个文件（可执行 + 共享库）的 rpath"
  fi
  ;;

deploy)
  shift
  echo "==> 交叉编译（全量时不传参数，避开非包名目录）"
  "$0" cross "$@"
  # 传输用目录名：不带参数时推全部传输目录，否则推用户指定的
  PKGS=${*:-$ALL_PKGS}
  echo ""
  echo "==> 推到板子 /tmp/xbuild"
  ssh $BOARD "rm -rf /tmp/xbuild && mkdir -p /tmp/xbuild"
  cd "$CROSS/install"
  for p in $PKGS; do
    d="$p/lib/$p"
    [ -d "$d" ] || continue
    tar czf - --owner=0 --group=0 --numeric-owner -C "$d" . \
      | ssh $BOARD "tar xzf - --no-same-owner -C /tmp/xbuild"
  done
  ssh $BOARD 'cd /tmp/xbuild && ls -l | tail -12'
  ;;

install)
  shift
  echo "==> 交叉编译（全量时不传参数，避开非包名目录）"
  "$0" cross "$@"
  if [ "$#" -eq 0 ]; then
    INSTALL_PKGS="$BUILD_PKGS"
  else
    # cross 使用 --packages-up-to，因此安装也必须包含其依赖，
    # 且使用 colcon 包名而非源码传输目录名。
    INSTALL_PKGS="$(source /opt/ros/humble/setup.bash && \
      colcon list --base-paths "$SRC" --packages-up-to "$@" --names-only)"
    if [ -z "$INSTALL_PKGS" ]; then
      echo "✗ 没有找到需要安装的包" >&2
      exit 1
    fi
  fi
  echo ""
  echo "==> 停栈替换"
  cd "$CROSS/install"
  # 【2026-12-29】新包识别。板端替换逻辑是「按文件名找已存在的同名文件再覆盖」，
  # 全新出现的东西（explore_bridge、frontier_explorer、libgoal_capture_critic.so）
  # 因为板上找不到同名文件会被整个跳过 → 装完还是旧行为。新包改走整目录新增。
  NEW_PKGS=""
  for p in $INSTALL_PKGS; do
    if [ "$(ssh $BOARD "test -d $BOARD_WS/install/$p && echo yes || echo no")" != "yes" ]; then
      NEW_PKGS="$NEW_PKGS $p"
    fi
  done
  # 待推清单：每行 “源目录|文件名|类型”。
  #   bin：install/<pkg>/lib/<pkg>/<exe>（colcon 的 libexec 约定）
  #   lib：install/<pkg>/lib/<name>.so*（colcon 把共享库放在 lib/ 根，
  #        不在 lib/<pkg>/ 里）
  #
  # 【2026-12-12 修复】原来只扫 lib/<pkg>/，于是 **.so 从来不会被推送**，
  # `cerberus install astra_camera` 只换了 node 可执行文件、库还是旧的，
  # 表现为「编译明明成功了，板上行为一点没变」或 ABI 不匹配直接崩。
  ITEMS=""
  for p in $INSTALL_PKGS; do
    d="$p/lib/$p"
    if [ -d "$d" ]; then
      for f in "$d"/*; do
        [ -f "$f" ] && ITEMS="$ITEMS
$d|$(basename "$f")|bin"
      done
    fi
    for f in "$p"/lib/*.so*; do
      [ -f "$f" ] && ITEMS="$ITEMS
$p/lib|$(basename "$f")|lib"
    done
  done
  # ---------------------------------------------------------------------
  # 【2026-12-13 护栏】拦住"交叉产物上板必崩"的那几个包。
  #
  # 背景：2026-12-12 相机崩溃循环 440 次，根因是把开发机交叉编译的
  # libastra_camera.so 推到板上。该库一打开设备就 SIGSEGV，崩在板端自带
  # liborbbec.so::checkOniStatuCode —— sysroot 的 libuvc/libOpenNI2 与
  # 板端 ABI 不一致，补 RPATH 也救不了。只能在板上原生编译。
  #
  # 为什么用【黑名单】而不是"含交叉路径就拦"：
  #   实测所有包的交叉产物都内嵌交叉构建路径（follow_cpp 24 处、
  #   chassis_cpp 23 处、vision_cpp 4 处……），这是 -g 调试信息里的
  #   源码路径，完全正常，它们上板跑得好好的。
  #   用"有路径就拦"会把这几个正常包全部误伤。
  # 只有深度依赖第三方 native 库的包才有 ABI 问题，目前已知就是
  # astra_camera（libuvc + libOpenNI2 + liborbbec）。以后发现新的一律加进来。
  # ---------------------------------------------------------------------
  CROSS_UNSAFE_PKGS="${CROSS_UNSAFE_PKGS:-astra_camera}"
  poison=""
  for p in $INSTALL_PKGS; do
    case " $CROSS_UNSAFE_PKGS " in
      *" $p "*) ;;
      *) continue ;;   # 不在黑名单，放行
    esac
    poison="$poison
  $p （交叉产物上板必崩，只能板端原生编译）"
  done
  if [ -n "$poison" ]; then
    echo "" >&2
    echo "✗ 拒绝部署以下包：$poison" >&2
    echo "" >&2
    echo "  它们依赖第三方 native 库（libuvc/libOpenNI2/liborbbec），" >&2
    echo "  sysroot 与板端 ABI 不一致，交叉产物无法运行。" >&2
    echo "  正确做法是在板子上原生编译：" >&2
    echo "    ssh root@<board> 'cd /root/ros2_ws/build/<pkg> && make -j1 <tgt>'" >&2
    echo "  或: cerberus board-build --stop-stack <pkg>" >&2
    echo "  确认无碍想强行部署，设 CROSS_UNSAFE_PKGS='' 再跑。" >&2
    exit 1
  fi
  # 用专用暂存目录，不要往板子 /tmp 根上撒文件：
  # 板端替换脚本若遍历 /tmp/*，会把无关文件（上次 deploy 的 /tmp/xbuild
  # 残留、其他进程的临时文件）也拿来做同名匹配，有误覆盖风险。
  STAGE_DIR="/tmp/.cerberus-stage"
  ssh $BOARD "rm -rf $STAGE_DIR && mkdir -p $STAGE_DIR/new_pkgs"
  printf '%s\n' "$ITEMS" | grep -v '^$' | while IFS='|' read -r dir name kind; do
    tar czf - --owner=0 --group=0 --numeric-owner -C "$dir" "$name" \
      | ssh $BOARD "tar xzf - --no-same-owner -C $STAGE_DIR"
    echo "    $kind  $name"
  done
  # 【2026-12-12 补】share/ 下的 config / launch / behavior_trees / maps 也要推。
  #
  # 原来这里只替换 lib/ 下的二进制，于是改了 yaml/xml/launch 之后
  # `cerberus install <pkg>` 会「假装成功」：二进制更新了，配置文件却还是旧的，
  # 板子上的行为与源码完全不一致（本车已经因此踩过一次：smoother_server
  # 起了但行为树里没有 SmoothPath，参数文件也没有 disc 源）。
  #
  # 数据文件按包打包，板端整目录覆盖（先备份再 rm -rf 再解包），
  # 避免旧文件残留造成「配置里有两个同名 key」这类隐蔽问题。
  # 新包整目录进暂存（含 share/ament_index 与 python 模块，缺了 ros2 launch 找不到包）
  if [ -n "$NEW_PKGS" ]; then
    for p in $NEW_PKGS; do
      [ -d "$p" ] || continue
      tar czf - --owner=0 --group=0 --numeric-owner -C "$CROSS/install" "$p" \
        | ssh $BOARD "tar xzf - --no-same-owner -C $STAGE_DIR/new_pkgs"
      echo "    新包  $p"
    done
  fi
  ssh $BOARD "mkdir -p $STAGE_DIR/share_tmp"
  # ---------------------------------------------------------------------
  # 【2026-12-30】aux 同步：install 的「按文件名找板端已存在文件再覆盖」覆盖不到
  # 的三类东西，长期一直没推 → 板端停在旧版：
  #   ① TOOLS/（网页面板 ui、bench、check、ota 脚本；panel 直接读盘上的 ui）
  #   ② 仓库根目录脚本（save_map.py / teleop.sh / mapping.sh / x5_protocol.py …）
  #   ③ share/ament_index（pluginlib 注册表等。新增插件不更新它 → pluginlib 报
  #      "class X does not exist"；本车 goal_capture_critic 就是这样让 Nav2 的
  #      controller_server 起不来、自主探索卡在 wait_map 的）
  # 用 rsync 覆盖（不加 --delete，避免删掉板端特有文件；排除 __pycache__）。
  echo "    aux TOOLS/ 根脚本 share/ament_index"
  if [ -d "$ROOT/TOOLS" ]; then
    rsync -a --exclude=__pycache__ --exclude='*.pyc' \
      "$ROOT/TOOLS/" "$BOARD:$BOARD_WS/TOOLS/"
  fi
  for f in "$ROOT"/*.py "$ROOT"/*.sh; do
    [ -f "$f" ] || continue
    rsync -a "$f" "$BOARD:$BOARD_WS/$(basename "$f")"
  done
  for p in $INSTALL_PKGS; do
    if [ -d "$p/share/ament_index" ]; then
      rsync -a "$p/share/ament_index/" "$BOARD:$BOARD_WS/install/$p/share/ament_index/"
    fi
  done
  for p in $INSTALL_PKGS; do
    [ -d "$p/share/$p" ] || continue
    tar czf - --owner=0 --group=0 --numeric-owner -C "$p/share" "$p" \
      | ssh $BOARD "tar xzf - --no-same-owner -C $STAGE_DIR/share_tmp"
    echo "    share $p"
  done
  # 板端替换脚本改用 heredoc 传输，避免把整段脚本塞进双引号里做多层转义
  # （原来 \$ 与 \" 混排，几乎无法阅读和修改）。
  # heredoc 用 'EOF' 引号包住 → 内容原样发送，本地不做任何变量展开；
  # 需要本地展开的 BOARD_WS / STAGE_DIR 通过参数传给板端。
  ssh $BOARD 'bash -s' -- "$BOARD_WS" "$STAGE_DIR" <<'REMOTE_EOF'
set -euo pipefail
BOARD_WS="$1"
STAGE_DIR="$2"
STACK_WAS_ACTIVE=0
if systemctl is-active --quiet cerberus-stack; then
  STACK_WAS_ACTIVE=1
fi
BACKUP_DIR="$BOARD_WS/.xbuild-backup/install-$(date +%Y%m%d-%H%M%S)-$$"
MANIFEST="$BACKUP_DIR/manifest"
mkdir -p "$BACKUP_DIR"
CHANGED=0
RESTART_DONE=0
finish_install() {
  rc=$?
  trap - EXIT
  set +e
  cleanup_failed=0
  if [ "$rc" -ne 0 ] && [ "$CHANGED" -eq 1 ]; then
    echo "    安装失败，回滚已替换文件" >&2
    systemctl stop cerberus-stack 2>/dev/null || true
    if [ -f "$MANIFEST" ]; then
      while IFS='|' read -r kind key dst; do
        [ -n "$dst" ] || continue
        case "$kind" in
          file)
            cp -a "$BACKUP_DIR/$key" "$dst" || {
              echo "✗ 回滚文件失败: $dst" >&2
              cleanup_failed=1
            }
            ;;
          dir)
            if ! rm -rf "$dst" || ! cp -a "$BACKUP_DIR/$key" "$dst"; then
              echo "! 回滚目录失败: $dst" >&2
              cleanup_failed=1
            fi
            ;;
          new)
            rm -rf "$dst" || cleanup_failed=1
            ;;
        esac
      done < <(tac "$MANIFEST")
    fi
  fi
  rm -rf "$STAGE_DIR" || {
    echo "✗ 无法清理暂存目录: $STAGE_DIR" >&2
    cleanup_failed=1
  }
  if [ "$STACK_WAS_ACTIVE" -eq 1 ] && [ "$RESTART_DONE" -eq 0 ]; then
    if systemctl start cerberus-stack \
      && systemctl is-active --quiet cerberus-stack; then
      echo "    栈: active"
    else
      echo "✗ 无法重新启动 cerberus-stack" >&2
      cleanup_failed=1
    fi
  fi
  [ "$rc" -ne 0 ] || [ "$cleanup_failed" -eq 0 ] || rc=1
  exit "$rc"
}
trap finish_install EXIT
if [ "$STACK_WAS_ACTIVE" -eq 1 ]; then
  systemctl stop cerberus-stack
fi
mkdir -p "$BOARD_WS/.xbuild-backup"
index=0
# 1) 二进制/库：按文件名匹配到板上的两个位置
#    (a) install/<pkg>/lib/<pkg>/<name>   可执行文件（libexec 约定）
#    (b) install/<pkg>/lib/<name>.so*     共享库（colcon 把 .so 放在 lib/ 根）
#    (b) 是 2026-12-12 补的：原来只找 (a)，.so 永远替换不到。
#    注意要包含符号链接（--symlink-install 下 install/ 里是 .so 的软链）。
while IFS= read -r f; do
  b=$(basename "$f")
  dst=$(ls -d "$BOARD_WS"/install/*/lib/*/"$b" 2>/dev/null | head -1 || true)
  if [ -z "$dst" ]; then
    dst=$(ls -d "$BOARD_WS"/install/*/lib/"$b" 2>/dev/null | head -1 || true)
  fi
  [ -z "$dst" ] && continue
  # --symlink-install 的包，install/ 里是符号链接，真实文件在 build/。
  # 必须写到 readlink -f 解析出的真实路径上，否则只换了个链接指向，
  # 内容仍是旧的。
  real=$(readlink -f "$dst")
  index=$((index + 1))
  cp -a "$real" "$BACKUP_DIR/$index"
  printf 'file|%s|%s\n' "$index" "$real" >> "$MANIFEST"
  CHANGED=1
  cp -f "$f" "$real"
  case "$b" in
    *.so*) : ;;   # 共享库不需要可执行位
    *)     chmod +x "$real" ;;
  esac
  printf '    替换 %s -> %s\n' "$b" "$real"
done < <(find "$STAGE_DIR" -maxdepth 1 \( -type f -o -type l \))
# 2) share/ 数据文件：整目录覆盖
if [ -d "$STAGE_DIR/share_tmp" ]; then
  for pkgdir in "$STAGE_DIR/share_tmp"/*; do
    [ -d "$pkgdir" ] || continue
    p=$(basename "$pkgdir")
    for d in "$BOARD_WS"/install/*/share/"$p"; do
      [ -d "$d" ] || continue
      index=$((index + 1))
      cp -a "$d" "$BACKUP_DIR/$index"
      printf 'dir|%s|%s\n' "$index" "$d" >> "$MANIFEST"
      CHANGED=1
      rm -rf "$d"
      cp -a "$pkgdir" "$d"
      printf '    替换 share %s\n' "$p"
    done
  done
fi
# 3) 新包：整目录新增（板上原本没有 install/<pkg>）
if [ -d "$STAGE_DIR/new_pkgs" ]; then
  for pkgdir in "$STAGE_DIR/new_pkgs"/*; do
    [ -d "$pkgdir" ] || continue
    p=$(basename "$pkgdir")
    mkdir -p "$BOARD_WS/install"
    index=$((index + 1))
    printf 'new|%s|%s\n' "$index" "$BOARD_WS/install/$p" >> "$MANIFEST"
    rm -rf "$BOARD_WS/install/$p"
    cp -a "$pkgdir" "$BOARD_WS/install/$p"
    CHANGED=1
    printf '    新增包 %s\n' "$p"
  done
fi
if [ "$CHANGED" -eq 0 ]; then
  echo "✗ 没有匹配到板端 install 产物，拒绝无变更安装" >&2
  exit 1
fi
rm -rf "$STAGE_DIR"
systemctl start cerberus-stack
sleep 10
systemctl is-active --quiet cerberus-stack
RESTART_DONE=1
echo "    栈: active"
REMOTE_EOF
  ;;

status)
  # 检查板端服务。注意 web_video_server(8090) 由 web_video:=true 决定，
  # 默认可能没起；此时 curl 返回 000，要区分"端口没监听"和"服务出错"。
  ssh $BOARD 'bash -s' <<'REMOTE_EOF'
echo "栈:   $(systemctl is-active cerberus-stack)"
echo "节点: $(source /opt/ros/humble/setup.bash 2>/dev/null; timeout 15 ros2 node list 2>/dev/null | wc -l)"
probe_http=$(curl -s -o /dev/null -w "%{http_code}" --max-time 3 http://127.0.0.1:8095/status)
printf "probe: %s\n" "$probe_http"
# 8090：先看端口有没有监听，再区分未启用 / 已启用但异常
if ss -tln 2>/dev/null | grep -q ":8090 "; then
  video_http=$(curl -s -o /dev/null -w "%{http_code}" --max-time 3 http://127.0.0.1:8090/health)
  printf "video: %s\n" "$video_http"
else
  printf "video: 未监听（web_video_server 未启动，launch 加 web_video:=true 可开）\n"
fi
panel_http=$(curl -s -o /dev/null -w "%{http_code}" --max-time 3 http://127.0.0.1:8080/)
printf "panel: %s\n" "$panel_http"
REMOTE_EOF
  ;;

size)
  echo "==> 目录占用"
  du -sh "$ROOT" | sed 's/^/ 总计 /'
  du -sh "$ROOT"/* 2>/dev/null | sort -hr | sed 's/^/   /'
  echo ""
  echo "==> 构建树细分"
  for t in native cross; do
    echo "  build/$t:"
    du -sh "$BUILD/$t"/* 2>/dev/null | sort -hr | sed 's/^/      /'
  done
  ;;

clean)
  shift
  ALL=0
  for a in "$@"; do
    case "$a" in
      --all) ALL=1 ;;
    esac
  done
  echo "==> 清理构建日志"
  rm -rf "$NATIVE/log" "$CROSS/log"
  if [ "$ALL" = "1" ]; then
    echo "==> 全清（build + install + log），下次编译要重新构建"
    rm -rf "$NATIVE/build" "$NATIVE/install" "$NATIVE/log" \
           "$CROSS/build" "$CROSS/install" "$CROSS/log"
  else
    echo "==> 清 build 里的中间产物（保留 CMake 缓存，增量编译仍然快）"
    find "$NATIVE/build" "$CROSS/build" -name "*.o" -delete 2>/dev/null || true
    find "$NATIVE/build" "$CROSS/build" -name "*.o.d" -delete 2>/dev/null || true
    rm -rf "$CROSS/install" "$NATIVE/install" 2>/dev/null || true
  fi
  df -h /home | tail -1 | sed 's/^/  磁盘剩余: /'
  ;;

doctor)
  echo "===== cerberus 环境自检 ====="
  ok(){ printf "  ✓ %s\n" "$1"; }
  bad(){ printf "  ✗ %s\n" "$1"; }

  echo ""
  echo "[目录]"
  for d in src build sysroot tools; do
    [ -d "$ROOT/$d" ] && ok "$d ($(du -sh "$ROOT/$d" 2>/dev/null | cut -f1))" || bad "$d 缺失"
  done
  [ -L "$NATIVE/src" ] && ok "build/native/src -> $(readlink "$NATIVE/src")" || bad "build/native/src 不是软链"
  [ -L "$CROSS/src" ]  && ok "build/cross/src  -> $(readlink "$CROSS/src")"  || bad "build/cross/src 不是软链"

  echo ""
  echo "[工具链]"
  command -v aarch64-linux-gnu-g++ >/dev/null && ok "aarch64-linux-gnu-g++ $(aarch64-linux-gnu-g++ -dumpversion)" || bad "交叉编译器缺失"
  command -v patchelf >/dev/null && ok "patchelf" || bad "patchelf 缺失"
  command -v clangd-14 >/dev/null && ok "clangd-14" || bad "clangd 缺失"
  [ -f /opt/ros/humble/setup.bash ] && ok "ROS 2 Humble" || bad "ROS Humble 缺失"
  # sherpa_onnx 只被 cerberus_voice_cpp 用到，缺了不影响其它包
  if [ -n "$SHERPA_X86" ]; then
    ok "sherpa_onnx(x86) $SHERPA_X86"
  else
    echo "  · sherpa_onnx(x86) 未找到，cerberus_voice_cpp 的 x86 编译会失败"
    echo "    可用 SHERPA_ROOT_X86=/path 指定"
  fi
  if [ -n "$SHERPA_ARM" ]; then
    ok "sherpa_onnx(arm) $SHERPA_ARM"
  else
    echo "  · sherpa_onnx(arm) 未找到，交叉编译 cerberus_voice_cpp 会失败"
    echo "    可用 SHERPA_ROOT_ARM=/path 指定"
  fi

  echo ""
  echo "[板子]"
  if ssh -o BatchMode=yes -o ConnectTimeout=8 $BOARD true 2>/dev/null; then
    ok "ssh $BOARD 通"
    # systemctl is-active 在 inactive/failed 时退出码非 0（inactive=3），
    # 会透传给 ssh，被顶部 set -e 捕获导致整个自检在此处中断。
    # 栈没起只是状态不是错误，必须吞掉退出码。
    st=$(ssh -o BatchMode=yes $BOARD 'systemctl is-active cerberus-stack' 2>/dev/null || true)
    [ "$st" = "active" ] && ok "整机栈 $st" || bad "整机栈 $st"
  else
    bad "ssh $BOARD 不通（检查 tailscaled / 网络）"
  fi

  echo ""
  echo "[编辑器]"
  # 编辑器配置在仓库根（重组后 src/ 只是包目录，.vscode/.clangd 在上一层）
  [ -f "$ROOT/.vscode/settings.json" ] && ok ".vscode/settings.json" || bad "缺 .vscode/settings.json"
  [ -f "$ROOT/.vscode/tasks.json" ]    && ok ".vscode/tasks.json"    || bad "缺 .vscode/tasks.json"
  [ -f "$ROOT/.clangd" ]               && ok ".clangd"               || bad "缺 .clangd"
  [ -f "$CROSS/build/compile_commands.json" ] && \
    ok "compile_commands.json ($(python3 -c 'import json;print(len(json.load(open("'"$CROSS/build/compile_commands.json"'"))))' 2>/dev/null) 个单元)" || \
    bad "缺 compile_commands.json（先跑 cerberus cross）"
  ;;

board-build)
  # 在板子上原生 colcon build（不交叉编译）。
  # 用途：板端装新库、改系统头文件、或需要在真机验证时使用。
  # 交叉编译（cerberus cross）仍是日常首选：开发机上快得多。
  #
  # 选项：
  #   --stop-stack   编译前停掉 cerberus-stack 腾出 ~1.5GB 内存（结束后自动拉起）
  #   -j<N>          指定并发（默认按可用内存自动估算，上限 nproc）
  # 环境变量 CERBERUS_BOARD_JOBS 可覆盖默认并发。
  shift
  BOARD_JOBS="${CERBERUS_BOARD_JOBS:-}"
  BOARD_STOP_STACK=0
  PKGS=""
  for a in "$@"; do
    case "$a" in
      --stop-stack) BOARD_STOP_STACK=1 ;;
      -j*) BOARD_JOBS="${a#-j}" ;;
      *) PKGS="$PKGS $a" ;;
    esac
  done
  PKGS="$(echo $PKGS)"
  if ! ssh -o BatchMode=yes -o ConnectTimeout=8 "$BOARD" "test -d $BOARD_WS/src" 2>/dev/null; then
    echo "✗ 板端 $BOARD_WS/src 不存在或 ssh 不通" >&2
    exit 1
  fi
  if [ -z "$PKGS" ]; then
    echo "==> 板端原生编译（全部包，$BOARD:$BOARD_WS）"
  else
    echo "==> 板端原生编译（$PKGS）"
  fi
  # 每次新终端都必须 source：systemd/非交互 shell 不读 ~/.bashrc，
  # 且 /opt/tros/humble 提供 BPU 的 dnn/hb_dnn.h 与 libdnn。
  ssh $BOARD 'bash -s' -- "$BOARD_WS" "$PKGS" "$BOARD_JOBS" "$BOARD_STOP_STACK" <<'REMOTE_EOF'
set -eo pipefail
BOARD_WS="$1"
PKGS="$2"
JOBS="$3"
STOP_STACK="$4"
# 【2026-12-12 重大修复】默认并发必须限流。
#
# 板子只有 3062MB 内存，且整机栈常驻约占 1.5GB。`colcon build`
# 默认按 nproc=8 起并行，astra_camera 单个 TU 的 cc1plus 峰值可达
# 300~500MB，9 个并发直接打穿 3GB → 触发 swap（eMMC 上的 swapfile）
# → IO 风暴 → **整机假死**：ICMP 都不通、ssh 连 banner 都交换不了。
# 本车已经因此“失联”一次（实测 ping 100% 丢包）。
#
# 对策三层：
#   ① 并发限制（JOBS 默认 2，可用 CERBERUS_BOARD_JOBS 覆盖）
#   ② 编译前检查可用内存，不够直接拒绝启动
#   ③ 可选用 --stop-stack 先把整机栈停掉腾出 1.5GB
if [ -z "$JOBS" ]; then
  # 按可用内存估算：每个 cc1plus 按 400MB 预留，最少 1 个、最多 nproc。
  memb=$(awk '/MemAvailable/{printf "%d", $2/1024}' /proc/meminfo)
  calc=$(( (memb - 400) / 400 ))
  [ "$calc" -lt 1 ] && calc=1
  ncpu=$(nproc)
  [ "$calc" -gt "$ncpu" ] && calc=$ncpu
  JOBS=$calc
  echo "  自动并发: $JOBS（可用内存 ${memb}MB / $ncpu 核）"
fi
export MAKEFLAGS="-j$JOBS"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
export NUMEXPR_NUM_THREADS=1
export OMP_NUM_THREADS=1
STACK_STOPPED_BY_US=0
restore_stack() {
  rc=$?
  trap - EXIT
  if [ "$STACK_STOPPED_BY_US" = "1" ]; then
    if systemctl start cerberus-stack; then
      echo "  整机栈已重新拉起"
    else
      echo "  ✗ 无法重新启动 cerberus-stack" >&2
      [ "$rc" -ne 0 ] || rc=1
    fi
  fi
  exit "$rc"
}
trap restore_stack EXIT
if [ "$STOP_STACK" = "1" ]; then
  echo "  停掉整机栈以释放内存（结束后会自动拉起）"
  if systemctl is-active --quiet cerberus-stack; then
    STACK_STOPPED_BY_US=1
    systemctl stop cerberus-stack
  fi
  sleep 3
fi
memb=$(awk '/MemAvailable/{printf "%d", $2/1024}' /proc/meminfo)
if [ "$memb" -lt 700 ]; then
  echo "  ✗ 可用内存仅 ${memb}MB，不足以编译 astra_camera（需 ≥700MB）" >&2
  echo "    请先释放内存；--stop-stack 也未能释放足够内存。" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
if [ -f /opt/tros/humble/setup.bash ]; then
  source /opt/tros/humble/setup.bash
else
  echo "  ! 未找到 /opt/tros/humble/setup.bash（视觉包需要 BPU 运行时）" >&2
fi
cd "$BOARD_WS"
LOG=/tmp/cerberus-board-build.log
# 【2026-12-12 补】编译前备份现有产物。
# 板端原生编译会直接重写 build/ 与 install/，一旦新版跑不起来（例如
# 设备打开后 exit code -11），没有备份就只能重新编一遍。
# 备份到 .xbuild-backup/，与 `cerberus install` 的备份位置一致。
mkdir -p "$BOARD_WS/.xbuild-backup"
for f in "$BOARD_WS"/install/*/lib/*.so*; do
  [ -e "$f" ] || continue
  cp -a "$(readlink -f "$f")" "$BOARD_WS/.xbuild-backup/$(basename "$f").bak" 2>/dev/null || true
done
SEL=""
[ -n "$PKGS" ] && SEL="--packages-up-to $PKGS"
start=$(date +%s)
rc=0
colcon build $SEL --symlink-install --parallel-workers "$JOBS" \
  --event-handlers console_direct- >"$LOG" 2>&1 || rc=$?
grep -E "Finished|Failed|error:|Error|Summary|not found" "$LOG" | head -60 || true
if ! grep -qE "Summary|Failed|error:|Error|not found" "$LOG" 2>/dev/null; then
  echo "  （未匹配到关键行，日志末尾）"
  tail -20 "$LOG" | sed 's/^/  /'
fi
echo "  耗时: $(( $(date +%s) - start ))s（并发 $JOBS）"
# 检查有没有发生 OOM kill（防止“编译成功但内存曾被打爆”静默发生）
dmesg 2>/dev/null | tail -200 | grep -i "killed process" | tail -3 | sed 's/^/    ! OOM: /' || true
# 【2026-12-12 补】打印产物指纹。
# 后续靠它确认三件事：① md5 变了；② install/ 与 build/ 是否同一 inode
# （--symlink-install 下应是符号链接）；③ 正在跑的进程到底加载哪个文件
# （grep libastra_camera.so /proc/$PID/maps）。
echo "  --- 产物 ---"
for f in "$BOARD_WS"/install/*/lib/*.so*; do
  [ -e "$f" ] || continue
  real=$(readlink -f "$f")
  ino_i=$(stat -Lc %i "$f" 2>/dev/null || echo '?')
  ino_r=$(stat -c %i "$real" 2>/dev/null || echo '?')
  printf '    %-34s md5=%s inode=%s link=%s\n' \
    "$(basename "$f")" \
    "$(md5sum "$real" 2>/dev/null | cut -c1-40)" \
    "$ino_r" \
    "$([ "$ino_i" = "$ino_r" ] && echo \"(与 build 同文件)\" || echo \"install=$ino_i\")"
done
if [ "$rc" -ne 0 ]; then
  echo "  ✗ 构建失败，完整日志: $LOG"
fi
exit $rc
REMOTE_EOF
  ;;

sysroot-add)
  shift
  echo "==> 从板子取 $* 进 sysroot"
  ssh $BOARD "tar czhf - $*" | tar xzf - -C "$SYSROOT"
  du -sh "$SYSROOT"
  ;;

board)
  # 查看 / 修改板子连接配置
  shift
  case "${1:-show}" in
    show|"")
      echo "==> 板子配置"
      echo "  配置文件(优先): $BOARD_CONF_LOCAL"
      echo "  配置文件(兜底): $BOARD_CONF_USER"
      src="(未配置)"
      if [ -f "$BOARD_CONF_LOCAL" ]; then
        src="$BOARD_CONF_LOCAL"
      elif [ -f "$BOARD_CONF_USER" ]; then
        src="$BOARD_CONF_USER"
      fi
      echo "  读取自: $src"
      echo "  BOARD_HOST: ${BOARD_HOST:-(未设置)}"
      echo "  实际使用: $BOARD"
      echo ""
      printf "  连通性: "
      if ssh -o BatchMode=yes -o ConnectTimeout=8 "$BOARD" true 2>/dev/null; then
        echo "通 ($(ssh -o BatchMode=yes "$BOARD" 'hostname' 2>/dev/null))"
      else
        echo "不通（检查 IP / tailscale / 免密登录）"
      fi
      ;;
    set)
      shift
      TARGET="${1:-}"
      if [ -z "$TARGET" ]; then
        echo "用法: cerberus board set <user@host>   例如 cerberus board set root@100.64.1.23"
        exit 1
      fi
      mkdir -p "$(dirname "$BOARD_CONF_LOCAL")"
      {
        echo "# cerberus 板子配置（本机私有，不进版本库）"
        echo "BOARD_HOST=$TARGET"
      } > "$BOARD_CONF_LOCAL"
      echo "==> 已写入 $BOARD_CONF_LOCAL"
      echo "    BOARD_HOST=$TARGET"
      printf "    连通性: "
      if ssh -o BatchMode=yes -o ConnectTimeout=8 "$TARGET" true 2>/dev/null; then
        echo "通"
      else
        echo "不通（可先 ssh-copy-id $TARGET 配免密）"
      fi
      ;;
    *)
      echo "用法:"
      echo "  cerberus board            显示当前配置与连通性"
      echo "  cerberus board set <host> 设置板子地址（写 tools/board.env）"
      exit 1
      ;;
  esac
  ;;

bootstrap)
  # 一条命令完成新机器环境搭建（幂等，可重复跑）
  # 选项：--install-deps  自动用 apt 安装缺失的依赖（需要 sudo）
  shift
  INSTALL_DEPS=0
  for a in "$@"; do
    case "$a" in
      --install-deps) INSTALL_DEPS=1 ;;
      -h|--help)
        echo "用法: cerberus bootstrap [--install-deps]"
        echo "  --install-deps  自动安装缺失的 apt 依赖（会调用 sudo）"
        exit 0
        ;;
      *) echo "未知参数: $a" >&2; exit 2 ;;
    esac
  done
  echo "========== cerberus bootstrap =========="
  echo "工程根: $ROOT"
  echo ""

  # --- 1/6 系统检查 ---
  echo "[1/6] 系统检查"
  if [ -r /etc/os-release ]; then
    . /etc/os-release
    case "${VERSION_ID:-}" in
      22.04) echo "  ✓ Ubuntu $VERSION_ID" ;;
      *)     echo "  ! 当前 $PRETTY_NAME；本工程在 Ubuntu 22.04 上验证，其他版本可能不兼容" ;;
    esac
  fi
  if grep -qi microsoft /proc/version 2>/dev/null; then
    echo "  ✓ WSL2 环境"
  else
    echo "  · 非 WSL 环境（原生 Linux 同样可用）"
  fi

  # --- 2/6 依赖 ---
  echo ""
  echo "[2/6] 依赖检查"
  # 分成两类：
  #   APT_PKGS  可直接 apt 安装的普通包
  #   ROS 单独判断，因为需要先加 ROS 源（本脚本不代加源，避免动系统配置）
  APT_PKGS=()
  command -v aarch64-linux-gnu-g++ >/dev/null || APT_PKGS+=("g++-aarch64-linux-gnu")
  command -v cmake                 >/dev/null || APT_PKGS+=("cmake")
  command -v rsync                 >/dev/null || APT_PKGS+=("rsync")
  command -v patchelf              >/dev/null || APT_PKGS+=("patchelf")
  command -v clangd-14             >/dev/null || APT_PKGS+=("clangd-14")
  command -v python3               >/dev/null || APT_PKGS+=("python3")
  HAVE_ROS=0
  [ -f /opt/ros/humble/setup.bash ] && HAVE_ROS=1

  if [ ${#APT_PKGS[@]} -eq 0 ] && [ "$HAVE_ROS" = "1" ]; then
    echo "  ✓ 全部就绪"
  else
    # 缺失清单只用于展示
    MISSING_DESC=("${APT_PKGS[@]}")
    [ "$HAVE_ROS" = "1" ] || MISSING_DESC+=("ROS-Humble")
    echo "  ! 缺少: ${MISSING_DESC[*]}"

    # 先尝试自动安装普通包
    if [ ${#APT_PKGS[@]} -gt 0 ]; then
      if [ "$INSTALL_DEPS" = "1" ]; then
        echo "  → 自动安装: ${APT_PKGS[*]}"
        if ! command -v apt-get >/dev/null; then
          echo "    ✗ 没有 apt-get，请手动安装: ${APT_PKGS[*]}"
        elif ! sudo -n true 2>/dev/null && [ ! -t 0 ]; then
          echo "    ✗ 需要 sudo 密码但当前非交互，无法自动安装。请手动执行:"
          echo "        sudo apt install -y ${APT_PKGS[*]}"
        else
          sudo apt-get update -qq || echo "    ! apt update 失败，继续尝试安装"
          if sudo apt-get install -y "${APT_PKGS[@]}"; then
            echo "    ✓ 安装完成"
            # 重新确认
            REMAIN=()
            command -v aarch64-linux-gnu-g++ >/dev/null || REMAIN+=("g++-aarch64-linux-gnu")
            command -v cmake                 >/dev/null || REMAIN+=("cmake")
            command -v rsync                 >/dev/null || REMAIN+=("rsync")
            command -v patchelf              >/dev/null || REMAIN+=("patchelf")
            command -v clangd-14             >/dev/null || REMAIN+=("clangd-14")
            command -v python3               >/dev/null || REMAIN+=("python3")
            APT_PKGS=("${REMAIN[@]}")
          else
            echo "    ✗ 安装失败"
          fi
        fi
      else
        echo "    手动安装: sudo apt install -y ${APT_PKGS[*]}"
        echo "    或重跑并加 --install-deps 让脚本自动装:"
        echo "      ./tools/cerberus.sh bootstrap --install-deps"
      fi
    fi

    # ROS 缺了就一定编不过，直接给出指引并退出
    if [ "$HAVE_ROS" = "0" ]; then
      echo ""
      echo "    ✗ 未找到 ROS 2 Humble（/opt/ros/humble/setup.bash）"
      echo "      需先添加 ROS 源后安装（脚本不代加源，避免改动系统配置）:"
      echo "        sudo apt install -y software-properties-common curl"
      echo "        sudo add-apt-repository universe"
      echo "        sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \\"
      echo "             -o /usr/share/keyrings/ros-archive-keyring.gpg"
      echo "        echo \"deb [arch=\$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu \$(. /etc/os-release && echo \$UBUNTU_CODENAME) main\" \\"
      echo "             | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null"
      echo "        sudo apt update && sudo apt install -y ros-humble-desktop"
      echo ""
      echo "  ⚠️  缺 ROS 无法继续，bootstrap 结束。"
      exit 1
    fi

    # 普通包仍缺（未自动装或装失败）
    if [ ${#APT_PKGS[@]} -gt 0 ]; then
      echo ""
      echo "  ⚠️  仍缺: ${APT_PKGS[*]}，后续编译必然失败，bootstrap 结束。"
      echo "     装完后重跑: ./tools/cerberus.sh bootstrap"
      exit 1
    fi
    echo "  ✓ 依赖已补齐"
  fi

  # --- 3/6 板子配置 ---
  echo ""
  echo "[3/6] 板子配置"
  if [ -n "${BOARD_HOST:-}" ] && [ -f "$BOARD_CONF_LOCAL" -o -f "$BOARD_CONF_USER" ]; then
    echo "  ✓ 已配置 BOARD_HOST=$BOARD_HOST"
  else
    echo "  尚未配置板子地址（每人 tailscale IP 不同，需要你填一次）"
    printf "  请输入板子地址 (user@ip，回车跳过): "
    read -r _ans || _ans=""
    if [ -n "$_ans" ]; then
      mkdir -p "$(dirname "$BOARD_CONF_LOCAL")"
      printf "# cerberus 板子配置（本机私有，不进版本库）\nBOARD_HOST=%s\n" "$_ans" > "$BOARD_CONF_LOCAL"
      BOARD_HOST="$_ans"
      BOARD="$BOARD_HOST"
      echo "  ✓ 已写入 $BOARD_CONF_LOCAL"
    else
      echo "  · 跳过（稍后可 cerberus board set <host>）"
    fi
  fi
  if [ -n "${BOARD_HOST:-}" ]; then
    printf "  连通性: "
    if ssh -o BatchMode=yes -o ConnectTimeout=8 "$BOARD" true 2>/dev/null; then
      echo "通"
      # 板端工作区路径必须存在，否则 sync/push/install 都会失败
      if ssh -o BatchMode=yes "$BOARD" "test -d $BOARD_WS/src" 2>/dev/null; then
        echo "  ✓ 板端工作区 $BOARD_WS/src"
      elif ssh -o BatchMode=yes "$BOARD" "test -d $BOARD_WS" 2>/dev/null; then
        echo "  ! 板端 $BOARD_WS 存在但没有 src/（ROS 工作区还没建？）"
      else
        echo "  ! 板端 $BOARD_WS 不存在"
        echo "    若板端工作区在别处，在 tools/board.env 里设置："
        echo "      BOARD_WS=/your/ws"
      fi
    else
      echo "不通"
      echo "    若没配免密: ssh-copy-id $BOARD"
      echo "    若用 tailscale: 确认 tailscale status 里能看到该设备"
    fi
  fi

  # --- 4/6 sysroot ---
  echo ""
  echo "[4/6] sysroot"
  if [ -d "$SYSROOT/opt/ros/humble" ] && [ -d "$SYSROOT/usr/include" ]; then
    echo "  ✓ 已存在 ($(du -sh "$SYSROOT" 2>/dev/null | cut -f1))，跳过"
    echo "    需要更新时: ./tools/sync-sysroot.sh"
  elif [ -n "${BOARD_HOST:-}" ] && ssh -o BatchMode=yes -o ConnectTimeout=8 "$BOARD" true 2>/dev/null; then
    echo "  从板子拉取（约 5~10 分钟，可断点续跑）..."
    BOARD="$BOARD" bash "$ROOT/tools/sync-sysroot.sh" "$BOARD" || \
      echo "  ✗ 拉取失败，重跑 bootstrap 会接着拉"
  else
    echo "  ! 跳过（板子未配置或不通）"
  fi

  # --- 5/6 构建树与软链 ---
  echo ""
  echo "[5/6] 构建树"
  mkdir -p "$NATIVE" "$CROSS"
  for t in native cross; do
    d="$BUILD/$t"
    if [ ! -e "$d/src" ]; then
      ln -s ../../src "$d/src" && echo "  ✓ $t/src -> ../../src"
    else
      echo "  ✓ $t/src 已存在"
    fi
  done
  # 全局命令软链
  if [ -L /usr/local/bin/cerberus ] || [ -e /usr/local/bin/cerberus ]; then
    echo "  ✓ /usr/local/bin/cerberus 已存在"
  else
    echo "  · 建议创建全局命令（需要 sudo）:"
    echo "      sudo ln -sf $SELF_PATH /usr/local/bin/cerberus"
  fi

  # --- 6/6 自检 ---
  echo ""
  echo "[6/6] 自检"
  if [ -d "$SYSROOT/opt/ros/humble" ] && command -v aarch64-linux-gnu-g++ >/dev/null; then
    echo "  试编一个轻量包 (cerberus_msgs) ..."
    "$SELF_PATH" cross cerberus_msgs 2>&1 | tail -5 || echo "  ✗ 编译失败，看上面的错误"
  else
    echo "  · 跳过（sysroot 或工具链未就绪）"
  fi

  echo ""
  echo "========== 完成 =========="
  echo "下一步:"
  echo "  cerberus cross            交叉编译全部包"
  echo "  cerberus push             源码推到板子"
  echo "  cerberus doctor           再次自检"
  echo "  VSCode 打开 $SRC 获得代码补全"
  ;;

*)
  awk 'NR>1 && /^#/ {print; next} NR>1 {exit}' "$0"
  ;;
esac

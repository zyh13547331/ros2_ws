set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# sysroot 路径由本文件位置反推：本文件在 <root>/tools/ 下。
# 因此整套工程可以放在任意路径、任意用户名下，无需修改此文件。
# 如需覆盖，显式传 -DCERBERUS_SYSROOT=/path/to/sysroot。
get_filename_component(_CERBERUS_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(CERBERUS_SYSROOT "${_CERBERUS_ROOT}/sysroot" CACHE PATH "目标 sysroot")
set(CMAKE_SYSROOT "${CERBERUS_SYSROOT}")

set(CMAKE_C_COMPILER   aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)
set(CMAKE_AR           aarch64-linux-gnu-ar)
set(CMAKE_RANLIB       aarch64-linux-gnu-ranlib)

# 关键：程序（ament/rosidl 生成器）必须在 x86 主机跑
# 除了 sysroot，还要能找到"本地交叉编译产物"（build/cross/install/*），
# 否则 astra_camera 找不到 astra_camera_msgs —— 后者不在板子 sysroot 里，
# 是本次构建生成的。CMAKE_FIND_ROOT_PATH_MODE_PACKAGE=ONLY 会把搜索
# 强制限制在 CMAKE_FIND_ROOT_PATH 里，所以必须把它也列进来。
#
# 必须在"配置这一刻"重新扫描 install 目录，不能用启动时算好的环境变量：
# colcon 全量构建是并行/流水线的，astra_camera 配置时 astra_camera_msgs
# 可能刚刚才装好，脚本启动那一刻扫描的结果里还没有它。
set(_cerberus_local_prefixes "")
file(GLOB _cerberus_installed "${_CERBERUS_ROOT}/build/cross/install/*")
foreach(_p ${_cerberus_installed})
  if(IS_DIRECTORY "${_p}")
    string(APPEND _cerberus_local_prefixes "${_p};")
  endif()
endforeach()
# 兼容外部显式传入的前缀（例如只编单个包时由脚本导出）
if(DEFINED ENV{CERBERUS_LOCAL_PREFIX} AND NOT "$ENV{CERBERUS_LOCAL_PREFIX}" STREQUAL "")
  string(APPEND _cerberus_local_prefixes "$ENV{CERBERUS_LOCAL_PREFIX}")
endif()
set(CMAKE_FIND_ROOT_PATH "${CERBERUS_SYSROOT};${_cerberus_local_prefixes}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# ROS 的 pkg-config 与 CMake 前缀都指向 sysroot
set(ENV{PKG_CONFIG_SYSROOT_DIR} "${CERBERUS_SYSROOT}")
# 板子上 libuvc 装在 /usr/local（没有 .pc，这里补了一个），
# pkg_search_module 需要显式告诉它去哪找。
set(ENV{PKG_CONFIG_PATH}
    "${CERBERUS_SYSROOT}/usr/local/lib/pkgconfig:${CERBERUS_SYSROOT}/usr/lib/aarch64-linux-gnu/pkgconfig:${CERBERUS_SYSROOT}/usr/lib/pkgconfig")

# 把 ROS 头文件目录一次性写进编译选项：ament 的 target 会继承 CMAKE_CXX_FLAGS
file(GLOB _ros_inc_dirs LIST_DIRECTORIES true "${CERBERUS_SYSROOT}/opt/ros/humble/include/*")
set(_ros_incs "")
foreach(d ${_ros_inc_dirs})
  if(IS_DIRECTORY "${d}")
    string(APPEND _ros_incs " -isystem ${d}")
  endif()
endforeach()

set(CMAKE_C_FLAGS_INIT
  "--sysroot=${CERBERUS_SYSROOT} -I${CERBERUS_SYSROOT}/usr/include -I${CERBERUS_SYSROOT}/usr/include/aarch64-linux-gnu -I${CERBERUS_SYSROOT}/usr/local/include")
# _ros_incs 可能为空；空串拼进 flags 会变成 -I"" -> "gcc: no input files"
if(_ros_incs)
  string(APPEND CMAKE_C_FLAGS_INIT " ${_ros_incs}")
endif()
set(CMAKE_CXX_FLAGS_INIT "${CMAKE_C_FLAGS_INIT}")
# 交叉链接时允许共享库内部保留未定义符号：目标板上有完整的第三方依赖
# （jpeg/png/tiff/gdcm/gdal/tbb 等），sysroot 里不必全部备齐
set(CMAKE_EXE_LINKER_FLAGS_INIT    "--sysroot=${CERBERUS_SYSROOT} -Wl,--allow-shlib-undefined -Wl,-rpath-link,${CERBERUS_SYSROOT}/usr/lib/aarch64-linux-gnu -L${CERBERUS_SYSROOT}/usr/lib/aarch64-linux-gnu -L${CERBERUS_SYSROOT}/opt/ros/humble/lib")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "${CMAKE_EXE_LINKER_FLAGS_INIT}")
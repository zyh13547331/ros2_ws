#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 build/cross/install 里的 X5 运行时产物打成远程 OTA 包。

发布包结构（tar.gz）::

    manifest.json
    payload/cerberus_chassis_cpp/lib/cerberus_chassis_cpp/chassis_driver
    payload/cerberus_chassis_cpp/share/cerberus_chassis_cpp/launch/chassis_driver.launch.py
    ...

只打包可以安全跨编译上板的 ``cerberus_*`` 包，不包含 ``astra_camera`` /
``astra_camera_msgs`` / ``ydlidar_ros2_driver``（它们必须板端原生编译）。
每个文件在 manifest 里都有 size + sha256，板端升级前会逐个校验。

用法（在开发机仓库根目录）::

    python3 TOOLS/ota/make_release.py
    python3 TOOLS/ota/make_release.py --version 20261220-test
    python3 TOOLS/ota/make_release.py --install-dir build/cross/install \
        --out-dir releases --packages cerberus_chassis_cpp cerberus_monitor_cpp

产物::

    releases/cerberus-<version>-aarch64.tar.gz
    releases/cerberus-<version>-aarch64.tar.gz.sha256
"""

import argparse
import hashlib
import io
import json
import os
import posixpath
import platform
import subprocess
import sys
import tarfile
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_INSTALL = ROOT / 'build' / 'cross' / 'install'
DEFAULT_OUT = ROOT / 'releases'

# 交叉产物里这些包依赖板端原生库，绝对不能由远程 OTA 覆盖。
EXCLUDED_PACKAGES = {
    'astra_camera',
    'astra_camera_msgs',
    'ydlidar_ros2_driver',
}

# share/<pkg>/ 下这些文件是 colcon/ament 自动生成的 shell/cmake 环境脚本，
# 与安装前缀有关。板端原来已有，保留原文件更安全，不随 OTA 覆盖。
SHARE_GENERATED_FILES = {
    'package.sh', 'package.bash', 'package.zsh', 'package.ps1', 'package.dsv',
    'local_setup.sh', 'local_setup.bash', 'local_setup.zsh', 'local_setup.ps1',
    'local_setup.dsv', 'package.xml',
}
SHARE_GENERATED_DIRS = {'hook', 'environment', 'cmake'}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def git_info() -> tuple[str, bool]:
    try:
        commit = subprocess.check_output(
            ['git', '-C', str(ROOT), 'rev-parse', '--short', 'HEAD'],
            stderr=subprocess.DEVNULL, text=True).strip()
        dirty = bool(subprocess.check_output(
            ['git', '-C', str(ROOT), 'status', '--porcelain'],
            stderr=subprocess.DEVNULL, text=True).strip())
        return commit or 'nogit', dirty
    except Exception:
        return 'nogit', False


def resolve_real(path: Path) -> Path:
    """跟随符号链接拿到真实文件；OTA 包里只放普通文件。"""
    return path.resolve(strict=True)


def collect_package_files(install_dir: Path, pkg: str) -> list[tuple[str, Path, bool]]:
    """返回 (相对 install 根的路径, 真实源文件, 是否可执行)。"""
    pkg_dir = install_dir / pkg
    if not pkg_dir.is_dir():
        raise SystemExit(f'找不到包目录：{pkg_dir}')

    out: list[tuple[str, Path, bool]] = []

    def add_file(rel: str, path: Path) -> None:
        if not path.exists() and not path.is_symlink():
            return
        try:
            real = resolve_real(path)
        except OSError as exc:
            print(f'  ! 跳过失效链接 {rel}: {exc}', file=sys.stderr)
            return
        if not real.is_file():
            return
        executable = bool(real.stat().st_mode & 0o111)
        out.append((rel, real, executable))

    # 1) lib/<pkg>/**：节点可执行文件与运行时数据
    lib_pkg = pkg_dir / 'lib' / pkg
    if lib_pkg.is_dir():
        for root, dirs, files in os.walk(lib_pkg):
            dirs[:] = [d for d in sorted(dirs) if d != '__pycache__']
            for name in sorted(files):
                if name.endswith(('.pyc', '.pyo')):
                    continue
                p = Path(root) / name
                rel = str(p.relative_to(install_dir)).replace(os.sep, '/')
                add_file(rel, p)

    # 2) lib/*.so*：colcon 放在 lib 根的共享库（rosidl / 第三方库）
    lib_root = pkg_dir / 'lib'
    if lib_root.is_dir():
        for p in sorted(lib_root.iterdir()):
            if p.name.endswith('.so') or '.so.' in p.name:
                rel = str(p.relative_to(install_dir)).replace(os.sep, '/')
                add_file(rel, p)
            elif p.is_dir() and p.name.startswith('python'):
                # 目标架构的 Python 包（若有）；不打包 local/ 下宿主生成的 .so
                for root, dirs, files in os.walk(p):
                    dirs[:] = [d for d in sorted(dirs) if d != '__pycache__']
                    for name in sorted(files):
                        if name.endswith(('.pyc', '.pyo')):
                            continue
                        fp = Path(root) / name
                        rel = str(fp.relative_to(install_dir)).replace(os.sep, '/')
                        add_file(rel, fp)

    # 3) share/<pkg>/**：launch / config / behavior_trees / msg / srv 等
    share_pkg = pkg_dir / 'share' / pkg
    if share_pkg.is_dir():
        for root, dirs, files in os.walk(share_pkg):
            current = Path(root)
            rel_dir = current.relative_to(share_pkg)
            dirs[:] = [
                d for d in sorted(dirs)
                if d != '__pycache__'
                and not (rel_dir == Path('.') and d in SHARE_GENERATED_DIRS)
                # 地图/点位是车端运行数据，不随软件 OTA 覆盖；保存在
                # src/cerberus_mapping/maps 或现场更新，升级后必须保留。
                and not (pkg == 'cerberus_mapping' and rel_dir == Path('.')
                         and d == 'maps')
            ]
            for name in sorted(files):
                if name.endswith(('.pyc', '.pyo')):
                    continue
                if rel_dir == Path('.') and name in SHARE_GENERATED_FILES:
                    continue
                p = current / name
                rel = str(p.relative_to(install_dir)).replace(os.sep, '/')
                add_file(rel, p)

    # 同一路径只保留一份（例如符号链接和实体文件同时出现）
    seen: dict[str, tuple[Path, bool]] = {}
    for rel, real, executable in out:
        seen[rel] = (real, executable)
    return [(rel, real, exe) for rel, (real, exe) in sorted(seen.items())]


def build_archive(install_dir: Path, out_dir: Path, version: str,
                  packages: list[str]) -> tuple[Path, Path, dict]:
    files: list[tuple[str, Path, bool]] = []
    for pkg in packages:
        pkg_files = collect_package_files(install_dir, pkg)
        if not pkg_files:
            print(f'  ! {pkg} 没有可打包文件，跳过', file=sys.stderr)
            continue
        files.extend(pkg_files)

    if not files:
        raise SystemExit('没有可打包的运行时文件（先跑 cerberus cross？）')

    out_dir.mkdir(parents=True, exist_ok=True)
    archive = out_dir / f'cerberus-{version}-aarch64.tar.gz'
    tmp_archive = archive.with_suffix(archive.suffix + '.tmp')
    created_at = time.strftime('%Y-%m-%dT%H:%M:%S%z')
    commit, dirty = git_info()

    manifest_files = []
    with tarfile.open(tmp_archive, 'w:gz', compresslevel=6) as tf:
        # 先写 payload，最后写 manifest.json，方便排障时解到一半也能看到文件
        for rel, real, executable in files:
            digest = sha256_file(real)
            size = real.stat().st_size
            manifest_files.append({
                'path': rel,
                'size': size,
                'sha256': digest,
            })
            arcname = 'payload/' + rel
            ti = tf.gettarinfo(str(real), arcname=arcname)
            ti.uid = 0
            ti.gid = 0
            ti.uname = 'root'
            ti.gname = 'root'
            ti.mtime = int(time.time())
            # 保留可执行位，但去掉宿主用户/组的原始权限差异
            ti.mode = 0o755 if executable else 0o644
            with real.open('rb') as fh:
                tf.addfile(ti, fh)

        manifest = {
            'format': 1,
            'platform': 'aarch64',
            'version': version,
            'created_at': created_at,
            'git_commit': commit,
            'git_dirty': dirty,
            'packages': packages,
            'file_count': len(manifest_files),
            'total_bytes': sum(x['size'] for x in manifest_files),
            'files': manifest_files,
        }
        data = (json.dumps(manifest, ensure_ascii=False, indent=2) + '\n').encode('utf-8')
        ti = tarfile.TarInfo('manifest.json')
        ti.size = len(data)
        ti.mode = 0o644
        ti.uid = ti.gid = 0
        ti.uname = ti.gname = 'root'
        ti.mtime = int(time.time())
        tf.addfile(ti, io.BytesIO(data))

    os.replace(tmp_archive, archive)
    digest = sha256_file(archive)
    sha_path = archive.with_name(archive.name + '.sha256')
    sha_path.write_text(f'{digest}  {archive.name}\n', encoding='utf-8')
    return archive, sha_path, manifest


def main() -> int:
    parser = argparse.ArgumentParser(description='生成 X5 ROS2 远程 OTA 包')
    parser.add_argument('--install-dir', default=str(DEFAULT_INSTALL),
                        help='交叉编译产物目录（默认 build/cross/install）')
    parser.add_argument('--out-dir', default=str(DEFAULT_OUT),
                        help='输出目录（默认 releases/）')
    parser.add_argument('--version', default='',
                        help='版本号；默认 <git短哈希>-<时间戳>')
    parser.add_argument('--packages', nargs='*', default=None,
                        help='要打包的包名；默认自动选择所有 cerberus_* 包')
    args = parser.parse_args()

    install_dir = Path(args.install_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    if not install_dir.is_dir():
        print(f'安装产物目录不存在：{install_dir}', file=sys.stderr)
        print('先运行：./tools/cerberus.sh cross', file=sys.stderr)
        return 1

    available = sorted(
        p.name for p in install_dir.iterdir()
        if p.is_dir() and p.name.startswith('cerberus_')
        and p.name not in EXCLUDED_PACKAGES
    )
    if args.packages is None:
        packages = available
    else:
        packages = []
        for p in args.packages:
            if p in EXCLUDED_PACKAGES:
                print(f'拒绝打包 {p}：该包必须板端原生编译，不能走交叉 OTA', file=sys.stderr)
                return 2
            if not p.startswith('cerberus_'):
                print(f'拒绝打包 {p}：OTA 只允许 cerberus_* 包', file=sys.stderr)
                return 2
            if p not in available:
                print(f'找不到交叉编译产物：{p}', file=sys.stderr)
                return 2
            packages.append(p)
    if not packages:
        print('没有选中的 cerberus_* 包', file=sys.stderr)
        return 1

    version = args.version.strip()
    if not version:
        commit, _dirty = git_info()
        version = f'{commit}-{time.strftime("%Y%m%d-%H%M%S")}'
    # 版本号只允许安全字符，后面会写进文件名/HTTP 字段
    safe = ''.join(c if (c.isalnum() or c in '._-+') else '_' for c in version)
    if safe != version:
        print(f'版本号非法字符已替换：{version} -> {safe}')
        version = safe

    print(f'打包源: {install_dir}')
    print(f'版本:   {version}')
    print(f'包列表: {", ".join(packages)}')
    archive, sha_path, manifest = build_archive(
        install_dir, out_dir, version, packages)
    print(f'完成:   {archive}')
    print(f'        {manifest["file_count"]} 个文件，'
          f'{manifest["total_bytes"] / 1024 / 1024:.1f} MiB 解压体积')
    print(f'摘要:   {sha_path.read_text(encoding="utf-8").strip()}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

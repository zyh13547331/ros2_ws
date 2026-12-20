#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板端 X5 ROS2 远程升级执行器。

由 panel.py 的 /api/ota/start 调用（也可命令行手动调用）。职责：
  1. 下载/校验发布包（tar.gz，内含 manifest.json + payload/）
  2. 升级前检查车辆状态（整机栈空闲/急停，未建图）
  3. 停 cerberus-stack / cerberus-probe，备份被替换的包目录
  4. 按 manifest 逐文件覆盖 /root/ros2_ws/install（只换运行时文件，
     不覆盖板端原有的环境脚本，也不碰 astra_camera 等原生包）
  5. 先启动 probe 验证报文，再启动 stack 等待 odom/mode 节点恢复
  6. 健康检查失败自动回滚到备份并重新启动旧版本

状态写到 /root/ros2_ws/.ota/state.json，panel 的 /api/ota/status
直接读取该文件展示进度。同一时间只允许一个升级任务（flock 锁）。
"""

import argparse
import fcntl
import hashlib
import json
import os
import platform as py_platform
import posixpath
import re
import shutil
import stat
import subprocess
import sys
import tarfile
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

STACK_UNIT = 'cerberus-stack'
PROBE_UNIT = 'cerberus-probe'
ACTIVE_STATUSES = {
    'queued', 'downloading', 'verifying', 'checking',
    'stopping', 'backing_up', 'applying', 'restarting',
    'health_checking',
}
BAD_PACKAGES = {'astra_camera', 'astra_camera_msgs', 'ydlidar_ros2_driver'}
DEFAULT_PROBE = 'http://127.0.0.1:8095'


class OtaError(RuntimeError):
    pass


def log(msg: str) -> None:
    print('[%s] %s' % (time.strftime('%H:%M:%S'), msg), flush=True)


def now_ts() -> float:
    return time.time()


def read_json(path: Path, default=None):
    try:
        with path.open('r', encoding='utf-8') as fh:
            return json.load(fh)
    except Exception:
        return default


def write_json_atomic(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.tmp-%d' % os.getpid())
    with tmp.open('w', encoding='utf-8') as fh:
        json.dump(data, fh, ensure_ascii=False, indent=2)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def run_cmd(cmd, timeout=60):
    try:
        return subprocess.run(
            cmd, text=True, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise OtaError('命令超时：%s' % ' '.join(cmd)) from exc
    except OSError as exc:
        raise OtaError('命令执行失败：%s (%s)' % (' '.join(cmd), exc)) from exc


def systemctl_active(unit: str) -> bool:
    r = run_cmd(['systemctl', 'is-active', '--quiet', unit], timeout=15)
    return r.returncode == 0


def systemctl_do(action: str, unit: str, timeout=90) -> None:
    log('systemctl %s %s' % (action, unit))
    r = run_cmd(['systemctl', action, unit], timeout=timeout)
    if r.returncode != 0:
        detail = (r.stderr or r.stdout or '').strip()
        # stop 一个本来就不存在的服务不应算失败
        if action == 'stop' and 'not loaded' in detail:
            return
        raise OtaError('systemctl %s %s 失败 (rc=%d): %s' %
                       (action, unit, r.returncode, detail[-500:]))


def wait_service_inactive(unit: str, timeout=30) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not systemctl_active(unit):
            return True
        time.sleep(0.5)
    return not systemctl_active(unit)


def http_json(url: str, timeout=2.5):
    req = urllib.request.Request(
        url, headers={'Cache-Control': 'no-store'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read()
            if resp.status != 200:
                raise OtaError('HTTP %d: %s' % (resp.status, url))
            return json.loads(raw.decode('utf-8'))
    except OtaError:
        raise
    except Exception as exc:
        raise OtaError('请求失败 %s：%s' % (url, exc)) from exc


def probe_get(base: str, path: str, timeout=2.5):
    return http_json(base.rstrip('/') + path, timeout=timeout)


def tail_text(path: Path, max_bytes=6000) -> str:
    try:
        size = path.stat().st_size
        with path.open('rb') as fh:
            if size > max_bytes:
                fh.seek(size - max_bytes)
            data = fh.read(max_bytes)
        return data.decode('utf-8', 'replace')
    except Exception:
        return ''


class OtaState:
    """升级状态写盘器；panel 通过 state.json 轮询。"""

    def __init__(self, state_path: Path, old_state: dict | None):
        self.path = state_path
        old = old_state if isinstance(old_state, dict) else {}
        self.data = {
            'status': 'queued',
            'progress': 0,
            'message': '',
            'pid': os.getpid(),
            'started_at': now_ts(),
            'updated_at': now_ts(),
            'finished_at': None,
            'current_version': old.get('current_version'),
            'previous_version': None,
            'candidate_version': None,
            'archive': None,
            'sha256': None,
            'packages': [],
            'file_count': 0,
            'backup_dir': None,
            'log_file': None,
            'error': '',
            'diagnostics': None,
        }
        write_json_atomic(self.path, self.data)

    def update(self, **kwargs) -> None:
        self.data.update(kwargs)
        self.data['updated_at'] = now_ts()
        self.data['pid'] = os.getpid()
        write_json_atomic(self.path, self.data)

    def set_progress(self, status: str, progress: int, message: str, **kwargs):
        log('%s (%d%%) %s' % (status, progress, message))
        self.update(status=status, progress=progress, message=message, **kwargs)

    def finish(self, status: str, progress: int, message: str, **kwargs):
        log('%s (%d%%) %s' % (status, progress, message))
        self.update(status=status, progress=progress, message=message,
                    finished_at=now_ts(), **kwargs)


# ----------------------------------------------------------------- 下载 / 解包

def download_archive(url: str, dest: Path, expected_sha: str | None,
                      state: OtaState) -> str:
    parsed = urllib.parse.urlparse(url)
    if parsed.scheme not in ('http', 'https'):
        raise OtaError('只允许 http/https 下载地址')
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_name(dest.name + '.part')
    h = hashlib.sha256()
    received = 0
    total = 0
    try:
        req = urllib.request.Request(url, headers={'User-Agent': 'cerberus-ota/1'})
        with urllib.request.urlopen(req, timeout=30) as resp:
            cl = resp.headers.get('Content-Length')
            if cl and cl.isdigit():
                total = int(cl)
            with tmp.open('wb') as out:
                while True:
                    chunk = resp.read(1024 * 1024)
                    if not chunk:
                        break
                    out.write(chunk)
                    h.update(chunk)
                    received += len(chunk)
                    if total > 0:
                        pct = min(15, 3 + int(received * 12 / total))
                        state.set_progress(
                            'downloading', pct,
                            '正在下载升级包 %d/%d MiB' %
                            (received // 1048576, total // 1048576))
                    else:
                        state.set_progress(
                            'downloading', 8,
                            '正在下载升级包 %d MiB' % (received // 1048576))
    except Exception as exc:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise OtaError('下载失败：%s' % exc) from exc
    digest = h.hexdigest()
    if expected_sha and digest.lower() != expected_sha.lower():
        try:
            tmp.unlink()
        except OSError:
            pass
        raise OtaError('升级包 sha256 不匹配：期望 %s，实际 %s' %
                       (expected_sha, digest))
    os.replace(tmp, dest)
    return digest


def validate_manifest(extract_dir: Path) -> dict:
    manifest_path = extract_dir / 'manifest.json'
    if not manifest_path.is_file():
        raise OtaError('升级包缺少 manifest.json')
    try:
        manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    except Exception as exc:
        raise OtaError('manifest.json 解析失败：%s' % exc) from exc
    if not isinstance(manifest, dict):
        raise OtaError('manifest.json 格式不正确')
    if manifest.get('format') != 1:
        raise OtaError('不支持的升级包格式：%r' % manifest.get('format'))
    plat = str(manifest.get('platform', ''))
    if plat != py_platform.machine():
        raise OtaError('架构不匹配：升级包 %s，本机 %s' %
                       (plat, py_platform.machine()))
    version = str(manifest.get('version', '')).strip()
    if not version:
        raise OtaError('manifest 缺少 version')
    packages = manifest.get('packages')
    if not isinstance(packages, list) or not packages:
        raise OtaError('manifest 缺少 packages')
    pkg_set = set()
    for pkg in packages:
        if not isinstance(pkg, str) or not re.fullmatch(r'[A-Za-z0-9_]+', pkg):
            raise OtaError('非法包名：%r' % (pkg,))
        if pkg in BAD_PACKAGES or not pkg.startswith('cerberus_'):
            raise OtaError('拒绝远程覆盖非 cerberus_* 包：%s' % pkg)
        pkg_set.add(pkg)

    files = manifest.get('files')
    if not isinstance(files, list) or not files:
        raise OtaError('manifest 缺少 files')
    payload_root = extract_dir / 'payload'
    if not payload_root.is_dir():
        raise OtaError('升级包缺少 payload/ 目录')

    listed = set()
    total_bytes = 0
    for item in files:
        if not isinstance(item, dict):
            raise OtaError('manifest files 条目格式错误')
        rel = str(item.get('path', ''))
        if not rel or rel.startswith('/'):
            raise OtaError('非法文件路径：%r' % rel)
        norm = posixpath.normpath(rel)
        if norm != rel or norm.startswith('../') or '/../' in ('/' + norm + '/'):
            raise OtaError('非法文件路径：%r' % rel)
        parts = rel.split('/')
        if len(parts) < 3 or parts[0] not in pkg_set:
            raise OtaError('文件不在白名单包内：%s' % rel)
        src = payload_root / rel
        if not src.is_file() or src.is_symlink():
            raise OtaError('升级包文件缺失或不是普通文件：%s' % rel)
        size = src.stat().st_size
        if item.get('size') is not None and int(item['size']) != size:
            raise OtaError('文件大小不一致：%s（期望 %s，实际 %d）' %
                           (rel, item.get('size'), size))
        expect_sha = str(item.get('sha256', '')).lower()
        if not expect_sha or sha256_file(src) != expect_sha:
            raise OtaError('文件 sha256 校验失败：%s' % rel)
        listed.add(rel)
        total_bytes += size

    # 不能有 manifest 未列出的额外 payload 文件（避免夹带/误覆盖）
    actual = set()
    for root, dirs, names in os.walk(payload_root):
        dirs[:] = sorted(dirs)
        for name in sorted(names):
            p = Path(root) / name
            rel = str(p.relative_to(payload_root)).replace(os.sep, '/')
            actual.add(rel)
    extra = sorted(actual - listed)
    missing = sorted(listed - actual)
    if extra:
        raise OtaError('升级包含有未登记文件：%s' % ', '.join(extra[:5]))
    if missing:
        raise OtaError('升级包缺少登记文件：%s' % ', '.join(missing[:5]))

    manifest['_packages'] = sorted(pkg_set)
    manifest['_total_bytes'] = total_bytes
    return manifest


def safe_extract(archive: Path, dest: Path) -> None:
    if dest.exists():
        shutil.rmtree(dest)
    dest.mkdir(parents=True)
    try:
        with tarfile.open(archive, 'r:gz') as tf:
            members = tf.getmembers()
            if not members:
                raise OtaError('压缩包为空')
            for m in members:
                name = m.name
                if not name or name.startswith('/'):
                    raise OtaError('压缩包含绝对路径：%r' % name)
                norm = posixpath.normpath(name)
                if norm in ('.', ''):
                    continue
                if norm.startswith('../') or norm == '..' or '/../' in ('/' + norm + '/'):
                    raise OtaError('压缩包含越界路径：%r' % name)
                if not (m.isfile() or m.isdir()):
                    raise OtaError('压缩包含不支持的条目类型：%s' % name)
                if norm != 'manifest.json' and norm != 'payload' and \
                        not norm.startswith('payload/'):
                    raise OtaError('压缩包含未知路径：%s' % name)
            tf.extractall(dest)
    except OtaError:
        raise
    except Exception as exc:
        raise OtaError('解包失败：%s' % exc) from exc


# ----------------------------------------------------------------- 安全检查

def check_safety(probe_base: str, force: bool, state: OtaState) -> None:
    if force:
        log('--force 已指定，跳过升级前车辆状态检查')
        return
    try:
        status = probe_get(probe_base, '/status')
        system = probe_get(probe_base, '/system')
    except OtaError as exc:
        raise OtaError('建图探针不可达，无法确认车辆状态：%s' % exc) from exc

    if status.get('mapping_running'):
        raise OtaError('正在建图，先结束建图再升级')
    if status.get('explore'):
        raise OtaError('正在探索，先停止探索再升级')
    save = status.get('save')
    if isinstance(save, dict) and save.get('running'):
        raise OtaError('正在保存地图，稍后再升级')
    if system.get('mapping_running'):
        raise OtaError('正在建图，先结束建图再升级')

    if status.get('stack_active'):
        mode = str(system.get('mode') or '').strip().lower()
        if mode not in ('idle', 'estop'):
            raise OtaError('当前模式为 %r，请先切到 idle 或急停停放状态再升级' %
                           (system.get('mode'),))
    log('车辆状态检查通过（stack_active=%s, mode=%s, mapping=%s）' % (
        status.get('stack_active'), system.get('mode'),
        bool(status.get('mapping_running') or system.get('mapping_running'))))


# ----------------------------------------------------------------- 备份 / 还原

def remove_path(path: Path) -> None:
    if not os.path.lexists(path):
        return
    if path.is_symlink() or path.is_file():
        path.unlink()
    else:
        shutil.rmtree(path)


def backup_packages(install_dir: Path, backup_root: Path,
                    packages: list[str], state: OtaState) -> dict:
    backup_install = backup_root / 'install'
    backup_install.mkdir(parents=True, exist_ok=True)
    meta = {'packages': {}, 'created_at': now_ts()}
    for i, pkg in enumerate(packages):
        src = install_dir / pkg
        existed = os.path.lexists(src)
        meta['packages'][pkg] = {'existed': existed}
        if existed:
            dst = backup_install / pkg
            shutil.copytree(src, dst, symlinks=True, copy_function=shutil.copy2)
        state.set_progress(
            'backing_up', 30 + int((i + 1) * 10 / max(1, len(packages))),
            '已备份 %s（%d/%d）' % (pkg, i + 1, len(packages)),
            backup_dir=str(backup_root))
    write_json_atomic(backup_root / 'meta.json', meta)
    return meta


def apply_payload(extract_dir: Path, install_dir: Path,
                  manifest: dict, state: OtaState) -> None:
    payload_root = extract_dir / 'payload'
    files = manifest['files']
    total = max(1, len(files))
    for i, item in enumerate(files):
        rel = item['path']
        src = payload_root / rel
        dst = install_dir / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        tmp = dst.with_name(dst.name + '.ota-tmp-%d' % os.getpid())
        try:
            shutil.copy2(src, tmp)
            os.chmod(tmp, stat.S_IMODE(src.stat().st_mode))
            os.replace(tmp, dst)
        except Exception:
            try:
                tmp.unlink()
            except OSError:
                pass
            raise
        if i % 10 == 0 or i == len(files) - 1:
            state.set_progress(
                'applying', 35 + int((i + 1) * 25 / total),
                '替换运行时文件 %d/%d' % (i + 1, len(files)))


def restore_packages(install_dir: Path, backup_root: Path, meta: dict,
                     state: OtaState) -> None:
    backup_install = backup_root / 'install'
    packages = list(meta.get('packages', {}).keys())
    for i, pkg in enumerate(packages):
        info = meta['packages'].get(pkg, {})
        dst = install_dir / pkg
        remove_path(dst)
        if info.get('existed'):
            src = backup_install / pkg
            if not src.exists():
                raise OtaError('备份缺失：%s' % src)
            shutil.copytree(src, dst, symlinks=True, copy_function=shutil.copy2)
        state.set_progress(
            'restoring', 15 + int((i + 1) * 20 / max(1, len(packages))),
            '回滚包 %s（%d/%d）' % (pkg, i + 1, len(packages)))


def prune_backups(backups_dir: Path, keep: int) -> None:
    try:
        dirs = [p for p in backups_dir.iterdir() if p.is_dir()]
        dirs.sort(key=lambda p: p.stat().st_mtime, reverse=True)
        for old in dirs[keep:]:
            shutil.rmtree(old, ignore_errors=True)
    except Exception:
        pass


# ----------------------------------------------------------------- 服务与健康

def wait_probe_http(probe_base: str, timeout: float = 30.0) -> dict:
    deadline = time.monotonic() + timeout
    last = ''
    while time.monotonic() < deadline:
        if systemctl_active(PROBE_UNIT):
            try:
                status = probe_get(probe_base, '/status', timeout=2.0)
                if isinstance(status, dict):
                    return status
            except OtaError as exc:
                last = str(exc)
        else:
            last = '%s 未处于 active' % PROBE_UNIT
        time.sleep(1.0)
    raise OtaError('探针恢复超时：%s' % last)


def module_state(health: dict, key: str) -> str | None:
    for m in health.get('modules', []) or []:
        if isinstance(m, dict) and m.get('key') == key:
            return str(m.get('state') or '')
    return None


def wait_stack_health(probe_base: str, timeout: float, min_nodes: int) -> dict:
    deadline = time.monotonic() + timeout
    last: dict = {
        'ok': False,
        'stack_service_active': False,
        'probe_reachable': False,
        'node_count': 0,
        'odom_state': None,
        'mode_state': None,
        'error': '',
    }
    while time.monotonic() < deadline:
        last['stack_service_active'] = systemctl_active(STACK_UNIT)
        try:
            status = probe_get(probe_base, '/status', timeout=2.0)
            system = probe_get(probe_base, '/system', timeout=2.5)
            health = probe_get(probe_base, '/health', timeout=2.5)
            last['probe_reachable'] = True
            last['stack_active'] = bool(status.get('stack_active'))
            last['node_count'] = int(system.get('node_count') or 0)
            last['mode'] = system.get('mode')
            last['odom_state'] = module_state(health, 'odom')
            last['mode_state'] = module_state(health, 'mode')
            last['rates'] = system.get('rates')
            last['error'] = ''
            if (last['stack_service_active'] and last['stack_active']
                    and last['node_count'] >= min_nodes
                    and last['odom_state'] == 'ok'
                    and last['mode_state'] in (None, 'ok')):
                last['ok'] = True
                return last
        except OtaError as exc:
            last['probe_reachable'] = False
            last['error'] = str(exc)
        time.sleep(2.0)
    return last


def diagnostics(probe_base: str, health: dict) -> dict:
    out = {'health': health}
    try:
        out['status'] = probe_get(probe_base, '/status', timeout=2.0)
        out['system'] = probe_get(probe_base, '/system', timeout=2.0)
        out['probe_health'] = probe_get(probe_base, '/health', timeout=2.0)
    except Exception as exc:
        out['probe_error'] = str(exc)
    out['stack_log_tail'] = tail_text(Path('/var/log/cerberus/stack.log'))
    out['probe_log_tail'] = tail_text(Path('/var/log/cerberus/probe.log'))
    return out


# ----------------------------------------------------------------- 主流程

def main() -> int:
    parser = argparse.ArgumentParser(description='Cerberus X5 ROS2 远程升级执行器')
    parser.add_argument('--ws-root', default='/root/ros2_ws')
    parser.add_argument('--install-dir', default='')
    parser.add_argument('--state-dir', default='')
    parser.add_argument('--probe', default=DEFAULT_PROBE)
    parser.add_argument('--archive', default='',
                        help='已上传到 .ota/incoming 的包名，或绝对路径')
    parser.add_argument('--url', default='', help='远程包 http/https 地址')
    parser.add_argument('--sha256', default='', help='升级包期望 sha256')
    parser.add_argument('--force', action='store_true',
                        help='跳过升级前车辆状态检查（危险，仅 CLI 调试）')
    parser.add_argument('--health-timeout', type=int, default=120)
    parser.add_argument('--min-nodes', type=int, default=8)
    parser.add_argument('--keep-backups', type=int, default=5)
    parser.add_argument('--log-file', default='')
    args = parser.parse_args()

    if os.geteuid() != 0:
        print('必须以 root 运行', file=sys.stderr)
        return 1

    ws_root = Path(args.ws_root).resolve()
    install_dir = Path(args.install_dir).resolve() if args.install_dir else ws_root / 'install'
    state_dir = Path(args.state_dir).resolve() if args.state_dir else ws_root / '.ota'
    incoming_dir = state_dir / 'incoming'
    backups_dir = state_dir / 'backups'
    state_path = state_dir / 'state.json'
    if not install_dir.is_dir():
        print('安装目录不存在：%s' % install_dir, file=sys.stderr)
        return 1
    state_dir.mkdir(parents=True, exist_ok=True)
    incoming_dir.mkdir(parents=True, exist_ok=True)
    backups_dir.mkdir(parents=True, exist_ok=True)
    os.chmod(state_dir, 0o700)

    # 单实例锁：避免两个升级任务同时改 install/
    lock_path = state_dir / 'ota.lock'
    lock_fh = lock_path.open('w')
    try:
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('另一个升级任务正在运行', file=sys.stderr)
        return 2

    old_state = read_json(state_path, {}) or {}
    state = OtaState(state_path, old_state)
    old_version = old_state.get('current_version') if isinstance(old_state, dict) else None
    state.update(previous_version=None, current_version=old_version,
                 log_file=args.log_file or None)
    run_id = time.strftime('%Y%m%d-%H%M%S') + '-p%d' % os.getpid()
    extract_dir = state_dir / 'tmp' / ('extract-' + run_id)
    backup_root = backups_dir / run_id
    archive: Path | None = None
    manifest: dict | None = None
    backup_meta: dict | None = None
    services_touched = False
    stack_was_active = systemctl_active(STACK_UNIT)
    probe_was_active = systemctl_active(PROBE_UNIT)

    try:
        # 1) 获取升级包
        state.set_progress('queued', 1, '准备升级包')
        if not args.archive and not args.url:
            raise OtaError('必须指定 --archive 或 --url')
        if args.url:
            name = os.path.basename(urllib.parse.urlparse(args.url).path) or \
                ('cerberus-%s.tar.gz' % run_id)
            name = ''.join(c if (c.isalnum() or c in '._-') else '_'
                           for c in name)
            if not name.endswith(('.tar.gz', '.tgz')):
                name += '.tar.gz'
            archive = incoming_dir / ('url-' + run_id + '-' + name)
            state.set_progress('downloading', 3, '开始下载升级包',
                               archive=args.url)
            digest = download_archive(args.url, archive, args.sha256 or None, state)
        else:
            p = Path(args.archive)
            if not p.is_absolute():
                p = incoming_dir / p
            if not p.is_file():
                raise OtaError('找不到升级包：%s' % p)
            archive = p
            digest = sha256_file(archive)
            if args.sha256 and digest.lower() != args.sha256.lower():
                raise OtaError('升级包 sha256 不匹配：期望 %s，实际 %s' %
                               (args.sha256, digest))
        state.update(archive=str(archive), sha256=digest)

        # 2) 解包 + 校验
        state.set_progress('verifying', 18, '正在校验升级包')
        safe_extract(archive, extract_dir)
        manifest = validate_manifest(extract_dir)
        new_version = str(manifest['version'])
        state.update(candidate_version=new_version,
                     packages=manifest['_packages'],
                     file_count=len(manifest['files']),
                     progress=24)
        log('升级包校验通过：version=%s packages=%s files=%d' % (
            new_version, ','.join(manifest['_packages']),
            len(manifest['files'])))

        # 3) 车辆状态检查
        state.set_progress('checking', 25, '检查车辆状态')
        check_safety(args.probe, args.force, state)

        # 4) 停服务
        state.set_progress('stopping', 28, '停止整机栈与探针')
        services_touched = True
        systemctl_do('stop', STACK_UNIT)
        wait_service_inactive(STACK_UNIT, timeout=30)
        systemctl_do('stop', PROBE_UNIT)
        wait_service_inactive(PROBE_UNIT, timeout=30)

        # 5) 备份
        state.set_progress('backing_up', 30, '备份当前包')
        backup_meta = backup_packages(
            install_dir, backup_root, manifest['_packages'], state)

        # 6) 替换文件
        state.set_progress('applying', 35, '写入新版本文件')
        apply_payload(extract_dir, install_dir, manifest, state)

        # 7) 启动 probe 验证新探针可用，再启动 stack
        state.set_progress('restarting', 62, '启动建图探针')
        systemctl_do('start', PROBE_UNIT)
        wait_probe_http(args.probe, timeout=30)

        state.set_progress('restarting', 68, '启动整机栈')
        systemctl_do('start', STACK_UNIT)

        # 8) 健康检查
        state.set_progress('health_checking', 75, '等待整机栈恢复')
        health = wait_stack_health(args.probe, args.health_timeout, args.min_nodes)
        if not health.get('ok'):
            diag = diagnostics(args.probe, health)
            state.update(diagnostics=diag)
            raise OtaError('升级后健康检查失败：' + json.dumps(
                health, ensure_ascii=False)[:500])

        # 9) 成功
        state.finish(
            'success', 100, '升级成功：%s' % new_version,
            current_version=new_version,
            previous_version=old_version,
            health=health,
            backup_dir=str(backup_root))
        prune_backups(backups_dir, args.keep_backups)
        try:
            shutil.rmtree(extract_dir, ignore_errors=True)
        except Exception:
            pass
        log('升级成功，当前版本 %s' % new_version)
        return 0

    except Exception as exc:
        log('升级失败：%s' % exc)
        # 若已经停服务但还没开始改文件（例如备份失败），把原服务拉起来即可
        rollback_info = {'attempted': False}
        if backup_meta is None and services_touched:
            try:
                if probe_was_active and not systemctl_active(PROBE_UNIT):
                    systemctl_do('start', PROBE_UNIT)
                if stack_was_active and not systemctl_active(STACK_UNIT):
                    systemctl_do('start', STACK_UNIT)
                rollback_info['services_restarted'] = True
            except Exception as rexc:
                rollback_info['services_restarted'] = False
                rollback_info['error'] = '服务恢复失败：%s' % rexc
                log('服务恢复失败：%s' % rexc)
        elif backup_meta is not None:
            rollback_info['attempted'] = True
            try:
                state.set_progress('rolling_back', 50, '升级失败，开始回滚')
                systemctl_do('stop', STACK_UNIT)
                wait_service_inactive(STACK_UNIT, timeout=20)
                systemctl_do('stop', PROBE_UNIT)
                wait_service_inactive(PROBE_UNIT, timeout=20)
                restore_packages(install_dir, backup_root, backup_meta, state)
                systemctl_do('start', PROBE_UNIT)
                try:
                    wait_probe_http(args.probe, timeout=30)
                except Exception as pexc:
                    rollback_info['probe_warning'] = str(pexc)
                systemctl_do('start', STACK_UNIT)
                rh = wait_stack_health(
                    args.probe, args.health_timeout, args.min_nodes)
                rollback_info['health'] = rh
                rollback_info['ok'] = bool(rh.get('ok'))
            except Exception as rexc:
                rollback_info['ok'] = False
                rollback_info['error'] = str(rexc)
                log('回滚失败：%s' % rexc)
        status = 'rolled_back' if rollback_info.get('attempted') and \
            rollback_info.get('ok') else (
                'rollback_failed' if rollback_info.get('attempted')
                else 'failed')
        state.finish(
            status, 100,
            ('升级失败并已回滚' if status == 'rolled_back'
             else '升级失败' + ('且回滚失败' if status == 'rollback_failed' else '')),
            current_version=old_version,
            previous_version=None,
            error=str(exc),
            rollback=rollback_info,
            backup_dir=str(backup_root) if backup_meta is not None else None)
        try:
            shutil.rmtree(extract_dir, ignore_errors=True)
        except Exception:
            pass
        return 1
    finally:
        try:
            fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)
        except Exception:
            pass
        lock_fh.close()


if __name__ == '__main__':
    raise SystemExit(main())

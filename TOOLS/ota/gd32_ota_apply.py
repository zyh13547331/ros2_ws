#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板端 GD32 固件远程升级执行器（由 panel 的 /api/ota/gd32/start 调用）。

职责：
  1. 校验上传的 App 镜像（.hex/.bin、A/B 槽起始地址、向量表、大小）
  2. 升级前检查车辆状态（未建图、处于 idle/estop）
  3. 停止 cerberus-stack，释放 /dev/ttyS1（chassis_driver 独占串口）
  4. 调用 gd32_ota.OtaClient 完成 ENTER -> BEGIN -> DATA -> END -> ACTIVATE，
     并等待新 App 启动 + 5s RTC CONFIRM 稳定窗口
  5. 恢复 cerberus-stack 并做健康检查
  6. 任何失败都尽量把整机栈恢复，状态写入 .ota/gd32_state.json 供 panel 展示

与 ota_apply.py 一样，同一时间只允许一个任务（flock）。
"""

import argparse
import fcntl
import hashlib
import os
import sys
import time
from pathlib import Path

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.dirname(_HERE), os.path.dirname(os.path.dirname(_HERE)),
           os.path.dirname(os.path.dirname(os.path.dirname(_HERE)))):
    if os.path.isfile(os.path.join(_p, 'x5_protocol.py')):
        sys.path.insert(0, _p)
        break

import gd32_ota                              # noqa: E402
import ota_apply as oa                       # noqa: E402

STACK_UNIT = 'cerberus-stack'
PROBE_UNIT = 'cerberus-probe'
DEFAULT_PROBE = 'http://127.0.0.1:8095'
DEFAULT_PORT = '/dev/ttyS1'

STAGE_TO_STATUS = {
    'entering': 'entering',
    'erasing': 'erasing',
    'transferring': 'transferring',
    'verifying': 'verifying',
    'activating': 'activating',
    'waiting_app': 'waiting_app',
    'settling': 'settling',
    'success': 'success',
}


class GState:
    """固件升级状态写盘器；panel 通过 .ota/gd32_state.json 轮询。"""

    def __init__(self, state_path: Path, old_state: dict | None):
        self.path = state_path
        old = old_state if isinstance(old_state, dict) else {}
        self.data = {
            'status': 'queued',
            'progress': 0,
            'message': '',
            'pid': os.getpid(),
            'started_at': time.time(),
            'updated_at': time.time(),
            'finished_at': None,
            'image': None,
            'image_name': None,
            'image_size': 0,
            'image_sha256': None,
            'version': None,
            'target_slot': None,
            'current_slot': old.get('current_slot'),
            'current_version': old.get('current_version'),
            'new_slot': None,
            'new_version': None,
            'new_confirmed': False,
            'stack_was_active': None,
            'stack_restarted': False,
            'health': None,
            'error': '',
            'log_file': None,
        }
        oa.write_json_atomic(self.path, self.data)

    def update(self, **kwargs) -> None:
        self.data.update(kwargs)
        self.data['updated_at'] = time.time()
        self.data['pid'] = os.getpid()
        oa.write_json_atomic(self.path, self.data)

    def set_progress(self, status: str, progress: int, message: str, **kwargs):
        progress = max(0, min(100, int(progress)))
        oa.log('%s (%d%%) %s' % (status, progress, message))
        self.update(status=status, progress=progress,
                    message=message, **kwargs)

    def finish(self, status: str, progress: int, message: str, **kwargs):
        progress = max(0, min(100, int(progress)))
        oa.log('%s (%d%%) %s' % (status, progress, message))
        self.update(status=status, progress=progress, message=message,
                    finished_at=time.time(), **kwargs)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def resolve_image(ws_root: Path, incoming_dir: Path, raw: str) -> Path:
    p = Path(raw)
    if not p.is_absolute():
        p = incoming_dir / os.path.basename(raw)
    p = p.resolve()
    if not p.is_file():
        raise oa.OtaError('找不到固件镜像：%s' % p)
    if p.suffix.lower() not in ('.hex', '.bin'):
        raise oa.OtaError('只支持 .hex / .bin 镜像')
    return p


def state_slot_name(v) -> str:
    try:
        return 'A' if int(v) == 0 else 'B'
    except (TypeError, ValueError):
        return '?'


def main() -> int:
    parser = argparse.ArgumentParser(description='Cerberus GD32 固件升级执行器')
    parser.add_argument('--ws-root', default='/root/ros2_ws')
    parser.add_argument('--state-dir', default='')
    parser.add_argument('--probe', default=DEFAULT_PROBE)
    parser.add_argument('--port', default=DEFAULT_PORT)
    parser.add_argument('--image', required=True,
                        help='.ota/gd32/incoming 下的镜像名，或绝对路径')
    parser.add_argument('--version', type=lambda s: int(s, 0), default=0)
    parser.add_argument('--slot', choices=['auto', 'A', 'B'], default='auto')
    parser.add_argument('--force', action='store_true',
                        help='跳过升级前车辆状态检查（危险，仅 CLI 调试）')
    parser.add_argument('--no-restore-stack', action='store_true',
                        help='升级后不自动启动 cerberus-stack')
    parser.add_argument('--health-timeout', type=int, default=120)
    parser.add_argument('--min-nodes', type=int, default=8)
    parser.add_argument('--log-file', default='')
    args = parser.parse_args()

    if os.geteuid() != 0:
        print('必须以 root 运行', file=sys.stderr)
        return 1

    ws_root = Path(args.ws_root).resolve()
    state_dir = Path(args.state_dir).resolve() if args.state_dir else ws_root / '.ota'
    gd32_dir = state_dir / 'gd32'
    incoming_dir = gd32_dir / 'incoming'
    state_path = state_dir / 'gd32_state.json'
    state_dir.mkdir(parents=True, exist_ok=True)
    incoming_dir.mkdir(parents=True, exist_ok=True)
    os.chmod(state_dir, 0o700)

    lock_path = state_dir / 'gd32.lock'
    lock_fh = lock_path.open('w')
    try:
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('另一个固件升级任务正在运行', file=sys.stderr)
        return 2

    old_state = oa.read_json(state_path, {}) or {}
    state = GState(state_path, old_state)
    stack_was_active = oa.systemctl_active(STACK_UNIT)
    stopped_stack = False
    restore_needed = stack_was_active and not args.no_restore_stack
    client = None

    try:
        # 1) 本地镜像/参数校验（尚未动服务）
        state.set_progress('checking', 3, '校验固件镜像')
        image = resolve_image(ws_root, incoming_dir, args.image)
        slot, data = gd32_ota.load_image(image)
        size = len(data)
        digest = sha256_file(image)
        version = args.version if args.version else (int(time.time()) & 0xFFFFFFFF)
        target_slot = None if args.slot == 'auto' else (0 if args.slot == 'A' else 1)
        state.update(image=str(image), image_name=image.name,
                     image_size=size, image_sha256=digest,
                     version=version,
                     target_slot='auto' if target_slot is None
                     else state_slot_name(target_slot),
                     stack_was_active=stack_was_active,
                     log_file=args.log_file or None)
        oa.log('镜像校验通过：%s slot=%s size=%d sha256=%s version=%d' % (
            image.name, state_slot_name(slot), size, digest[:16], version))

        # 2) 车辆状态检查
        state.set_progress('checking', 6, '检查车辆状态')
        oa.check_safety(args.probe, args.force, state)

        # 3) 停整机栈释放串口
        state.set_progress('stopping', 8, '停止整机栈，释放 /dev/ttyS1')
        oa.systemctl_do('stop', STACK_UNIT)
        stopped_stack = True
        if not oa.wait_service_inactive(STACK_UNIT, timeout=30):
            raise oa.OtaError('cerberus-stack 未能在 30s 内停止')
        time.sleep(1.0)   # 等 chassis_driver 退出、串口释放

        # 4) 串口升级
        def progress_cb(stage, pct, message):
            if stage == 'success':
                # 成功状态等整机栈恢复/健康检查后再由 finish() 写入
                return
            status = STAGE_TO_STATUS.get(stage, stage)
            overall = 10 + int(max(0, min(100, pct)) * 0.80)
            state.set_progress(status, overall, message)

        def settled_cb(up):
            state.update(new_slot=int(up.offset) & 0xFF,
                         new_version=int(up.value) & 0xFFFFFFFF,
                         new_confirmed=True,
                         current_slot=int(up.offset) & 0xFF,
                         current_version=int(up.value) & 0xFFFFFFFF)

        state.set_progress('entering', 10, '打开串口并进入 Bootloader')
        client = gd32_ota.OtaClient(args.port, 115200, verbose=False)
        client.open()
        client.upgrade(image, version, target_slot,
                       progress=progress_cb, settled_cb=settled_cb)
        client.close()
        client = None

        # 5) 恢复整机栈 + 健康检查
        health = None
        if restore_needed:
            state.set_progress('restarting', 94, '启动整机栈')
            oa.systemctl_do('start', STACK_UNIT)
            state.update(stack_restarted=True)
            state.set_progress('health_checking', 97, '等待整机栈恢复')
            health = oa.wait_stack_health(
                args.probe, args.health_timeout, args.min_nodes)
            if health.get('ok'):
                state.finish('success', 100, '固件升级成功，整机栈已恢复',
                             health=health)
            else:
                state.finish('success', 100,
                             '固件升级成功，但整机栈健康检查未通过',
                             health=health)
        else:
            state.finish('success', 100, '固件升级成功（整机栈保持停止）')
        return 0

    except Exception as exc:                # noqa: BLE001
        oa.log('固件升级失败：%s' % exc)
        state.update(error=str(exc))
        # 失败后尽量恢复整机栈，避免现场整车不可用
        if stopped_stack and stack_was_active and not oa.systemctl_active(STACK_UNIT):
            try:
                state.set_progress('restarting', 94, '升级失败，恢复整机栈')
                oa.systemctl_do('start', STACK_UNIT)
                state.update(stack_restarted=True)
            except Exception as rexc:        # noqa: BLE001
                oa.log('恢复整机栈失败：%s' % rexc)
        state.finish('failed', 100, '固件升级失败：%s' % exc,
                     error=str(exc))
        return 1
    finally:
        if client is not None:
            try:
                client.close()
            except Exception:               # noqa: BLE001
                pass
        try:
            lock_fh.close()
        except Exception:                   # noqa: BLE001
            pass


if __name__ == '__main__':
    raise SystemExit(main())

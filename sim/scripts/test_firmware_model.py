#!/usr/bin/env python3
"""Task 13: 固件行为模型单测 + sim_chassis_firmware pty 进程冒烟。"""
import os
import select
import signal
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
CONFIG = os.path.join(SIM_ROOT, 'config', 'firmware.yaml')

from cerberus_sim.firmware_model import (  # noqa: E402
    FirmwareConfig, FirmwareModel, DownCmd, load_firmware_config,
    parse_up, build_up,
    CMD_ENABLE, CMD_CLEAR_ESTOP, CMD_ESTOP_LATCH,
    FLAG_MOTION_EN, FLAG_ESTOP,
)

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def unit_tests():
    # 0) 配置档位
    ideal = load_firmware_config(CONFIG, 'ideal')
    phys = load_firmware_config(CONFIG, 'physical')
    check('config_ideal', ideal.deadband_mmps == 0 and ideal.noise_mmps == 0
          and ideal.odom_scale == 1.0, ideal)
    check('config_physical', phys.deadband_mmps == 80 and phys.noise_mmps == 15
          and abs(phys.odom_scale - 1.04) < 1e-9, phys)

    # 1) ideal 斜坡 + RUN 状态
    m = FirmwareModel(FirmwareConfig())
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=200, target_right=200), now=1.0)
    up = None
    for i in range(5):
        up = m.step(0.02, 1.0 + (i + 1) * 0.02, 0, 0)
    check('ramp_0.1s_40_60', 40 <= m.out_left <= 60, m.out_left)
    for i in range(20):
        up = m.step(0.02, 1.0 + (i + 6) * 0.02, 0, 0)
    check('ramp_0.5s_reaches_200', m.out_left == 200, m.out_left)
    check('run_state', up.state == 2 and bool(up.flags & FLAG_MOTION_EN),
          (up.state, up.flags))

    # 2) 限幅 + 原地转向
    fast = FirmwareConfig(accel_mmps2=10000, decel_mmps2=10000)
    m = FirmwareModel(fast)
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=800, target_right=800), now=1.0)
    for i in range(20):
        m.step(0.02, 1.02 + i * 0.02, 0, 0)
    check('clamp_500', m.out_left <= 500 and m.out_right <= 500
          and m.out_left == 500, (m.out_left, m.out_right))

    m = FirmwareModel(fast)
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=-500, target_right=500), now=1.0)
    for i in range(20):
        m.step(0.02, 1.02 + i * 0.02, 0, 0)
    check('pivot_scale_250', abs(m.out_left) <= 250 and abs(m.out_right) <= 250
          and m.out_left == -250 and m.out_right == 250,
          (m.out_left, m.out_right))

    # 3) TTL 过期减速 + 链路超时 LINK_LOST
    m = FirmwareModel(FirmwareConfig())
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=5,
                         target_left=200, target_right=200), now=1.0)
    outs = []
    up = None
    for i in range(6):
        up = m.step(0.02, 1.02 + i * 0.02, 0, 0)
        outs.append(m.out_left)
    peak = max(outs)
    check('ttl_expiry_decelerates', peak > 0 and outs[-1] < peak and m.out_left == 0,
          outs)
    check('ttl_expired_flag', bool(up.flags & 0x80), up.flags)
    up = m.step(0.02, 1.60, 0, 0)
    check('link_lost_state', up.state == 3 and not (up.flags & FLAG_MOTION_EN)
          and m.out_left == 0 and m.out_right == 0, (up.state, up.flags, m.out_left))

    # 4) 急停锁存/解除
    m = FirmwareModel(FirmwareConfig())
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE | CMD_ESTOP_LATCH, ttl_10ms=100,
                         target_left=200, target_right=200), now=1.0)
    up = m.step(0.02, 1.02, 0, 0)
    check('estop_latched', up.state == 4 and m.estop_latched
          and bool(up.flags & FLAG_ESTOP) and m.out_left == 0,
          (up.state, up.flags, m.estop_latched))
    m.on_command(DownCmd(seq=2, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=200, target_right=200), now=1.04)
    up = m.step(0.02, 1.06, 0, 0)
    check('estop_stays_without_clear', up.state == 4 and m.estop_latched,
          (up.state, m.estop_latched))
    m.on_command(DownCmd(seq=3, flags=CMD_ENABLE | CMD_CLEAR_ESTOP, ttl_10ms=100,
                         target_left=200, target_right=200), now=1.08)
    up = m.step(0.02, 1.10, 0, 0)
    check('estop_cleared_run', up.state == 2 and not m.estop_latched,
          (up.state, m.estop_latched))

    # 5) physical 死区
    m = FirmwareModel(FirmwareConfig(deadband_mmps=80))
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=50, target_right=50), now=1.0)
    for i in range(20):
        m.step(0.02, 1.02 + i * 0.02, 0, 0)
    check('deadband_blocks_50', m.out_left == 0 and m.out_right == 0,
          (m.out_left, m.out_right))
    m.on_command(DownCmd(seq=2, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=120, target_right=120), now=1.5)
    for i in range(20):
        m.step(0.02, 1.52 + i * 0.02, 0, 0)
    check('deadband_allows_120', m.out_left == 120 and m.out_right == 120,
          (m.out_left, m.out_right))

    # 6) 反向保护
    m = FirmwareModel(FirmwareConfig())
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=150, target_right=150), now=1.0)
    t = 1.0
    for _ in range(20):
        t += 0.02
        m.step(0.02, t, 150, 150)
    check('out_reaches_150', m.out_left == 150, m.out_left)
    m.on_command(DownCmd(seq=2, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=-200, target_right=-200), now=t)
    t += 0.02
    m.step(0.02, t, 150, 150)
    check('reverse_protection_no_negative', m.out_left >= 0, m.out_left)
    for _ in range(20):
        t += 0.02
        m.step(0.02, t, 0, 0)
    check('reverse_allowed_when_enc_zero', m.out_left < 0, m.out_left)

    # 7) odom_scale / 堵转
    m = FirmwareModel(FirmwareConfig(odom_scale=1.04, noise_mmps=0))
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=100, target_right=100), now=1.0)
    up = m.step(0.02, 1.02, 100, 50)
    check('odom_scale_exact', up.speed_left == round(100 * 1.04)
          and up.speed_right == round(50 * 1.04),
          (up.speed_left, up.speed_right))
    m2 = FirmwareModel(FirmwareConfig(stall_left=True, odom_scale=1.04))
    m2.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                          target_left=100, target_right=100), now=1.0)
    up2 = m2.step(0.02, 1.02, 100, 50)
    check('stall_left_zero', up2.speed_left == 0, up2.speed_left)

    # 8) build_up 帧可被 parse_up 校验且 CRC 正确
    m = FirmwareModel(FirmwareConfig())
    m.on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100,
                         target_left=200, target_right=100), now=1.0)
    up = m.step(0.02, 1.02, 120, 60, yaw_deg=12.5)
    frame = m.build_up(up.seq, up)
    check('build_up_len_60', len(frame) == 60, len(frame))
    parsed = parse_up(frame)
    check('parse_up_ok', parsed is not None and parsed.seq == up.seq
          and parsed.state == up.state and parsed.flags == up.flags
          and parsed.speed_left == up.speed_left
          and parsed.speed_right == up.speed_right
          and abs(parsed.yaw - 12.5) < 1e-6,
          None if parsed is None else (parsed.seq, parsed.state, parsed.flags,
                                       parsed.speed_left, parsed.speed_right, parsed.yaw))
    # CRC 翻一位应解析失败
    bad = bytearray(frame)
    bad[10] ^= 0x01
    check('parse_up_bad_crc_rejected', parse_up(bytes(bad)) is None)
    check('x5_module_build_up_same', len(build_up(seq=up.seq, state=up.state)) == 60)


def process_smoke():
    link = '/tmp/cerberus_chassis_pty'
    try:
        if os.path.islink(link) or os.path.exists(link):
            os.unlink(link)
    except Exception:
        pass
    subprocess.run(['bash', CLEANUP], capture_output=True)
    tmp_log = os.path.join(SIM_ROOT, 'logs', 'test_firmware_process.log')
    os.makedirs(os.path.dirname(tmp_log), exist_ok=True)
    lf = open(tmp_log, 'w')
    proc = subprocess.Popen(
        ['ros2', 'run', 'cerberus_sim', 'sim_chassis_firmware', '--ros-args',
         '-p', 'use_sim_time:=false', '-p', f'pty_link:={link}',
         '-p', 'firmware_model:=ideal'],
        stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
    fd = None
    try:
        deadline = time.monotonic() + 8.0
        up = False
        while time.monotonic() < deadline:
            if os.path.islink(link) and os.path.exists(link):
                up = True
                break
            time.sleep(0.1)
        check('pty_symlink_exists', up, link)
        check('process_alive_after_start', proc.poll() is None, proc.poll())

        def read_some(timeout=2.0, need=100):
            try:
                fd = os.open(link, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            except Exception as exc:
                return b'', repr(exc)
            buf = b''
            end = time.monotonic() + timeout
            try:
                while time.monotonic() < end and len(buf) < need:
                    r, _, _ = select.select([fd], [], [], 0.1)
                    if r:
                        try:
                            chunk = os.read(fd, 4096)
                        except BlockingIOError:
                            chunk = b''
                        except OSError as exc:
                            return buf, repr(exc)
                        if chunk:
                            buf += chunk
            finally:
                os.close(fd)
            return buf, ''

        data1, err1 = read_some(2.0, 120)
        check('reads_up_frames', b'\xaa\x55' in data1 and len(data1) >= 60,
              (len(data1), data1[:4].hex(), err1))

        # 关闭从端后进程仍存活、symlink 存在；重新打开仍能读帧
        time.sleep(0.8)
        alive = proc.poll() is None
        check('alive_after_slave_closed', alive, proc.poll())
        link_ok = os.path.islink(link) and os.path.exists(link)
        check('symlink_exists_after_slave_closed', link_ok, link)
        data2, err2 = read_some(2.0, 120)
        check('reads_frames_after_reopen', b'\xaa\x55' in data2 and len(data2) >= 60,
              (len(data2), data2[:4].hex(), err2))
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except Exception:
            try:
                proc.terminate()
            except Exception:
                pass
        try:
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        try:
            lf.close()
        except Exception:
            pass
        subprocess.run(['bash', CLEANUP], capture_output=True)


def main():
    unit_tests()
    process_smoke()
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())

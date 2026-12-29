# 步 1 实车基线（2026-12-27）

工具：`TOOLS/check/chassis_check.py ramp --speeds 0.08,0.10,0.12,0.15,0.25 --hold 4 --gap 2`
车：car_v3，track 324 mm，MG513 1:60，WHEEL_COUNTS_PER_REV 3120
固件：20261227（分支 `fix/20261227-motor-loop`）：`MOTOR_PWM_MAX=1000`、`PWM_TIM_PSC=7`（21 kHz）、
`PID_LEFT/RIGHT_KP=0.14`、`KI=0.23`、`MOTOR_MIN_PWM=250`、速度 LPF `tau=30 ms`、
新增堵转反向点动自恢复（1.5 s 不转→反向 100 ms→重试）。
ROS 侧：`wheel_deadband_mmps=110`、`wheel_deadband_floor_mmps=20`、`wheel_dither_enabled=true`、
`wheel_dither_pulse_frames=8`。

## 1. ramp 死区（架空，单位 mm/s）

目标 = `target_left_mmps/target_right_mmps`，实际 = `speed_left_mmps/speed_right_mmps`（1 Hz 诊断末值）。

### 改前（堵转自恢复只认"满 PWM"）

| 指令 | 目标 L/R | 实际 L/R（轮次 1） | 实际 L/R（轮次 2） |
|---|---|---|---|
| 80  | 80/80   | 60/60   | **0**/70 |
| 100 | 100/100 | 111/111 | 91/111 |
| 120 | 120/120 | **0**/121 | 111/121 |
| 150 | 150/150 | 121/131 | 151/141 |
| 250 | 250/250 | 232/242 | 222/222 |

两次各出现一次「左轮给了目标但速度 0」（间歇启动失败，见下「已知故障」）。

### 改后（堵转自恢复不限 PWM 门槛，1.5 s）

| 指令 | 目标 L/R | 实际 L/R（轮次 1） | 实际 L/R（轮次 2） |
|---|---|---|---|
| 80  | 80/80   | 70/80   | 141/91 |
| 100 | 100/100 | 121/111 | 101/91 |
| 120 | 120/120 | 111/121 | 121/111 |
| 150 | 150/150 | 192/131 | 141/131 |
| 250 | 250/250 | 222/242 | 242/222 |

两轮无 0 速度档。

### 结论

- **起转门槛**：80 mm/s 能起转（该档被 ROS 侧 deadband/dither 转成 110 mm/s 满幅脉冲，8 帧×20 ms）。
  裸固件起转门槛按 `MOTOR_MIN_PWM=250` 折算约 100~120 mm/s（与 deadband=110 一致）。
- **左右不对称**（同条件所需 PWM）：

  | 条件 | 左 | 右 | 左/右 |
  |---|---|---|---|
  | 架空 + 履带 | 520 | 360 | 1.44× |
  | 架空无履带   | 460 | 362 | 1.27× |
  | 落地（PSC=7）| ~740 | ~620 | 1.19× |

  → 左减速电机本身效率低 20~45%（无履带仍差 27%），非履带/地面所致。
- **过冲**：150/250 档左轮有 20~40 mm/s 过冲（积分 + 零负载）。

## 2. 电压

- 空载：11.0~11.6 V（`batt_pct=26`，3S 锂电 3.68 V/节）
- 带载 0.18 m/s 落地：10.0~10.8 V（历史最低瞬时 8.9 V，已随 PWM 上限/PSC 改动缓解）
- 结论：**26% 电量的电池在落地负载下是扭矩瓶颈**，基线数据必须记电量。

## 3. 脉冲传递 / 起步响应

- 0→180 mm/s：诊断 1 Hz 下约 **1.0~1.5 s** 到达 160+（`ACCEL_MMPS2=800` 理论 0.23 s，
  实际多出的是死区跨越 + 起步补偿）。
- `cmd_vel=0` 停车：改为「立刻断功率 + 清 PID」后，静止时 PWM=0（改前残留 140~240）。

## 4. 已知故障（硬件，软件兜底）

- **左轮间歇启动失败**：给定目标（任意速档）时约 1/3 概率 PWM 拉满仍 0 速度，偶尔自己恢复。
  手转左轮编码器有读数（80~101 mm/s）→ 编码器/线路正常；左右插头对调后故障跟随**电机**走
  → 判定为**左减速电机本体**（电刷/减速箱间歇卡）。
- 兜底：固件「堵转自恢复」——`|setpoint| ≥ EPS` 且 `|speed| < EPS` 连续 1.5 s →
  断功率 → 反向 400 PWM × 100 ms → 正向前静默 70 ms → 重试（无限次）。
- 落地 0.18 m/s 20 s：0 复位，但外壳干涉时会走走停停（外壳问题，非软件）。

---

## 5. 步 9 / M1 在线死区估计（2026-12-27 实测）

架空 0.08 m/s 连续 20 s（dither 区），诊断 1 Hz：

| 时间 | deadband_est | conf | 说明 |
|---|---|---|---|
| t=0 | 110.0 | 0.00 | 配置值（初始） |
| t=4 | 109.0 | 0.10 | 首次窗口更新 |
| t=14 | 108.0 | 0.20 | 再次下调 |

平均轮速 **L=75 / R=78**（目标 80 → 误差 −6.3% / −2.5%）。

## 6. 步 11 / M3 抖振时间窗平滑 A/B（2026-12-27 实测）

架空 0.08 m/s 15 s（dither 区），取 `/odom` twist.linear.x（325 样本）：

| 组 | mean | std |
|---|---|---|
| 平滑关（`odom_dither_smoothing_enabled=false`） | 0.079 | 0.0237 |
| 平滑开（`true` / `shadow=false`） | 0.082 | 0.0118 |

→ **std −50%**（验收 ≥30% 通过），均值 +3.8%（验收 ≤5% 通过）。

### E1/E3 完整矩阵（2026-12-28 补 dither-off 组）

同为架空 0.08 m/s 15 s、`/odom` twist.linear.x（325 样本）：

| dither | 平滑 | mean | std |
|---|---|---|---|
| off | 关/开等价（直通） | 0.083 | 0.0126 |
| on  | 关 | 0.079 | 0.0237 |
| on  | 开 | 0.082 | 0.0118 |

结论：方差主源是 dither（off→on 时 std 0.0126→0.0237）；平滑开把 dither-on 的
std 压回 0.0118，与 dither-off 的 0.0126 相当（−50%），均值几乎不变（+3.8%）。

## 7. 步 10 / M2a 热调度 5 分钟温升实验（2026-12-27 实测，架空 0.08 m/s 连续 dither 300 s）

| t (s) | state | thermal_est | derate | 速度 L/R |
|---|---|---|---|---|
| 0 | OK | 4.2 | 1.00 | 0/0 |
| 15 | OK | 16.7 | 1.00 | 91/91 |
| 30 | OK | 28.4 | 1.00 | 80/70 |
| 45 | WARN | 38.5 | 0.85 | 70/80 |
| 60 | DERATE | 47.4 | 0.60 | 0/10 |
| 75 | LIMIT | 55.3 | 0.35 | 0/0 |
| 300 | LIMIT | 109.1 | 0.35 | 0/10 |

结论：**当前阈值在 dither 工况下 45 s 就 WARN / 75 s 就 LIMIT**；derate 0.35 把目标 80 砍到 28
落入死区不转，堵转因子又推高模型 → 卡死 LIMIT。
→ 阈值需按 E4 重标；`dither_thermal_enabled=false` 已回退（接线保留）。

## 7.1 步 10 重标（2026-12-29，仍为影子：`enabled=false` / `shadow=true`）

实测曲线与模型完全吻合：`T(t) = T_ss·(1-e^{-t/120})`，`T_ss = pulse_energy·tau = 120`
（300 s 算得 110，实测 109）。所以问题不在模型，而在**阈值按归一化单位随手定的**
（20/30/40/50 = 稳态的 1/6~1/2）以及**降额砍幅值**。

两处改法：
1. **阈值按稳态比例**：`warn/derate/limit = 0.55/0.75/0.90 × T_ss` → 66/90/108
   （连续满幅 dither 约 95 s / 166 s / 276 s 才升级；5 min 连续 dither 只到 LIMIT 边缘）。
   迟滞从写死的 2.0 改成 `2%·T_ss`。归一化用的死区从写死的 `110.0` 改成参数
   `dither_thermal_deadband_mmps`（须等于 `wheel_deadband_mmps`），脉冲宽度用
   `wheel_dither_pulse_frames`。
2. **降额不再砍幅值 → 拉长脉冲间隔**（`VelocityIntent::set_dither_gap_frames`）：
   `gap = round(pulse_frames·(1/derate − 1))`，0.85/0.6/0.35 → 1/5/15 帧（pulse=8）。
   每个脉冲仍是满幅死区值（轮子真的动），只是发得更稀 → 平均速度按 derate 下降。
   `|raw| < 死区` 的抖振目标一律不降额（砍了就掉进死区 → 轮不转 → 堵转因子把模型
   推高 → 死锁在 LIMIT，正是 12-27 观测到的现象）；`|raw| ≥ 死区` 时降额后下限
   钳到 `deadband · derate_floor_ratio`（默认 1.0 = 死区）。

单测：`test_shadow_modules` 新增 8 条（45 s 仍 OK / 150 s WARN / 200 s DERATE /
300 s LIMIT / 300 s 温升≈109 / LIMIT 下 gap≈15 / 80mm/s 不降额 / 300mm/s 降额后≥110）；
`test_wheel_dither` 新增 5 条（无 gap 平均≈80 / 开 gap 后平均 44=110·4/(4+6) /
幅值仍 110 / 脉宽仍 4 帧无 burst / gap 归零后恢复 80）。

**仍未做（需实车）**：E4 温升 + 红外测温复核（判据 M9 ≤ 直发组 +5°C）；
确认后把 `dither_thermal_enabled: true` + `dither_thermal_shadow: false`。

采集口径：`dither_ab.py` 已含 E4（诊断新增 `thermal_gap`，CSV 增 `thermal_state/
thermal_est/derate_ratio/stall_proxy/thermal_gap`，汇总里 `metrics.thermal =
{first_seen_s, state_counts, peak_est, max_gap_frames, batt_mv_min}`）。架空跑：
`python3 TOOLS/bench/dither_ab.py drive --out /tmp/e4_shadow.csv --vx 0.08 --seconds 300`
预期 `first_seen_s` ≈ WARN 95s / DERATE 166s / LIMIT 276s。

## 7.2 步 10 重标后 E4 实跑（2026-12-29，架空 300 s @0.08 m/s，仍为影子）

采集：`dither_ab.py drive --vx 0.08 --seconds 300 --send-topic /cmd_vel_teleop`
（**坑**：栈在 `idle` 时 mux 不转发 `/cmd_vel` → 车不动且 `thermal_est` 恒 0；
要先 `ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode
"{mode: teleop, vision_enabled: false}"` 并改发 `/cmd_vel_teleop`。）
原始数据在板端 `/root/bench_20261229/e4_shadow.{csv,json,log}`。

| 量 | 值 |
|---|---|
| 电池 | 10.66~10.69 V（v_scale ≈ 1.33） |
| 脉冲占空比 duty | 0.894（raw=80，脉冲幅值=步9 估计死区） |
| 脉冲幅值均值 | **91.9 mm/s**（12-27 那轮是固定 110） |
| `thermal_state` 首次 WARN | **107.27 s**（无 DERATE / LIMIT） |
| `thermal_est` @300 s | 86.7（`max_gap_frames` = 1） |
| `/odom` vx 均值 | 86.3 mm/s（指令 80，+8%） |

**模型自洽性核对**：`p_mag = duty·(amp/110)²·(12.3/V)² = 0.894·0.698·1.327 = 0.828`
→ `T_ss = p_mag·120 = 99.3`；由 est@300 反推 `T_ss = 86.7/(1−e^{−2.5}) = 94.4`
（差 5%，在幅值漂移/量化内）。所以 12-27 的 109 与本轮 87 的差异**完全由
「脉冲幅值 110→92（步 9 在线死区）+ 占空比/电压」解释，模型参数不用改**。

**结论**：当前阈值 66/90/108 在 `0.08 m/s` 这种工况（amp≈92）下 5 分钟只到 WARN，
DERATE(90) 约 6 分钟；LIMIT(108) 需要 `T_ss>108`，也就是**幅值≈110 且低电压**
（p_mag≈1.0~1.33 → T_ss 120~160）时才到，约 2.5~3 分钟。
→ 是否把阈值再下调（让本工况 5 分钟内也能到 DERATE/LIMIT）**待定**，取决于
「0.08 m/s 连续 5 min dither」算不算需要保护的热工况 —— 需要红外测温（M9 判据
「≤ 直发组 +5°C」）才能拍板；在没有测温数据前建议**保持 66/90/108**（不误伤正常
低速行驶，最坏工况下仍能 2.5~3 分钟触发 LIMIT）。

**2026-12-29 决定（用户）**：本轮**没有测温工具**，M9 无法实测 → **步 10 保持影子**
（`dither_thermal_enabled: false` / `dither_thermal_shadow: true`，阈值保留 66/90/108）。
附带的安全证据：这 5 分钟内 `/var/log/cerberus/stack.log` 无 `chassis state -> BOOT`
（MCU 复位）、无 `LINK_LOST`、无 fault，电池 10.66~10.69 V 平稳 —— 12-27 的失效机
理（dither 电流尖峰 → 20V→12V 跌落 → MCU POR）在这组参数下未复现。
启用条件：等有测温（或 M2b 的电流/温度反馈）后做 M9 对照，再改
`enabled: true` / `shadow: false`。

## 8. R24 单测发现的真 bug（2026-12-27）

`cerberus_probe_cpp ProcessCtl::systemctl()`：管道 EOF 时 `break` 使 `reaped` 恒为 false，
被误判为超时返回 -2 → `stack_active()` 对 `systemctl is-active --quiet`（无输出）**永远 false**。
已修：EOF 后继续等 `waitpid` 收尾。单测：`test_process_ctl`（8s 超时强制结束实测 8.03 s）。

---

## 9. 换左电机后复测（2026-12-28）

左减速电机更换后（新电机，MG513 1:60）：

### 架空 ramp（3 轮，无一次 0 速度）

| 轮次 | 80 | 100 | 120 | 150 | 250 |
|---|---|---|---|---|---|
| 1 | 60/50 | 91/80 | 111/101 | 141/141 | 212/212 |
| 2 | 50/50 | 91/80 | 111/101 | 121/121 | 212/222 |
| 3 | 80/80 | 141/141 | — | 141/141 | 212/222 |

→ **左右对称、无间歇启动失败**（此前「左轮多需 20~45% PWM + 间歇不转」消失）；
编码器极性/比例正常；0 复位。

### 落地起步：静摩擦问题与修正

换电机后落地 0.18 m/s 从静止起不来（要推一下才走），原因：
- P 项起步 ~249 PWM，积分每 10ms 只涨 ~4 PWM；
- 到 1.5 s 时 PWM ~860 仍不足克服静摩擦，**而堵转自恢复正好 1.5 s 触发 → 反向点动
  + PID 清零** → 永远到不了够用的 PWM。

修正（firmware `1070718`）：
- `MOTOR_MIN_PWM 250 → 400`（静止起步补偿）
- `MOTOR_STALL_TICKS 150 → 400`（1.5 s → 4 s，给积分时间爬到 1000 PWM）

结果：**落地能自行起步**（用户确认）。

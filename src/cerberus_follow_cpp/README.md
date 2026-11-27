# cerberus_follow_cpp

视觉跟随节点 `follow_person`：锁定 person 目标，让车以约 1 m 距离跟人走。
原 Python 实现（`cerberus_task/follow_person.py`）已移植为 C++，实测 CPU
52.7% → 约 8%；A/B 台架（`TOOLS/bench/follow_ab_run.sh`）35 项状态迁移逐项
一致、峰值逐位一致、末帧文案逐字一致。

## 可执行 / 启动

```bash
ros2 run cerberus_follow_cpp follow_person
# 通常由 cerberus_task_cpp 的 task.launch.py 在 follow 模式下自动拉起
```

## 话题接口

| 方向 | 话题 | 说明 |
|---|---|---|
| 订 | `/cerberus/tracks` | ByteTrack 轨迹（含 track_id / 检测框） |
| 订 | `/camera/depth/image_raw` | 深度图，测距首选 |
| 订 | `/camera/color/camera_info` | 相机内参，深度缺失时几何估距用 |
| 订 | `/scan` | 雷达新鲜度判断 + 近障停车 |
| 订 | `/cerberus/mode/state` | 当前任务模式（非 follow 时不输出速度） |
| 发 | `cmd_vel_follow` | 跟随速度（进 mode_manager 的 follow 源） |
| 发 | `/cerberus/task/status` | 跟随状态（目标 id、距离、状态机阶段） |
| 发 | `/cerberus/nav/cancel` | 离开时撤销 Nav2 目标 |

## 行为要点

- **目标选择与锁定**：从 tracks 里选 person 类，按面积/中心偏好选目标并锁定
  track_id；目标丢失超过时限才允许换目标。
- **测距**：优先取检测框 ROI 内的深度中位数；深度不可用时退回相机几何 +
  地面约束估距（人高先验）。
- **默认走 Nav2**（`use_nav2: true`）：在目标后方生成导航目标，由 Nav2 绕障；
  `use_nav2: false` 时是纯局部 P 控（省约 110% CPU，但没有全局避障）。
  launch 层可用 `follow_force_nav2:=false` 覆盖。
- **弧线跟随（边走边转）**：局部 P 控下，偏角超过 `turn_in_place_angle` 后
  线速度在 `arc_slowdown_span` 弧度内线性衰减，而不是直接切零 —— 和手动
  W+D 一样走弧线，不会"偏一点就停平移、走走停停"。两个参数之和
  （默认 0.38+0.55=0.93rad≈53°）以内都保留前进分量，超过才纯转。
  `arc_steering: false` 可退回旧的"先转正再走"。
  Nav2 模式本来就只采样 `min_vel_x>0` 的速度，天然走弧线。
- **停止条件**：雷达数据过期、近障、目标丢失、模式不是 follow，任一命中
  立即停止输出并（如适用）取消 Nav2 目标。

## 源文件划分

按职责拆了 15 个文件（`src/`）：`follow_person_node`（编排）、`target_tracker`
（选目标/锁 id）、`depth_frame` + `project`（深度测距）、`scan_view` +
`obstacle`（雷达近障）、`nav2_goal_client`（目标下发）、`search_planner`
（跟丢后原地找）、`velocity_shaper` + `follow_control`（速度成形/P 控）、
`motion_guard`（安全门）、`state_reporter`（任务状态）、`params`、`tf_math`、
`main`。

## 调试

```bash
ros2 topic echo /cerberus/task/status --once   # 状态机在干什么
python3 TOOLS/test/fake_person.py              # 注入假目标验证链路（不用人站镜头前）
bash TOOLS/bench/follow_ab_run.sh both         # A/B 回归台架
```

-- Cerberus 2D 建图配置（Cartographer）
--
-- 与 slam_toolbox 的关键差别：
--   1. num_subdivisions_per_laser_scan > 1：把一帧扫描按 time_increment 拆成
--      若干时间片，每片用插值后的位姿单独插入子图，等于**补偿运动畸变**。
--      本车雷达 8Hz、单帧 123ms，原地转 0.5rad/s 时整帧内会拧 3.5°，
--      不拆的话每帧自己就是弯的，slam_toolbox 无法处理。
--      实测 /scan 的 time_increment=0.00019985s，620 点 × 该值 = 0.1237s，
--      与 scan_time 完全吻合，拆片是安全的。
--   2. 子图 + 位姿图回环，长走廊/大空间比单张栅格稳。
--
-- 不使用 /imu：固件只给 yaw（0.01° 量化、i16），没有可用线加速度，
-- cartographer 的 2D 重力对齐依赖线加速度，喂进去反而是噪声。
-- 航向已经由 EKF 融合进 odom，这里直接吃 odom 即可。

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  map_frame = "map",
  -- tracking_frame 只用于内部位姿表达，选车体即可
  tracking_frame = "base_footprint",
  -- published_frame = odom + provide_odom_frame = false
  --   => cartographer 只发 map->odom，odom->base_footprint 由 EKF 发，
  --      两边不会抢同一对 TF。
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,

  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  -- 关键：一帧扫描拆 3 片，靠 time_increment 逐片补位姿，用于去运动畸变。
  -- 实测拆分本身是安全的：静止时 map->odom 朝向摆动仅 0.17°。
  -- （曾有误判：把位姿乱跳归咎于拆片，其实真凶是下面的相关性匹配。）
  num_subdivisions_per_laser_scan = 3,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.5,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,

  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.0,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 2

TRAJECTORY_BUILDER_2D.min_range = 0.12
-- 场地是大工作室，不是小房间：四周墙体大多在 3~10m，近处只有零星杂物。
-- 实测一帧 617 个波束里 34% 在 10m 内无回波，有回波的点只有 10% 超过 3m。
-- 也就是说**远处那几十个点几乎是唯一能约束位姿的特征**，这里绝不能砍。
-- （曾经为了小房间压到 8m，那在大空间里等于把仅有的特征再削掉一截。）
-- 取满量程 10m，与驱动里的 range_max 保持一致。
TRAJECTORY_BUILDER_2D.max_range = 10.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.0
TRAJECTORY_BUILDER_2D.use_imu_data = false
-- 搜索窗必须收窄。原先照抄了 20°，但本车雷达一帧只有 400 个左右有效点、
-- 特征稀疏，20° 的范围足够让匹配跳到错误角度上：实测车**完全静止**时位姿在
-- 20.5° 区间里来回摆（正好顶在窗口边界），运动滤波器据此认为车一直在动，
-- 每秒硬插 9 个节点、单核 CPU 106%、位姿图积压上万，地图变成放射状。
-- 关掉在线相关性匹配：odom 已由 EKF 融合了 IMU 航向，先验足够准，
-- 交给 Ceres 在窗口内精修即可。相关性匹配是全局粗搜，在稀疏点云上容易
-- 落到错误角度，反而把好的先验带歪。
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(3.)

-- 运动滤波：决定「攒到什么程度才算一个新节点」。
-- 注意拆片后每秒最多有 8Hz × 3 = 24 条待插入数据，阈值给得太紧（比如时间
-- 0.1s）等于几乎每条都插一个新节点：车**静止**时也会 10 节点/秒地涨，
-- 每个节点都要跟所有已有子图做一次配准搜索，几分钟就把一个核吃满，
-- 处理跟不上还反过来丢数据。这里按真实位移/转角触发：
--   0.3m/s 直行 → 每 0.08m 一节点 ≈ 3.75 个/秒
--   0.3rad/s 旋转 → 每 2° 一节点 ≈ 2.6 个/秒
--   静止 → 每 1s 补一个，保证长时间静止也有新鲜帧约束
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 1.0
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.08
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.0)

-- 子图容量：每张子图累积多少帧。
-- 大工作室里回波稀疏（一帧仅 ~400 点，真正在 3m 外的只有几十个），
-- 60 帧一张子图时许多墙格只被命中一两次就被下一帧的自由空间抹掉，
-- 导致概率永远不过 65% 阈值，地图上看不到墙（实测 ≥65% 的格子只有 575 个）。
-- 加到 120 帧让同一面墙被反复命中，证据才得得住。
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 120
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- 占用概率的更新权重。默认 hit=0.55 / miss=0.49，两者很接近，
-- 意味着“打到一次”和“下一帧从旁边扫过（未打中）”的影响差不多大。
-- 位姿有 5cm 级误差时，同一面墙就会反复 hit/miss 拉锯，概率卡在 0.5 上不去。
-- 把 hit 提高、miss 降低，等于相信命中、弱化擦除，墙才能稳稳显出来。
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.65
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.45

POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.max_num_final_iterations = 5

return options

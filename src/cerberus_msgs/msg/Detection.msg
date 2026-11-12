# 目标类别编号
uint32 class_id
# 目标类别名称
string class_name
# 目标置信度，范围为 0.0 到 1.0
float32 confidence

# 检测框左上角坐标，单位为像素
float32 x_min
float32 y_min
# 检测框右下角坐标，单位为像素
float32 x_max
float32 y_max

# ===== 跟踪字段（cerberus_vision/byte_tracker_node 填充）=====
# ByteTrack 分配的稳定编号；0 = 未关联到任何轨迹（vision_node 直出时恒为 0）。
# 用途：
#   - follow_person 靠它锁定同一个目标，两人交叉时不会跳到另一个人；
#   - semantic_projection_node 靠它把多帧 3D 位置串起来估速度。
uint32 track_id
# 框中心的像素速度 px/s，由 ByteTrack 卡尔曼状态差分 + 一阶低通得到。
# 注意是【像素】速度，不是米制速度：它跟深度、内参都相关，
# 只能说明目标在画面里动得多快，不能直接当 m/s 用。
# 米制速度由 semantic_projection_node 在深度反投影后自己算。
float32 vx_px
float32 vy_px

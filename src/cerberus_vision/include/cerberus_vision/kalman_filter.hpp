// 8 维卡尔曼滤波（x, y, a, h, vx, vy, va, vh）。
//
// 1:1 对应 supervision 0.22.0 的 KalmanFilter：状态转移与观测矩阵都是
// 固定的常量模型，参数只有两个 std 权重。刻意不用 Eigen，用 8x8 定点展开
// 的裸数组 —— 这里每帧最多算几十条轨迹，且只有 4 维观测，写清楚比通用
// 矩阵库更不容易出错，编译也快。
#pragma once

#include <array>

namespace cerberus_vision
{
using Vec8 = std::array<double, 8>;
// 行主序 8x8
using Mat8 = std::array<double, 64>;

// 常量速度模型。状态：中心 (x,y)、宽高比 a=w/h、高 h 及各自速度。
class KalmanFilter
{
public:
  // 从一条观测 (x, y, a, h) 起一条新轨迹。
  void initiate(const std::array<double, 4> & measurement, Vec8 & mean, Mat8 & cov) const;

  // 预测。mean[7]（vh）在非 Tracked 状态下会被置 0，调用方负责处理。
  void predict(const Vec8 & mean, const Mat8 & cov, Vec8 & out_mean, Mat8 & out_cov) const;

  // 用观测 (x, y, a, h) 校正。
  void update(
    const Vec8 & mean, const Mat8 & cov,
    const std::array<double, 4> & measurement,
    Vec8 & out_mean, Mat8 & out_cov) const;

private:
  // 把状态投影到观测空间，返回 4 维均值 + 4x4 协方差。
  void project(
    const Vec8 & mean, const Mat8 & cov,
    std::array<double, 4> & proj_mean, std::array<double, 16> & proj_cov) const;

  static constexpr double kStdWeightPosition = 1.0 / 20.0;
  static constexpr double kStdWeightVelocity = 1.0 / 160.0;
};

}  // namespace cerberus_vision
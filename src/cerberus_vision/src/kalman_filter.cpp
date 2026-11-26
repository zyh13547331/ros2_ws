// 卡尔曼滤波实现。1:1 对应 supervision 0.22.0 KalmanFilter。
#include "cerberus_vision/kalman_filter.hpp"

#include <cmath>

namespace cerberus_vision
{
namespace
{
// 协方差是对角阵（predict 只加对角噪声），所以这里只需处理对角 + 少数
// 结构项。为了和 numpy 版逐位对齐，仍然按完整 8x8 做矩阵乘 —— 8x8 的
// 规模下代价可以忽略，正确性优先。
Mat8 mat_mul(const Mat8 & a, const Mat8 & b)
{
  Mat8 out{};
  for (int i = 0; i < 8; ++i) {
    for (int j = 0; j < 8; ++j) {
      double s = 0.0;
      for (int k = 0; k < 8; ++k) {
        s += a[i * 8 + k] * b[k * 8 + j];
      }
      out[i * 8 + j] = s;
    }
  }
  return out;
}

Mat8 mat_mul_t(const Mat8 & a, const Mat8 & b)
{
  // a * b^T
  Mat8 out{};
  for (int i = 0; i < 8; ++i) {
    for (int j = 0; j < 8; ++j) {
      double s = 0.0;
      for (int k = 0; k < 8; ++k) {
        s += a[i * 8 + k] * b[j * 8 + k];
      }
      out[i * 8 + j] = s;
    }
  }
  return out;
}

Vec8 mat_vec(const Mat8 & a, const Vec8 & v)
{
  Vec8 out{};
  for (int i = 0; i < 8; ++i) {
    double s = 0.0;
    for (int k = 0; k < 8; ++k) {
      s += a[i * 8 + k] * v[k];
    }
    out[i] = s;
  }
  return out;
}

// 4x4 的 Cholesky 求解 A x = b（A 对称正定）。对应 scipy 的
// cho_factor/cho_solve(lower=True)。观测维只有 4，手写比引 LAPACK 干净。
bool cho_solve4(
  const std::array<double, 16> & A, const std::array<double, 4> & b,
  std::array<double, 4> & x)
{
  // L 分解
  double L[4][4] = {{0}};
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j <= i; ++j) {
      double s = A[i * 4 + j];
      for (int k = 0; k < j; ++k) {
        s -= L[i][k] * L[j][k];
      }
      if (i == j) {
        if (s <= 0.0) {
          return false;
        }
        L[i][i] = std::sqrt(s);
      } else {
        L[i][j] = s / L[j][j];
      }
    }
  }
  // 前代 L y = b
  double y[4] = {0};
  for (int i = 0; i < 4; ++i) {
    double s = b[i];
    for (int k = 0; k < i; ++k) {
      s -= L[i][k] * y[k];
    }
    y[i] = s / L[i][i];
  }
  // 回代 L^T x = y
  for (int i = 3; i >= 0; --i) {
    double s = y[i];
    for (int k = i + 1; k < 4; ++k) {
      s -= L[k][i] * x[k];
    }
    x[i] = s / L[i][i];
  }
  return true;
}
}  // namespace

void KalmanFilter::initiate(
  const std::array<double, 4> & measurement, Vec8 & mean, Mat8 & cov) const
{
  mean = {measurement[0], measurement[1], measurement[2], measurement[3],
    0.0, 0.0, 0.0, 0.0};
  const double h = measurement[3];
  const double std_pos = 2.0 * kStdWeightPosition * h;
  const double std_vel = 10.0 * kStdWeightVelocity * h;
  const std::array<double, 8> std_v = {
    std_pos, std_pos, 1e-2, std_pos, std_vel, std_vel, 1e-5, std_vel};
  cov.fill(0.0);
  for (int i = 0; i < 8; ++i) {
    cov[i * 8 + i] = std_v[i] * std_v[i];
  }
}

void KalmanFilter::predict(
  const Vec8 & mean, const Mat8 & cov, Vec8 & out_mean, Mat8 & out_cov) const
{
  const double h = mean[3];
  const std::array<double, 8> std_v = {
    kStdWeightPosition * h, kStdWeightPosition * h, 1e-2,
    kStdWeightPosition * h, kStdWeightVelocity * h,
    kStdWeightVelocity * h, 1e-5, kStdWeightVelocity * h};

  // 常量速度转移矩阵：位置 += 速度 * dt(=1)
  Mat8 F{};
  for (int i = 0; i < 8; ++i) {
    F[i * 8 + i] = 1.0;
  }
  for (int i = 0; i < 4; ++i) {
    F[i * 8 + (4 + i)] = 1.0;
  }

  Mat8 motion_cov{};
  for (int i = 0; i < 8; ++i) {
    motion_cov[i * 8 + i] = std_v[i] * std_v[i];
  }

  out_mean = mat_vec(F, mean);
  Mat8 fc = mat_mul_t(F, cov);        // F * cov
  Mat8 fcf = mat_mul_t(fc, F);        // (F * cov) * F^T
  for (int i = 0; i < 64; ++i) {
    out_cov[i] = fcf[i] + motion_cov[i];
  }
}

void KalmanFilter::project(
  const Vec8 & mean, const Mat8 & cov,
  std::array<double, 4> & proj_mean, std::array<double, 16> & proj_cov) const
{
  const double h = mean[3];
  const std::array<double, 4> std_v = {
    kStdWeightPosition * h, kStdWeightPosition * h, 1e-1,
    kStdWeightPosition * h};

  // H = [I4 0]
  for (int i = 0; i < 4; ++i) {
    proj_mean[i] = mean[i];
  }
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      proj_cov[i * 4 + j] = cov[i * 8 + j];
    }
    // 观测噪声
    proj_cov[i * 4 + i] += std_v[i] * std_v[i];
  }
}

void KalmanFilter::update(
  const Vec8 & mean, const Mat8 & cov,
  const std::array<double, 4> & measurement,
  Vec8 & out_mean, Mat8 & out_cov) const
{
  std::array<double, 4> proj_mean{};
  std::array<double, 16> proj_cov{};
  project(mean, cov, proj_mean, proj_cov);

  // kalman_gain = cov * H^T * inv(proj_cov)，8x4
    //
    // 注意这里解的是 S * z_c = e_c（单位向量），不是 S * z_c = (P H^T)[:,c]：
    // gain[r][c] = sum_k (P H^T)[r][k] * S^{-1}[k][c]，而 S^{-1} 的第 c 列正是 z_c。
    // 一开始写成右端放 (P H^T)[:,c] 会多乘一次 P H^T，量纲错到爆掉（卡尔曼
    // 状态在第二帧就发散成几万像素）。
  std::array<double, 32> gain{};
    for (int c = 0; c < 4; ++c) {
      std::array<double, 4> e{};
      e[c] = 1.0;
      std::array<double, 4> z{};
      if (!cho_solve4(proj_cov, e, z)) {
      // 数值异常（协方差非正定）：退回不更新，宁可保留预测值，
      // 也不要让 NaN 传染到后续所有帧
      out_mean = mean;
      out_cov = cov;
      return;
    }
    for (int r = 0; r < 8; ++r) {
      double s = 0.0;
      for (int k = 0; k < 4; ++k) {
          s += cov[r * 8 + k] * z[k];
      }
        gain[r * 4 + c] = s;
    }
  }

  std::array<double, 4> innovation{};
  for (int i = 0; i < 4; ++i) {
    innovation[i] = measurement[i] - proj_mean[i];
  }

  out_mean = mean;
  for (int i = 0; i < 8; ++i) {
    double s = 0.0;
    for (int k = 0; k < 4; ++k) {
      s += innovation[k] * gain[i * 4 + k];
    }
    out_mean[i] += s;
  }

  // new_cov = cov - gain * proj_cov * gain^T
  out_cov = cov;
  for (int i = 0; i < 8; ++i) {
    for (int j = 0; j < 8; ++j) {
      double s = 0.0;
      for (int a = 0; a < 4; ++a) {
        for (int b = 0; b < 4; ++b) {
          s += gain[i * 4 + a] * proj_cov[a * 4 + b] * gain[j * 4 + b];
        }
      }
      out_cov[i * 8 + j] -= s;
    }
  }
}

}  // namespace cerberus_vision
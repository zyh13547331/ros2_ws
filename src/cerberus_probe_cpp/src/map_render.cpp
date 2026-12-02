#include "cerberus_probe_cpp/map_render.hpp"

#include <cmath>
#include <cstring>

#include "cerberus_probe_cpp/png.hpp"

namespace cerberus_probe_cpp
{

namespace
{

void set_px(std::vector<uint8_t> & rgb, int w, int h, int x, int y,
  uint8_t r, uint8_t g, uint8_t b)
{
  if (x < 0 || y < 0 || x >= w || y >= h) {
    return;
  }
  const size_t i = (static_cast<size_t>(y) * w + x) * 3;
  rgb[i] = r;
  rgb[i + 1] = g;
  rgb[i + 2] = b;
}

}  // namespace

bool world_to_px(double x, double y, double ox, double oy, double res,
  int w, int h, int & px, int & py)
{
  const double fx = (x - ox) / res;
  const double fy = (static_cast<double>(h) - 1.0) - (y - oy) / res;
  px = static_cast<int>(std::lround(fx));
  py = static_cast<int>(std::lround(fy));
  // PNG 第 0 行在顶部，世界 y 向上 -> 上面已翻转
  return px >= 0 && px < w && py >= 0 && py < h;
}

void draw_robot(std::vector<uint8_t> & rgb, int w, int h,
  const Pose2D & pose, double ox, double oy, double res, double radius_m)
{
  int cx = 0, cy = 0;
  // 车位姿允许画在边缘（车可能刚好出图），所以这里不强求在界内
  cx = static_cast<int>(std::lround((pose.x - ox) / res));
  cy = static_cast<int>(std::lround((static_cast<double>(h) - 1.0) - (pose.y - oy) / res));

  const int r_px = std::max(2, static_cast<int>(std::lround(radius_m / res)));
  // 朝向三角：从圆心沿 yaw 方向伸出 1.6r
  const double tip_len = r_px * 1.6;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (int y = cy - r_px * 2; y <= cy + r_px * 2; ++y) {
    for (int x = cx - r_px * 2; x <= cx + r_px * 2; ++x) {
      const double dx = x - cx;
      const double dy = y - cy;
      // 图像 y 向下，世界 y 向上 -> dy 取反
      const double wx = dx;
      const double wy = -dy;
      const double dist = std::hypot(wx, wy);
      // 圆盘
      if (dist <= r_px) {
        set_px(rgb, w, h, x, y, 230, 60, 60);
        continue;
      }
      // 前向三角
      const double along = wx * c + wy * s;
      const double across = -wx * s + wy * c;
      if (along > 0 && along <= tip_len &&
        std::abs(across) <= (tip_len - along) * 0.6)
      {
        set_px(rgb, w, h, x, y, 255, 200, 60);
      }
    }
  }
}

std::string render_map_png(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::optional<Pose2D> & robot,
  int scale, RenderMeta * meta)
{
  if (grid.info.width == 0 || grid.info.height == 0 || grid.data.empty()) {
    if (meta) {
      *meta = RenderMeta{};
    }
    // 占位图：160x40 深灰，前端看到的是"暂无地图"而不是破图
    std::vector<uint8_t> ph(static_cast<size_t>(160) * 40 * 3, 22);
    return encode_png_rgb(ph.data(), 160, 40);
  }

  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  const double res = grid.info.resolution;
  const double ox = grid.info.origin.position.x;
  const double oy = grid.info.origin.position.y;

  std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);
  // 三态着色：unknown->灰, free->近白, occupied->深色。
  // OccupancyGrid 的 data 是行主序、第 0 行对应世界最低 y（地图底边），
  // 而 PNG 第 0 行在顶部。这里必须上下翻转：draw_robot 和前端
  // mapClientToWorld 都是按 (h-1)-(y-oy)/res 算行号的，不翻转就差一次镜像。
  const size_t sw = static_cast<size_t>(w);
  const size_t sh = static_cast<size_t>(h);
  const size_t cells = grid.data.size() < sw * sh ? grid.data.size() : sw * sh;
  for (size_t i = 0; i < cells; ++i) {
    const int8_t v = grid.data[i];
    uint8_t r = 205, g = 205, b = 205;   // unknown
    if (v >= 0 && v <= 25) {
      r = g = b = 250;                   // free
    } else if (v >= 65) {
      r = 30; g = 34; b = 44;            // occupied
    }
    const size_t dst = (sh - 1 - i / sw) * sw + (i % sw);
    rgb[dst * 3] = r;
    rgb[dst * 3 + 1] = g;
    rgb[dst * 3 + 2] = b;
  }

  if (robot) {
    draw_robot(rgb, w, h, *robot, ox, oy, res);
  }

  if (meta) {
    meta->has_map = true;
    meta->width = w;
    meta->height = h;
    meta->resolution = res;
    meta->origin_x = ox;
    meta->origin_y = oy;
    meta->robot = robot;
  }

  if (scale > 1) {
    // 整数倍最近邻放大
    const int nw = w * scale;
    const int nh = h * scale;
    std::vector<uint8_t> big(static_cast<size_t>(nw) * nh * 3);
    for (int y = 0; y < nh; ++y) {
      const int sy = y / scale;
      const uint8_t * src = rgb.data() + static_cast<size_t>(sy) * w * 3;
      uint8_t * dst = big.data() + static_cast<size_t>(y) * nw * 3;
      for (int x = 0; x < nw; ++x) {
        const uint8_t * s = src + static_cast<size_t>(x / scale) * 3;
        dst[x * 3] = s[0];
        dst[x * 3 + 1] = s[1];
        dst[x * 3 + 2] = s[2];
      }
    }
    return encode_png_rgb(big.data(), nw, nh);
  }
  return encode_png_rgb(rgb.data(), w, h);
}

}  // namespace cerberus_probe_cpp

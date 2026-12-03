// 旋转被拒的现场取证（纯函数，无 ROS 依赖，可离线单测）
// ============================================================
// 为什么单独抽出来
//   leg_executor 原来把存证逻辑直接写在成员函数里，只能靠"真机被拒"才能
//   触发一次，等于永远得不到验证。抽成自由函数后，单元测试用的就是
//   生产代码本身（不是复制一份），才谈得上"验证过"。
//
// 存证内容 = 离线重放所需的最小完备集
//   · 车体位姿（map 系 + 代价图系）
//   · 代价图 frame / 分辨率 / 原点 / 尺寸 / 时间戳 / 数据龄期
//   · 两段 TF 的龄期（判断是否用了旧位姿算的）
//   · 出事点（base 系 + 世界系 + 栅格下标 + 该格代价）
//   · 1 m 内最近致命格的距离 + 所在连通块大小
//   · 代价图快照 PGM
//
// 用法见 leg_executor_node.cpp 的 dumpRotationRejection()
#ifndef MANDA_MULTIMODE_NAVIGATION__ROTATION_FORENSICS_HPP_
#define MANDA_MULTIMODE_NAVIGATION__ROTATION_FORENSICS_HPP_

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

namespace manda_multimode
{

struct RotationForensicsInput
{
  // ---- 代价图元信息 ----
  std::string costmap_topic;
  std::string grid_frame;
  double resolution{0.05};
  int width{0};
  int height{0};
  double origin_x{0.0};
  double origin_y{0.0};
  double grid_stamp{0.0};
  double grid_age_sec{0.0};
  // ---- TF 龄期（秒；-1 = 该段查不到）----
  double tf_age_ekf_sec{-1.0};
  double tf_age_loc_sec{-1.0};
  // ---- 位姿 ----
  double pose_map_x{0.0}, pose_map_y{0.0}, pose_map_yaw_deg{0.0};
  double pose_grid_x{0.0}, pose_grid_y{0.0}, pose_grid_yaw_deg{0.0};
  double target_yaw_deg{0.0}, target_yaw_grid_deg{0.0};
  // ---- 扫掠参数与结果 ----
  double sweep_step_deg{3.0};
  double sample_step_m{0.05};
  double footprint_padding{0.01};
  /// 运行时实际参与扫掠的轮廓多边形（已含 padding，按逆时针给出）。
  /// ★ 必须存真实轮廓而不是让重放去"假定一个 0.73x0.50 矩形" ★
  ///   假定错了会出现"重放能转通、真机却拒了"，从而把真实障碍误判成
  ///   图过期。存证的全部意义就是让事后能用同一几何重算。
  std::vector<std::pair<double, double>> footprint;
  std::string reason;
  int worst_cost{0};
  double worst_station{0.0};
  double body_x{0.0}, body_y{0.0};
  double world_x{0.0}, world_y{0.0};
};

struct RotationForensicsOutput
{
  bool written{false};
  std::string json_path;
  std::string pgm_path;
  int worst_cell_x{-1}, worst_cell_y{-1};
  int cost_at_worst_cell{-99};
  double nearest_lethal_m{-1.0};   ///< <0 = 1 m 内无致命格
  int nearest_lethal_x{-1}, nearest_lethal_y{-1};
  int lethal_cluster_cells{0};     ///< 出事点所在致命连通块大小
  std::string error;
};

/// 让文件名可排序且唯一：前缀 + 本地时间 + 毫秒 + 进程内序号。
/// 只靠毫秒不够：旋转执行期每 0.2 s 复检一次，而"开前判一次 + 第一拍复检"
/// 可能落在同一毫秒里，那样第二次会静默覆盖第一次的现场。
inline std::string rotationForensicsStamp()
{
  static std::atomic<unsigned> seq{0};
  const auto now = std::chrono::system_clock::now();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    now.time_since_epoch()).count() % 1000;
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  char buf[40] = {0};
  std::strftime(buf, sizeof(buf), "%Y%m%d-%H%M%S", std::localtime(&t));
  char out[56] = {0};
  std::snprintf(out, sizeof(out), "%s-%03d-%u", buf, static_cast<int>(ms),
    seq.fetch_add(1));
  return std::string(out);
}

/// PGM 灰度映射：致命=0，内切膨胀=60，未知=205，自由/软代价按代价反向缩放。
/// 保持单通道 8 位，numpy/OpenCV 都能直接读，方便离线看图。
inline unsigned char costToGray(int cost)
{
  if (cost < 0) {
    return 205;                      // 未知
  }
  if (cost >= 100) {
    return 0;                        // 致命
  }
  if (cost >= 99) {
    return 60;                       // 内切膨胀
  }
  return static_cast<unsigned char>(254 - cost * 2);
}

/// 从出事点出发找 1 m 内最近的致命格（(=100)），并统计其连通块大小。
/// 连通块大小用来区分"成片真障碍"与"孤立单帧噪点"——这正是现场
/// 15:23 那次拒绝无法判断的那一点。
inline void scanLethalNeighbourhood(
  const std::vector<int8_t> & data, int width, int height,
  double resolution, int gx, int gy, double search_radius_m,
  int & nearest_x, int & nearest_y, double & nearest_m,
  int & cluster_cells)
{
  nearest_x = nearest_y = -1;
  nearest_m = -1.0;
  cluster_cells = 0;
  if (width <= 0 || height <= 0 || resolution <= 0.0) {
    return;
  }
  const auto lethal = [&](int x, int y) {
      const int c = data[static_cast<size_t>(y) * width + x];
      return c >= 100;
    };
  const int rc = static_cast<int>(std::ceil(search_radius_m / resolution));
  for (int dy = -rc; dy <= rc; ++dy) {
    for (int dx = -rc; dx <= rc; ++dx) {
      const int cx = gx + dx, cy = gy + dy;
      if (cx < 0 || cy < 0 || cx >= width || cy >= height || !lethal(cx, cy)) {
        continue;
      }
      const double d = std::hypot(dx * resolution, dy * resolution);
      if (nearest_m < 0.0 || d < nearest_m) {
        nearest_m = d;
        nearest_x = cx;
        nearest_y = cy;
      }
    }
  }
  // 连通块（4 邻域，迭代填表避免递归爆栈）
  if (nearest_x >= 0) {
    const size_t n = static_cast<size_t>(width) * height;
    std::vector<uint8_t> seen(n, 0);
    std::vector<std::pair<int, int>> stack;
    stack.reserve(1024);
    stack.push_back({nearest_x, nearest_y});
    seen[static_cast<size_t>(nearest_y) * width + nearest_x] = 1;
    while (!stack.empty() && cluster_cells < 200000) {
      const auto [cx, cy] = stack.back();
      stack.pop_back();
      ++cluster_cells;
      const int nx[4] = {cx + 1, cx - 1, cx, cx};
      const int ny[4] = {cy, cy, cy + 1, cy - 1};
      for (int k = 0; k < 4; ++k) {
        if (nx[k] < 0 || ny[k] < 0 || nx[k] >= width || ny[k] >= height) {
          continue;
        }
        const size_t idx = static_cast<size_t>(ny[k]) * width + nx[k];
        if (seen[idx] || !lethal(nx[k], ny[k])) {
          continue;
        }
        seen[idx] = 1;
        stack.push_back({nx[k], ny[k]});
      }
    }
  }
}

/// 落盘 JSON + PGM。目录为空则什么都不做（返回 written=false）。
inline RotationForensicsOutput writeRotationForensics(
  const RotationForensicsInput & in,
  const std::vector<int8_t> & costmap_data,
  const std::string & dir,
  const std::string & file_prefix = "rot")
{
  RotationForensicsOutput out;
  if (dir.empty()) {
    return out;
  }
  const size_t expect = static_cast<size_t>(in.width) * in.height;
  if (expect == 0 || costmap_data.size() < expect) {
    out.error = "代价图尺寸不符（data=" + std::to_string(costmap_data.size()) +
      " expect=" + std::to_string(expect) + "）";
    return out;
  }
  try {
    std::filesystem::create_directories(dir);
    const std::string base = dir + "/" + file_prefix + "-" + rotationForensicsStamp();

    // 注意 1e-9：出事点常常正好落在栅格边界上，
    //   1.2/0.05 在浮点下是 23.999999999999996，直接 floor 会算到隔壁一格，
    //   于是把 cost_at_worst_cell 读成邻居的值。加一个远小于分辨率的
    //   epsilon 后稳定落在正确格。
    const int gx = static_cast<int>(
      std::floor((in.world_x - in.origin_x) / in.resolution + 1e-9));
    const int gy = static_cast<int>(
      std::floor((in.world_y - in.origin_y) / in.resolution + 1e-9));
    out.worst_cell_x = gx;
    out.worst_cell_y = gy;
    out.cost_at_worst_cell = (gx >= 0 && gy >= 0 && gx < in.width && gy < in.height)
      ? static_cast<int>(costmap_data[static_cast<size_t>(gy) * in.width + gx])
      : -99;
    scanLethalNeighbourhood(
      costmap_data, in.width, in.height, in.resolution, gx, gy, 1.0,
      out.nearest_lethal_x, out.nearest_lethal_y, out.nearest_lethal_m,
      out.lethal_cluster_cells);

    std::ofstream js(base + ".json");
    if (!js) {
      out.error = "无法写入 " + base + ".json";
      return out;
    }
    js << "{\n";
    js << "  \"source\": \"manda_leg_executor\",\n";
    js << "  \"topic\": \"" << in.costmap_topic << "\",\n";
    js << "  \"grid_frame\": \"" << in.grid_frame << "\",\n";
    js << "  \"grid_resolution\": " << in.resolution << ",\n";
    js << "  \"grid_size\": [" << in.width << ", " << in.height << "],\n";
    js << "  \"grid_origin\": [" << in.origin_x << ", " << in.origin_y << "],\n";
    js << "  \"grid_stamp\": " << in.grid_stamp << ",\n";
    js << "  \"grid_age_sec\": " << in.grid_age_sec << ",\n";
    js << "  \"tf_age_odom_base_sec\": " << in.tf_age_ekf_sec << ",\n";
    js << "  \"tf_age_map_odom_sec\": " << in.tf_age_loc_sec << ",\n";
    js << "  \"pose_map\": {\"x\": " << in.pose_map_x << ", \"y\": " << in.pose_map_y
       << ", \"yaw_deg\": " << in.pose_map_yaw_deg << "},\n";
    js << "  \"pose_grid\": {\"x\": " << in.pose_grid_x << ", \"y\": " << in.pose_grid_y
       << ", \"yaw_deg\": " << in.pose_grid_yaw_deg << "},\n";
    js << "  \"target_yaw_deg\": " << in.target_yaw_deg << ",\n";
    js << "  \"target_yaw_grid_deg\": " << in.target_yaw_grid_deg << ",\n";
    js << "  \"sweep_step_deg\": " << in.sweep_step_deg << ",\n";
    js << "  \"sample_step_m\": " << in.sample_step_m << ",\n";
    js << "  \"footprint_padding\": " << in.footprint_padding << ",\n";
    js << "  \"footprint\": [";
    for (size_t i = 0; i < in.footprint.size(); ++i) {
      js << (i ? ", " : "") << "[" << in.footprint[i].first << ", "
         << in.footprint[i].second << "]";
    }
    js << "],\n";
    js << "  \"reason\": \"" << in.reason << "\",\n";
    js << "  \"worst_cost\": " << in.worst_cost << ",\n";
    js << "  \"worst_station_deg\": " << in.worst_station << ",\n";
    js << "  \"worst_body_point\": [" << in.body_x << ", " << in.body_y << "],\n";
    js << "  \"worst_world_point\": [" << in.world_x << ", " << in.world_y << "],\n";
    js << "  \"worst_cell\": [" << gx << ", " << gy << "],\n";
    js << "  \"cost_at_worst_cell\": " << out.cost_at_worst_cell << ",\n";
    js << "  \"nearest_lethal_dist_m\": " << out.nearest_lethal_m << ",\n";
    js << "  \"nearest_lethal_cell\": [" << out.nearest_lethal_x << ", "
       << out.nearest_lethal_y << "],\n";
    js << "  \"lethal_cluster_cells\": " << out.lethal_cluster_cells << ",\n";
    js << "  \"note\": \"结论必须由离线重放得出，不能凭一行 reason 判定"
          "'挪 10 cm 就能过'\"\n";
    js << "}\n";
    js.close();
    out.json_path = base + ".json";

    std::ofstream pgm(base + "_costmap.pgm", std::ios::binary);
    if (!pgm) {
      out.error = "无法写入 " + base + "_costmap.pgm";
      return out;
    }
    pgm << "P5\n" << in.width << " " << in.height << "\n255\n";
    for (size_t i = 0; i < expect; ++i) {
      pgm.put(static_cast<char>(costToGray(static_cast<int>(costmap_data[i]))));
    }
    pgm.close();
    out.pgm_path = base + "_costmap.pgm";
    out.written = true;
  } catch (const std::exception & e) {
    out.error = e.what();
  }
  return out;
}

}  // namespace manda_multimode

#endif  // MANDA_MULTIMODE_NAVIGATION__ROTATION_FORENSICS_HPP_

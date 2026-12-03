// 单元测试：旋转被拒的现场取证（rotation_forensics.hpp）
// ------------------------------------------------------------
// 为什么必须测这一层
//   存证本身不改变机器行为，最容易"写完就算"。但它决定了事后能不能
//   判定"当时到底是真障碍、还是图过期、还是只差几厘米"——判错就会
//   让现场白折腾（换位置/重定位/硬挪）。
//   所以这里直接用**生产代码**（同一个头文件）生成存证文件，再逐项核对：
//     · JSON 里每个字段是否真的是当时的输入（不能张冠李戴）
//     · PGM 的尺寸/编码是否正确（离线重放全靠它）
//     · 出事点栅格下标、该格代价、最近致命格距离、连通块大小
//     · 出错时（尺寸不符/目录为空）必须明确失败，不能静默写坏文件
#include "manda_multimode_navigation/rotation_forensics.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <unistd.h>

static int g_fail = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_fail;
  }
}

static std::string slurp(const std::string & p)
{
  std::ifstream f(p, std::ios::binary);
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

static bool has(const std::string & hay, const std::string & needle)
{
  return hay.find(needle) != std::string::npos;
}

int main()
{
  using namespace manda_multimode;

  const int W = 100, H = 80;
  const double RES = 0.05;
  const double OX = 2.0, OY = 3.0;

  auto make_grid = [&](bool with_wall) {
      std::vector<int8_t> d(static_cast<size_t>(W) * H, 0);
      if (with_wall) {
        // 在 (4.00,4.50) 附近竖一堵 5x10 格的墙（0.25 m x 0.50 m）
        for (int gy = 28; gy < 38; ++gy) {
          for (int gx = 40; gx < 45; ++gx) {
            d[static_cast<size_t>(gy) * W + gx] = 100;
          }
        }
        // 墙体左上角再放一个孤立致命格，验证"最近格"取的是真的最近那个
        d[static_cast<size_t>(60) * W + 90] = 100;
      }
      return d;
    };

  auto make_input = [&](const std::vector<int8_t> & data) {
      (void)data;
      RotationForensicsInput in;
      in.costmap_topic = "/local_costmap/costmap";
      in.grid_frame = "odom_combined";
      in.resolution = RES;
      in.width = W;
      in.height = H;
      in.origin_x = OX;
      in.origin_y = OY;
      in.grid_stamp = 1793261875.25;
      in.grid_age_sec = 0.42;
      in.tf_age_ekf_sec = 0.018;
      in.tf_age_loc_sec = -0.91;
      in.pose_map_x = 3.10;
      in.pose_map_y = 4.20;
      in.pose_map_yaw_deg = 12.5;
      in.pose_grid_x = 3.10;
      in.pose_grid_y = 4.20;
      in.pose_grid_yaw_deg = 12.5;
      in.target_yaw_deg = 102.5;
      in.target_yaw_grid_deg = 102.5;
      in.sweep_step_deg = 3.0;
      in.footprint_padding = 0.01;
      in.reason = "旋转扫掠不通过: 站 67.654 车身点(-0.373,0.256)"
        "@世界(4.646,6.945) 压到物理阻挡 cost=100";
      in.worst_cost = 100;
      in.worst_station = 67.654;
      in.body_x = -0.373;
      in.body_y = 0.256;
      // (4.20, 4.42) → 栅格 (44, 28)，正好落在墙的最左一列
      in.world_x = 4.20;
      in.world_y = 4.42;
      return in;
    };

  const std::string dir =
    std::string("/tmp/manda_rot_test_") + std::to_string(::getpid());

  // ---------------- 1. 正常路径 ----------------
  std::printf("== 1. 正常存证 ==\n");
  {
    const auto data = make_grid(true);
    const auto in = make_input(data);
    const auto out = writeRotationForensics(in, data, dir, "rot");
    check(out.written, "写盘成功");
    check(!out.json_path.empty() && has(out.json_path, "/rot-"), "JSON 路径带 rot- 前缀");
    check(has(out.pgm_path, "_costmap.pgm"), "PGM 路径后缀正确");

    // 出事点栅格：x=(4.20-2.0)/0.05=44, y=(4.42-3.0)/0.05=28
    check(out.worst_cell_x == 44 && out.worst_cell_y == 28,
      "出事点栅格 = (44,28)，实际 (" + std::to_string(out.worst_cell_x) + "," +
      std::to_string(out.worst_cell_y) + ")");
    check(out.cost_at_worst_cell == 100, "该格代价 = 100");

    // 最近致命格：同格即为 0 m
    check(out.nearest_lethal_m >= 0.0 && out.nearest_lethal_m < 1e-9,
      "最近致命格距离 = 0（出事点本身就在墙上）");
    check(out.lethal_cluster_cells == 50,
      "连通块 = 50 格（5x10 的墙），实际 " + std::to_string(out.lethal_cluster_cells));

    const std::string js = slurp(out.json_path);
    check(!js.empty(), "JSON 非空");
    for (const char * k : {
        "\"source\": \"manda_leg_executor\"",
        "\"grid_frame\": \"odom_combined\"",
        "\"grid_resolution\": 0.05",
        "\"grid_size\": [100, 80]",
        "\"grid_origin\": [2, 3]",
        "\"grid_age_sec\": 0.42",
        "\"tf_age_odom_base_sec\": 0.018",
        "\"tf_age_map_odom_sec\": -0.91",
        "\"worst_cell\": [44, 28]",
        "\"cost_at_worst_cell\": 100",
        "\"lethal_cluster_cells\": 50",
        "\"footprint_padding\": 0.01",
        "\"sweep_step_deg\": 3",
      })
    {
      check(has(js, k), std::string("JSON 含 ") + k);
    }
    check(has(js, "\"target_yaw_deg\": 102.5") && has(js, "\"yaw_deg\": 12.5"),
      "位姿/目标角度写的是**度**而不是弧度（否则离线重放会整圈错位）");
    check(has(js, "离线重放") || has(js, "note"), "带结论提示字段（防误判）");

    // ---------------- 2. PGM ----------------
    std::printf("== 2. PGM 快照 ==\n");
    const std::string pgm = slurp(out.pgm_path);
    // 头 = "P5\n" + "100 80\n" + "255\n" = 14 字节
    check(pgm.size() == static_cast<size_t>(W * H) + 14,
      "PGM = 头 14 字节 + 像素，实际 " + std::to_string(pgm.size()));
    check(pgm.compare(0, 11, "P5\n100 80\n2") == 0, "PGM 头正确 P5/100x80/255");
    const size_t hdr = pgm.find("255\n") + 4;
    check(hdr > 3, "找到像素起始位置");
    if (hdr <= pgm.size()) {
      auto px = [&](int gx, int gy) {
          return static_cast<unsigned char>(
            pgm[hdr + static_cast<size_t>(gy) * W + gx]);
        };
      check(px(42, 30) == 0, "墙内像素 = 0（致命）");
      check(px(10, 10) == 254, "自由像素 = 254");
    }

    // ---------------- 3. 孤立致命格不算成片 ----------------
    std::printf("== 3. 连通块区分成片与孤立 ==\n");
    RotationForensicsInput in2 = in;
    in2.world_x = OX + (90 + 0.5) * RES;   // 指向 (60,90) 那个孤立格
    in2.world_y = OY + (60 + 0.5) * RES;
    const auto out2 = writeRotationForensics(in2, data, dir, "rot");
    check(out2.written, "第二次写盘成功");
    check(out2.lethal_cluster_cells == 1,
      "孤立格连通块 = 1 格（用于识别单帧噪点），实际 " +
      std::to_string(out2.lethal_cluster_cells));
    // 文件名不能撞（同秒内两次写入必须各自独立）
    check(out2.json_path != out.json_path, "同秒内两次存证文件名不同（带毫秒）");
  }

  // ---------------- 4. 无墙：最近致命格应 > 0 ----------------
  std::printf("== 4. 无致命格的情形 ==\n");
  {
    const auto data = make_grid(false);
    auto in = make_input(data);
    const auto out = writeRotationForensics(in, data, dir, "rot");
    check(out.written, "写盘成功");
    check(out.nearest_lethal_m < 0.0, "无致命格时 nearest_lethal < 0（不是 0）");
    check(out.lethal_cluster_cells == 0, "连通块 = 0");
    check(out.nearest_lethal_x == -1 && out.nearest_lethal_y == -1, "坐标置 -1");
  }

  // ---------------- 5. 失败必须显式 ----------------
  std::printf("== 5. 失败要显式，不能静默写坏文件 ==\n");
  {
    const auto data = make_grid(true);
    const auto in = make_input(data);
    const auto empty_dir = writeRotationForensics(in, data, "", "rot");
    check(!empty_dir.written && empty_dir.json_path.empty(),
      "目录为空 ⇒ 不写，也不报错（默认关闭）");

    std::vector<int8_t> too_small(10, 0);
    const auto bad = writeRotationForensics(in, too_small, dir, "rot");
    check(!bad.written, "代价图尺寸不符 ⇒ 拒绝写入");
    check(has(bad.error, "尺寸不符"), "错误信息说明了原因");
  }

  // ---------------- 6. 真·阻挡往返：几何必须能被重放复现 ----------------
  // 这一段的意义：存证若与运行时的几何不一致，离线重放就会出现
  // "重放能转通、真机却拒了"，从而把真障碍误判成图过期。
  // 这里造一个真实阻挡（墙离车心 0.30 m < 车体角点外接圆 0.462 m），
  // 断言 JSON 里的 footprint 就是参与扫掠的那个轮廓。
  std::printf("== 6. 真实阻挡 + 轮廓往返 ==\n");
  {
    std::vector<int8_t> data(static_cast<size_t>(W) * H, 0);
    // 墙：x∈[3.40,3.55], y∈[3.90,4.50]
    for (int gx = 28; gx < 31; ++gx) {
      for (int gy = 18; gy < 30; ++gy) {
        data[static_cast<size_t>(gy) * W + gx] = 100;
      }
    }
    RotationForensicsInput in = make_input(data);
    in.footprint = {{-0.375, -0.26}, {0.375, -0.26}, {0.375, 0.26}, {-0.375, 0.26}};
    in.reason = "旋转扫掠不通过: 真实阻挡（合成）";
    in.world_x = 3.40;
    in.world_y = 4.20;
    // 墙离车心 0.30 m，而 yaw=12.5° 时车体在该方向的伸出已 >0.40 m
    // ⇒ 第 0 站就撞，受阻角度 = 起始角。离线重放应复现同一个角度。
    in.worst_station = 12.5;
    const auto out = writeRotationForensics(in, data, dir, "rotblock");
    check(out.written, "写盘成功");
    check(out.worst_cell_x == 28 && out.worst_cell_y == 24,
      "出事点栅格 = (28,24)");
    check(out.lethal_cluster_cells == 36,
      "墙体连通块 = 36 格，实际 " + std::to_string(out.lethal_cluster_cells));
    const std::string js = slurp(out.json_path);
    check(has(js, "\"footprint\": [[-0.375, -0.26], [0.375, -0.26], "
      "[0.375, 0.26], [-0.375, 0.26]]"),
      "JSON 带完整轮廓（重放才能用同一几何）");
    check(has(js, "\"sample_step_m\": 0.05"), "JSON 带采样步长");
  }

  if (g_fail == 0) {
    std::printf("\n全部通过（数据在 %s）\n", dir.c_str());
    return 0;
  }
  std::printf("\n%d 项失败\n", g_fail);
  return 1;
}

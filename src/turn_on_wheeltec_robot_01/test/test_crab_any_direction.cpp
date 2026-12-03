// 离线测试：任意方向平移（含斜移）的 Vx/Vy 语义
// ============================================================
// 现场要求（2026-10-28）：
//   "四个轮子不必固定转到 90°。平移时四轮滚动方向保持平行，
//    车身朝向保持不变：向前约 0°、斜向 30°/45°/70°、纯侧向约 90°。
//    方向应根据目标在车体系中的位置自动计算，不能写死。"
//
// 因此本测试**只断言方向语义**，不重复扫掠/定位逻辑：
//   ① 任意 (Vx, Vy) 下发后，桥不会把它改写成 90° 或任何固定方向；
//   ② 合速度限幅是**等比**的 ⇒ 方向不变（不能只砍一个分量）；
//   ③ 单轴限幅在正常配置下不应触发（max_speed <= max_vx/max_vy）；
//   ④ 所需轮角 = 等效到 ±90° 的带符号方向，0/30/45/70/84/90 都要对；
//   ⑤ 方向锥判定用**实际方向**，limit=90° 时全向可达；
//   ⑥ crab_to_pose 的比例式指令 (ex/rem*v, ey/rem*v) 方向精度足够。
#include "turn_on_wheeltec_robot_01/motion_policy.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace manda_policy;

static int g_failures = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_failures;
  }
}

static bool near(double a, double b, double eps = 1e-6)
{
  return std::abs(a - b) <= eps;
}

// 方向（度，车体系）
static double dirDeg(double vx, double vy)
{
  return std::atan2(vy, vx) * 180.0 / M_PI;
}

// 与 crab_to_pose_node.cpp doRun() 完全一致的指令合成：
//   vx = (ex_b / rem) * v ;  vy = (ey_b / rem) * v
static void cmdFromBodyError(double ex, double ey, double v, double & vx, double & vy)
{
  const double rem = std::hypot(ex, ey);
  vx = (rem > 1e-6) ? (ex / rem) * v : 0.0;
  vy = (rem > 1e-6) ? (ey / rem) * v : 0.0;
}

int main()
{
  CrabLimits lim;   // 与 manda_param.yaml 正式值一致
  lim.max_speed = 0.05;
  lim.max_vx = 0.10;
  lim.max_vy = 0.08;
  lim.min_moving_speed = 0.005;
  lim.allow_reverse_vx = false;
  lim.max_dir_deg = 90.0;   // 标定后（或允许未验证时）的有效值

  std::printf("== 1. 任意方向原样下发（不被改写成 90°）==\n");
  {
    const std::vector<double> dirs = {0.0, 15.0, 30.0, 45.0, 60.0, 70.0,
      71.6, 84.0, 89.0, 90.0};
    for (double d : dirs) {
      const double v = 0.04;
      const double vx = v * std::cos(d * M_PI / 180.0);
      const double vy = v * std::sin(d * M_PI / 180.0);
      const auto s = shapeCrabCommand(vx, vy, lim);
      const bool ok = !s.stopped && !s.blocked_direction && !s.blocked_reverse &&
        near(dirDeg(s.vx, s.vy), d, 1e-6) &&
        near(std::hypot(s.vx, s.vy), v, 1e-9);
      check(ok, "方向 " + std::to_string(static_cast<int>(d * 10) / 10.0) +
        "° 原样通过，输出方向 " +
        std::to_string(dirDeg(s.vx, s.vy)));
    }
  }

  std::printf("== 2. 合速度限幅等比 ⇒ 方向不变 ==\n");
  {
    // 给一个超速的斜移指令，必须整体缩放而不是只砍某个分量
    const double d = 45.0;
    const double v = 0.20;      // 超过 max_speed=0.05
    const double vx = v * std::cos(d * M_PI / 180.0);
    const double vy = v * std::sin(d * M_PI / 180.0);
    const auto s = shapeCrabCommand(vx, vy, lim);
    check(s.clamped_speed, "标记为已限幅");
    check(near(dirDeg(s.vx, s.vy), d, 1e-6),
      "限幅后方向仍为 45°（实际 " + std::to_string(dirDeg(s.vx, s.vy)) + "°）");
    check(near(std::hypot(s.vx, s.vy), lim.max_speed, 1e-9),
      "合速度被限到 max_speed");
  }

  std::printf("== 3. 正式配置下 -90°~+90° 全向不失真 ==\n");
  {
    // 真正的不变量（不是"输出必须与输入逐位相等"，浮点 hypot 会有 1e-17 抖动）：
    //   ① 方向必须保持；
    //   ② 单轴不得超过上限；
    //   ③ 合速度不得超过 max_speed。
    // 只测 -90°~+90°：Vx<0 的方向在 crab_allow_reverse_vx=false 下
    // 按设计被整条拒绝，不能要求它"通过"（第 5 组单独断言该行为）。
    bool dir_ok = true, axis_ok = true, speed_ok = true;
    double worst_dir_err = 0.0;
    for (int i = -90; i <= 90; ++i) {
      const double d = i * M_PI / 180.0;
      const double vx = lim.max_speed * std::cos(d);
      const double vy = lim.max_speed * std::sin(d);
      const auto s = shapeCrabCommand(vx, vy, lim);

      if (s.stopped) {
        std::printf("    意外停车: φ=%d°\n", i);
        dir_ok = false;
        continue;
      }
      const double err = std::abs(dirDeg(s.vx, s.vy) - i);
      worst_dir_err = std::max(worst_dir_err, err);
      if (err > 1e-6) {
        dir_ok = false;
      }
      if (std::abs(s.vx) > lim.max_vx + 1e-12 ||
        std::abs(s.vy) > lim.max_vy + 1e-12)
      {
        axis_ok = false;
        std::printf("    单轴超限: φ=%d° vx=%.6f vy=%.6f\n", i, s.vx, s.vy);
      }
      if (std::hypot(s.vx, s.vy) > lim.max_speed + 1e-12) {
        speed_ok = false;
      }
    }
    check(dir_ok, "-90°~+90° 方向零失真（最大偏差 " +
      std::to_string(worst_dir_err) + "°）");
    check(axis_ok, "单轴均不超 max_vx / max_vy");
    check(speed_ok, "合速度均不超 max_speed");
  }

  std::printf("== 4. 所需轮角：等效到 ±90° 的带符号方向 ==\n");
  {
    struct Case {double phi, expect;};
    const std::vector<Case> cases = {
      {0.0, 0.0},      // 直行
      {30.0, 30.0},    // 斜移
      {45.0, 45.0},
      {70.0, 70.0},
      {84.0, 84.0},    // 现场 position_3→4 的实际需求
      {90.0, 90.0},    // 纯侧向
      {-45.0, -45.0},  // 另一侧斜移
      {-84.0, -84.0},
      {-90.0, -90.0},
      // 超过 90° 时靠后退实现，等效轮角折回 ±90°
      {100.0, -80.0},
      {-100.0, 80.0},
      {150.0, -30.0},
      {180.0, 0.0},
    };
    for (const auto & c : cases) {
      const double got = manda_motion::crabWheelAngleDeg(c.phi);
      check(near(got, c.expect, 1e-9),
        "φ=" + std::to_string(c.phi) + "° ⇒ 轮角 " +
        std::to_string(got) + "°（期望 " + std::to_string(c.expect) + "°）");
    }
  }

  std::printf("== 5. 方向锥判定用实际方向（limit=90° 时全向可达）==\n");
  {
    bool all_ok = true;
    for (int i = -90; i <= 90; ++i) {
      if (!manda_motion::crabDirAllowed(i, 90.0, false)) {
        all_ok = false;
        std::printf("    反例: φ=%d° 被判不可达\n", i);
      }
    }
    check(all_ok, "-90°~+90° 全部正向可达（Vx>=0 即可，不需要倒着走）");

    // 恰好 90.5° 在 allow_reverse=false 时不可达（需要 Vx<0）
    check(!manda_motion::crabDirAllowed(90.5, 90.0, false),
      "φ=90.5° 需要 Vx<0，未开放反向时拒绝");
    check(manda_motion::crabDirAllowed(90.5, 90.0, true),
      "开放反向时 φ=90.5° 可达");

    // 轮角能力受限时的边界（标定值只会缩小可用范围，不会扩大）
    check(manda_motion::crabDirAllowed(30.0, 45.0, false), "limit=45° 时 30° 可达");
    check(!manda_motion::crabDirAllowed(60.0, 45.0, false), "limit=45° 时 60° 拒绝");
    check(manda_motion::crabDirAllowed(84.0, 85.0, false),
      "limit=85° 时 84° 可达（标定到 85 就够本段）");
    check(!manda_motion::crabDirAllowed(84.0, 80.0, false),
      "limit=80° 时 84° 拒绝（能力不足必须如实拒绝）");
  }

  std::printf("== 6. 比例式指令的方向精度（含极小 Vx 的接近 90° 情形）==\n");
  {
    struct Case {double ex, ey;};
    const std::vector<Case> cases = {
      {0.600, 0.000},    // 0°：正前
      {0.520, 0.300},    // 30°
      {0.424, 0.424},    // 45°
      {0.205, 0.564},    // 70°
      {0.075, 0.711},    // 84.0°（position_3→4）
      {0.000, 0.700},    // 90°：纯侧移
      {0.200, 0.600},    // 71.6°（用户举的例子）
    };
    for (const auto & c : cases) {
      double vx = 0.0, vy = 0.0;
      cmdFromBodyError(c.ex, c.ey, lim.max_speed, vx, vy);
      const double want = dirDeg(c.ex, c.ey);
      const double got = dirDeg(vx, vy);
      check(near(got, want, 1e-9),
        "车体系 (" + std::to_string(c.ex) + "," + std::to_string(c.ey) +
        ") ⇒ 指令方向 " + std::to_string(got) + "°（期望 " +
        std::to_string(want) + "°）");

      // 合速度必须等于给定速度（方向正确的前提下）
      check(near(std::hypot(vx, vy), lim.max_speed, 1e-9),
        "  合速度 = max_speed");

      // 桥整形后方向不变
      const auto s = shapeCrabCommand(vx, vy, lim);
      check(!s.stopped && near(dirDeg(s.vx, s.vy), want, 1e-9),
        "  桥整形后方向不变");
    }
  }

  std::printf("== 7. 方向 = 0° 的纯前进也走同一路径（不特殊化）==\n");
  {
    // 近距离模块的 B 分支在 |Δyaw|<=3° 时会下发近似纯前/后分量；
    // 这里确认它不会被误判为「非法方向」或「被截断」
    double vx = 0.0, vy = 0.0;
    cmdFromBodyError(0.700, 0.004, lim.max_speed, vx, vy);
    const auto s = shapeCrabCommand(vx, vy, lim);
    check(!s.stopped && !s.blocked_direction,
      "近乎纯前进（φ≈0.3°）正常运行");
    check(near(dirDeg(s.vx, s.vy), dirDeg(0.700, 0.004), 1e-9), "方向保持");
  }

  std::printf("== 8. 极小合速度判停车（不用 |Vx| 判）==\n");
  {
    // 纯侧移时 Vx=0，绝不能被当成"没在走"
    const auto s = shapeCrabCommand(0.0, 0.03, lim);
    check(!s.stopped, "纯侧移 (Vx=0, Vy=0.03) 不判停车");

    const auto s2 = shapeCrabCommand(0.0, 0.001, lim);
    check(s2.stopped, "合速度 0.001 < min_moving_speed ⇒ 判停车");

    const auto s3 = shapeCrabCommand(1e-4, 1e-4, lim);
    check(s3.stopped, "极小斜移也判停车（不依赖单轴）");
  }

  std::printf("== 9. 能力为 0 时必须全向拒绝（当前正式配置）==\n");
  {
    CrabLimits zero = lim;
    zero.max_dir_deg = 0.0;
    bool all_blocked = true;
    for (int i = 0; i <= 90; ++i) {
      const double d = i * M_PI / 180.0;
      const auto s = shapeCrabCommand(
        lim.max_speed * std::cos(d), lim.max_speed * std::sin(d), zero);
      if (!s.stopped || !s.blocked_direction) {
        all_blocked = false;
        std::printf("    反例: φ=%d° 未被拒绝\n", i);
      }
    }
    check(all_blocked,
      "有效轮角=0 时 0~90° 全部被整条拒绝（车不会动，符合未标定保护）");
  }

  std::printf("== 10. 0x02 起步门控（真机缺陷回归）==\n");
  {
    // 2026-10-28 实测：桥只发零速 ⇒ 零向量无边向 ⇒ 0x102 恒 0
    //   ⇒ wheels_verified 永假 ⇒ 永远起不了步。
    // 正确语义：三态任一成立即可驱动。
    check(!manda_policy::crabMayDrive(false, true, false),
      "未验证 + 要求验证 + 不允许未验证 ⇒ 只发零速（默认安全）");
    check(manda_policy::crabMayDrive(true, true, false),
      "已验证 ⇒ 允许驱动（正常路径）");
    check(manda_policy::crabMayDrive(false, false, false),
      "不要求轮角验证 ⇒ 允许驱动");
    check(manda_policy::crabMayDrive(false, true, true),
      "允许未验证起步 ⇒ 允许驱动（受限标定路径）");
    check(manda_policy::crabMayDrive(true, false, false),
      "已验证且不要求 ⇒ 允许驱动");
  }

  std::printf("\n== 11. 方向吸附：能力锥边界上的噪声不许把整段判死 ==\n");
  {
    // 实车复现：目标为纯 90° 正侧移，车体前向分量只有零点几毫米，
    // TF 噪声使其变号，方向算成 +90.3°。90.3° 需要 Vx<0，
    // allow_reverse_vx=false 时整条向量曾被拒 ⇒ 一段正确的纯侧移不可行。
    CrabLimits l2 = lim;
    l2.dir_snap_tol_deg = 1.5;
    {
      // 90.3°（越界 0.3°，属于噪声）
      const double d = 90.3;
      const double v = 0.04;
      const double vx = v * std::cos(d * M_PI / 180.0);
      const double vy = v * std::sin(d * M_PI / 180.0);
      const auto s = shapeCrabCommand(vx, vy, l2);
      check(!s.stopped && !s.blocked_direction,
        "90.3° 越界 0.3° ⇒ 吸附后可执行（不再整条拒绝）");
      check(s.dir_snapped, "90.3° 标记为已吸附");
      check(near(std::abs(dirDeg(s.vx, s.vy)), 90.0, 1e-6),
        "90.3° 吸附后方向 = 90.0°（在锥内），实际 " +
        std::to_string(dirDeg(s.vx, s.vy)));
      check(s.vx >= -1e-12, "吸附后 Vx 不为负（不会触发反向门）");
      check(near(std::hypot(s.vx, s.vy), v, 1e-9),
        "吸附保持合速度不变");
    }
    {
      // -90.2°，对称方向
      const double v = 0.04;
      const double vx = v * std::cos(-90.2 * M_PI / 180.0);
      const double vy = v * std::sin(-90.2 * M_PI / 180.0);
      const auto s = shapeCrabCommand(vx, vy, l2);
      check(!s.stopped && near(dirDeg(s.vx, s.vy), -90.0, 1e-6),
        "-90.2° 吸附到 -90.0°");
    }
    {
      // 越界太多 ⇒ 仍然拒绝，绝不把 100° 偷偷做成 90°
      const double v = 0.04;
      const double vx = v * std::cos(100.0 * M_PI / 180.0);
      const double vy = v * std::sin(100.0 * M_PI / 180.0);
      const auto s = shapeCrabCommand(vx, vy, l2);
      check(s.stopped && (s.blocked_direction || s.blocked_reverse),
        "100° 越界 10° ⇒ 仍整条拒绝（不静默改方向）");
    }
    {
      // 吸附容差 = 0 时等同于关闭
      CrabLimits l3 = lim;
      l3.dir_snap_tol_deg = 0.0;
      const double v = 0.04;
      const double vx = v * std::cos(90.3 * M_PI / 180.0);
      const double vy = v * std::sin(90.3 * M_PI / 180.0);
      const auto s = shapeCrabCommand(vx, vy, l3);
      check(s.stopped && (s.blocked_direction || s.blocked_reverse),
        "dir_snap_tol_deg=0 ⇒ 关闭吸附，90.3° 仍被拒");
    }
    {
      // 锥内的方向不该被标记为吸附
      const auto s = shapeCrabCommand(0.0, 0.04, l2);
      check(!s.dir_snapped && near(dirDeg(s.vx, s.vy), 90.0, 1e-6),
        "正 90.0° 不触发吸附");
    }
    {
      // 能力锥更窄时的吸附（limit=30°，请求 31°）
      CrabLimits l4 = lim;
      l4.max_dir_deg = 30.0;
      const double v = 0.04;
      const double vx = v * std::cos(31.0 * M_PI / 180.0);
      const double vy = v * std::sin(31.0 * M_PI / 180.0);
      const auto s = shapeCrabCommand(vx, vy, l4);
      check(!s.stopped && near(dirDeg(s.vx, s.vy), 30.0, 1e-6),
        "锥 30° 时 31° 吸附到 30°（通用，不绑定 90°）");
    }
    {
      // 纯函数层：吸附后方向必须仍在允许集合内
      double vx = 0.04 * std::cos(90.3 * M_PI / 180.0);
      double vy = 0.04 * std::sin(90.3 * M_PI / 180.0);
      const bool snapped = manda_motion::crabSnapDirToCone(vx, vy, 90.0, false, 1.5);
      check(snapped &&
        manda_motion::crabDirAllowed(dirDeg(vx, vy), 90.0, false),
        "吸附结果必须落在 crabDirAllowed 允许集合内");
    }
    {
      // 最近允许方向的选取
      check(near(manda_motion::crabNearestAllowedDirDeg(90.3, 90.0, false), 90.0),
        "最近允许方向：90.3° ⇒ 90°");
      check(near(manda_motion::crabNearestAllowedDirDeg(-95.0, 90.0, false), -90.0),
        "最近允许方向：-95° ⇒ -90°");
      check(near(manda_motion::crabNearestAllowedDirDeg(45.0, 90.0, false), 45.0),
        "已在锥内时原样返回");
    }
  }

  if (g_failures == 0) {
    std::printf("\n全部通过\n");
    return 0;
  }
  std::printf("\n失败 %d 项\n", g_failures);
  return 1;
}

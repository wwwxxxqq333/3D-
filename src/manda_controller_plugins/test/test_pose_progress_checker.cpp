// PoseProgressChecker 的判定逻辑测试
// ------------------------------------------------------------
// 这一层必须测，因为它是"Humble 里根本不存在、我们自己移植"的插件：
// 判松了 ⇒ 原地左右抖被当成有进展，卡死也发现不了；
// 判紧了 ⇒ 正常旋转仍被判无进展（正是当前现场的故障）。
#include "manda_controller_plugins/pose_progress_checker.hpp"

#include <cmath>
#include <cstdio>
#include <string>

static int g_fail = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_fail;
  }
}

/// 直接测纯逻辑（protected 成员用一个很小的子类暴露）
class Probe : public manda_controller_plugins::PoseProgressChecker
{
public:
  bool call(
    double dx, double dy, double dyaw_abs,
    double R, double A, double net_yaw, double eps) const
  {
    return progressed(dx, dy, dyaw_abs, R, A, net_yaw, eps);
  }
};

int main()
{
  Probe p;
  const double R = 0.10;    // required_movement_radius
  const double A = 0.10;     // required_movement_angle
  const double EPS = 0.03;   // net_yaw_epsilon

  std::printf("== 1. 平移有进展 ==");
  std::printf("\n");
  check(p.call(0.15, 0.0, 0.0, R, A, 0.0, EPS), "平移 0.15 m > 0.10 ⇒ 有进展");
  check(!p.call(0.05, 0.05, 0.0, R, A, 0.0, EPS),
    "平移 0.071 m ≈ 0.07 < 0.10 且无转动 ⇒ 无进展");
  check(p.call(0.08, 0.08, 0.0, R, A, 0.0, EPS),
    "平移 0.113 m > 0.10 ⇒ 有进展（看的是合位移）");

  std::printf("== 2. ★纯旋转必须算进展（这是本次修复的核心）==\n");
  check(p.call(0.0, 0.0, 0.20, R, A, 0.20, EPS),
    "原地转 0.20 rad > 0.10、净转角一致 ⇒ 有进展");
  check(p.call(0.0, 0.0, 0.10 + 1e-6, R, A, 0.10 + 1e-6, EPS),
    "刚好超过角度阈值 ⇒ 有进展（边界严格大于）");
  check(!p.call(0.0, 0.0, 0.05, R, A, 0.05, EPS),
    "只转 0.05 rad、无位移 ⇒ 还不够，无进展");

  std::printf("== 3. 来回摆动不能算进展 ==");
  std::printf("\n");
  // 累计转角很大，但净转角≈0 ⇒ 是在原地抖
  check(!p.call(0.0, 0.0, 1.20, R, A, 0.001, EPS),
    "累计转 1.20 rad 但净转角 0.001 ⇒ 判为来回摆动，不算进展");
  check(!p.call(0.0, 0.0, 0.50, R, A, 0.029, EPS),
    "净转角 0.029 < eps 0.03 ⇒ 仍判摆动");
  // 但只要有位移，就不按摆动处理（边走边修正是正常的）
  check(p.call(0.15, 0.0, 1.20, R, A, 0.001, EPS),
    "有 0.15 m 位移时不受净转角约束 ⇒ 有进展");

  std::printf("== 4. 净转角够大时转动依然成立 ==\n");
  check(p.call(0.0, 0.0, 0.30, R, A, 0.25, EPS),
    "累计 0.30、净 0.25 > eps ⇒ 真在转，有进展");
  check(p.call(0.0, 0.0, 0.30, R, A, -0.25, EPS),
    "反向同理（用绝对值/带符号比较，不受方向影响）");

  std::printf("== 5. 阈值边界（严格大于，与官方实现一致）==\n");
  check(!p.call(0.10, 0.0, 0.0, R, A, 0.0, EPS),
    "位移恰为 0.10 ⇒ 不算进展");
  check(!p.call(0.0, 0.0, 0.10, R, A, 0.10, EPS),
    "转角恰为 0.10 ⇒ 不算进展");

  if (g_fail == 0) {
    std::printf("\n全部 PoseProgressChecker 判定测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败\n", g_fail);
  return 1;
}

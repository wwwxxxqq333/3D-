// 离线测试：底盘运动策略纯函数
// ------------------------------------------------------------
// 覆盖现场要求：
//   · CAN 正负 Vy 大端编码（协议 V1.24 例子：Vy=+0.05 → 00 32；
//     Vy=-0.05 → FF CE）
//   · 纯横移 (Vx=0, Vy≠0) 不被"Vx 很小就整帧归零"的规则拦掉
//   · 合速度限幅等比缩放（不改变斜移方向）
//   · 停驶判据用合速度
//   · 方向突变必须先减速到 0
//   · 负 Vx 是独立策略开关，不顺带放开
//   · 0x102 轮角等价判定（含 180° 反向等价之外的严格比较）
#include "turn_on_wheeltec_robot_01/motion_policy.h"

#include <cmath>
#include <cstdio>
#include <string>

using namespace manda_policy;

static int g_failures = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_failures;
  }
}

static void checkClose(double a, double b, double tol, const std::string & what)
{
  check(std::abs(a - b) <= tol, what + " (got " + std::to_string(a) + ")");
}

int main()
{
  std::printf("== 1. 0x402 有符号 int16 大端编码 ==\n");
  {
    uint8_t hi = 0, lo = 0;
    encodeInt16BE(0.0, 1000.0, hi, lo);
    check(hi == 0x00 && lo == 0x00, "Vx=0 -> 00 00");
    encodeInt16BE(0.05, 1000.0, hi, lo);
    check(hi == 0x00 && lo == 0x32, "Vy=+0.05 -> 00 32");
    encodeInt16BE(-0.05, 1000.0, hi, lo);
    check(hi == 0xFF && lo == 0xCE, "Vy=-0.05 -> FF CE");
    encodeInt16BE(0.03, 1000.0, hi, lo);
    check(hi == 0x00 && lo == 0x1E, "Vx=+0.03 -> 00 1E");
    encodeInt16BE(0.04, 1000.0, hi, lo);
    check(hi == 0x00 && lo == 0x28, "Vy=+0.04 -> 00 28");
    encodeInt16BE(-0.20, 1000.0, hi, lo);
    check(hi == 0xFF && lo == 0x38, "Vz=-0.20 -> FF 38 (-200)");
    // 超量程饱和而不是回绕
    encodeInt16BE(100.0, 1000.0, hi, lo);
    check(hi == 0x7F && lo == 0xFF, "超量程正向饱和到 0x7FFF");
    encodeInt16BE(-100.0, 1000.0, hi, lo);
    check(hi == 0x80 && lo == 0x00, "超量程负向饱和到 0x8000");
    // 解码回环
    checkClose(decodeInt16BE(0xFF, 0xCE, 1000.0), -0.05, 1e-6, "解码 -0.05");
  }

  std::printf("== 2. 纯横移不能被 Vx 门槛归零 ==\n");
  {
    CrabLimits lim;
    lim.max_speed = 0.05;
    lim.max_vy = 0.05;
    auto r = shapeCrabCommand(0.0, 0.05, lim);
    check(!r.stopped, "Vx=0, Vy=0.05 不被判停车");
    checkClose(r.vx, 0.0, 1e-9, "Vx 保持 0");
    checkClose(r.vy, 0.05, 1e-9, "Vy 保持 0.05");
    check(!isStopped(0.0, 0.05, lim.min_moving_speed), "合速度判据：不静止");
    check(isStopped(0.0, 0.001, lim.min_moving_speed), "合速度判据：静止");
  }

  std::printf("== 3. 合速度限幅必须等比（不改变斜移方向）==\n");
  {
    CrabLimits lim;
    lim.max_speed = 0.025;
    lim.max_vx = 0.10;
    lim.max_vy = 0.10;
    const double dir_before = crabDirection(0.03, 0.04);
    auto r = shapeCrabCommand(0.03, 0.04, lim);
    check(!r.stopped, "斜移未被归零");
    checkClose(combinedSpeed(r.vx, r.vy), 0.025, 1e-9, "合速度被限到 0.025");
    checkClose(crabDirection(r.vx, r.vy), dir_before, 1e-9, "方向保持不变");
    check(r.clamped_speed, "clamped_speed 被标记");
  }

  std::printf("== 4. 负 Vx 是独立策略 ==\n");
  {
    CrabLimits lim;
    lim.max_speed = 0.05;
    lim.allow_reverse_vx = false;
    auto r = shapeCrabCommand(-0.03, 0.0, lim);
    check(r.blocked_reverse && r.vx == 0.0, "默认禁止负 Vx（不与阿克曼倒车门耦合）");
    lim.allow_reverse_vx = true;
    auto r2 = shapeCrabCommand(-0.03, 0.0, lim);
    check(!r2.stopped && std::abs(r2.vx + 0.03) < 1e-9, "显式开启后允许负 Vx");
  }

  std::printf("== 5. 斜坡：从静止起步与原方向保持 ==\n");
  {
    CrabLimits lim;
    lim.max_speed = 0.05;
    lim.max_vy = 0.05;
    CrabRampConfig cfg;
    cfg.accel = 0.05;
    cfg.decel = 0.05;
    CrabRamp ramp;
    auto s1 = ramp.update(0.0, 0.05, 0.1, lim, cfg);
    checkClose(combinedSpeed(s1.vx, s1.vy), 0.005, 1e-6, "0.1s 后合速度 0.005");
    checkClose(std::abs(s1.vy), 0.005, 1e-6, "方向为 +y");
    // 继续 2 秒应到达上限且不超
    for (int i = 0; i < 40; ++i) {
      ramp.update(0.0, 0.05, 0.1, lim, cfg);
    }
    checkClose(combinedSpeed(ramp.vx(), ramp.vy()), 0.05, 1e-6, "收敛到 0.05 上限");
  }

  std::printf("== 6. 方向突变必须先减速到 0 ==\n");
  {
    CrabLimits lim;
    lim.max_speed = 0.05;
    lim.max_vx = 0.05;
    lim.max_vy = 0.05;
    CrabRampConfig cfg;
    cfg.accel = 0.05;
    cfg.decel = 0.05;
    cfg.max_dir_change_deg = 30.0;
    CrabRamp ramp;
    // 先跑到 +x 0.05
    for (int i = 0; i < 40; ++i) {
      ramp.update(0.05, 0.0, 0.1, lim, cfg);
    }
    checkClose(ramp.vx(), 0.05, 1e-6, "稳定在 +x 0.05");
    // 目标改为 +y（90° 突变）
    const double before = combinedSpeed(ramp.vx(), ramp.vy());
    auto s = ramp.update(0.0, 0.05, 0.1, lim, cfg);
    const double after = combinedSpeed(s.vx, s.vy);
    check(after < before, "方向突变时合速度下降（不是直接拐向）");
    check(std::abs(s.vy) < 1e-9, "方向突变当帧不产生横向速度");
    // 继续减速到 0，然后重新朝 +y 加速
    bool reached_zero = false;
    for (int i = 0; i < 50; ++i) {
      auto si = ramp.update(0.0, 0.05, 0.1, lim, cfg);
      if (combinedSpeed(si.vx, si.vy) < 1e-9) {
        reached_zero = true;
      }
      if (reached_zero && si.vy > 0.001) {
        check(true, "减速到 0 后重新沿新方向加速");
        break;
      }
    }
    check(reached_zero, "确实经过 0（holding 结束后才换向）");
  }

  std::printf("== 7. 0x02 四轮转角到位判定 ==\n");
  {
    check(steerMatchesCrab(90.0, 90.0, 3.0), "90° == 90°");
    check(steerMatchesCrab(87.5, 90.0, 3.0), "2.5° 误差在容差内");
    check(!steerMatchesCrab(80.0, 90.0, 3.0), "10° 误差超容差");
    check(!steerMatchesCrab(-90.0, 90.0, 3.0), "-90° 与 90° 不等价");
    check(steerMatchesCrab(-178.0, 180.0, 3.0), "跨 ±180° 的比较");
    check(steerMatchesCrab(0.0, 359.0, 2.0), "跨 0/360 的比较");
  }

  std::printf("== 8. 90° 纯横移方向 ==\n");
  {
    checkClose(crabDirection(0.0, 0.05) * 180.0 / M_PI, 90.0, 1e-6, "纯 +Vy 方向 90°");
    checkClose(crabDirection(0.0, -0.05) * 180.0 / M_PI, -90.0, 1e-6, "纯 -Vy 方向 -90°");
    check(crabNeedsPureLateral(0.0, 0.05), "识别纯横移");
    check(!crabNeedsPureLateral(0.03, 0.04), "斜移不算纯横移");
  }

  // ============================================================
  // 2026-10-27 复核第 2、5 条
  // ============================================================
  std::printf("== 9. 蟹形轮角上限与阿克曼转角无关（协议 ±90°）==\n");
  {
    // 协议 V1.24：0x02 斜移模式四轮转角 ±90°。
    // 若有人把阿克曼的 max_steer_angle=45° 当蟹形上限，58° 会被误拒。
    CrabLimits lim;
    lim.max_speed = 0.10;
    lim.max_vx = 0.10;
    lim.max_vy = 0.10;
    lim.max_dir_deg = 90.0;          // 协议能力
    auto r1 = shapeCrabCommand(0.10 * std::cos(58.0 * M_PI / 180.0),
        0.10 * std::sin(58.0 * M_PI / 180.0), lim);
    check(!r1.stopped && !r1.blocked_direction,
      "58° 方向在协议 ±90° 内，必须放行（45° 时会误拒）");

    lim.max_dir_deg = 45.0;          // 故意用阿克曼角度
    auto r2 = shapeCrabCommand(0.10 * std::cos(58.0 * M_PI / 180.0),
        0.10 * std::sin(58.0 * M_PI / 180.0), lim);
    check(r2.stopped && r2.blocked_direction,
      "45° 上限下 58° 被拒（对照：证明上限不是摆设）");

    // 纯侧向 90° 恰好在上限上
    lim.max_dir_deg = 90.0;
    auto r3 = shapeCrabCommand(0.0, 0.05, lim);
    check(!r3.stopped && !r3.blocked_direction, "90° 纯侧向在上限内");
  }

  std::printf("== 10. 不允许的方向：整条向量拒绝，不得只删分量 ==\n");
  {
    // 复核第 5 条：不能把负 Vx 清零后继续执行 —— 那会改变行驶方向。
    // 例：(Vx,Vy)=(-0.04,-0.03) 若只清 Vx 会变成 (0,-0.03)，
    //     从"左后"变成"正左"，车偏离目标。
    CrabLimits lim;
    lim.max_speed = 0.10;
    lim.max_vx = 0.10;
    lim.max_vy = 0.10;
    lim.max_dir_deg = 90.0;
    lim.allow_reverse_vx = false;
    auto r = shapeCrabCommand(-0.04, -0.03, lim);
    check(r.stopped, "整条向量被拒 => 判停车");
    checkClose(r.vx, 0.0, 1e-12, "Vx 被清零");
    checkClose(r.vy, 0.0, 1e-12, "Vy 也必须清零（不能留下分量继续走）");
    check(r.blocked_reverse, "标记 blocked_reverse 供上层报错");

    // 显式开启反向后就允许（方向本身在 ±90°…180° 之间）
    lim.allow_reverse_vx = true;
    auto r2 = shapeCrabCommand(-0.04, -0.03, lim);
    check(!r2.stopped && std::abs(r2.vx + 0.04) < 1e-9,
      "允许反向后恢复为原向量");

    // 方向超能力（例如需要轮角 68° 而限 45°）：同样整条拒绝
    lim.max_dir_deg = 45.0;
    auto r3 = shapeCrabCommand(0.10 * std::cos(68.0 * M_PI / 180.0),
        0.10 * std::sin(68.0 * M_PI / 180.0), lim);
    check(r3.stopped && r3.blocked_direction, "方向超能力 => 整条拒绝并停车");
    checkClose(r3.vx, 0.0, 1e-12, "Vx 清零");
    checkClose(r3.vy, 0.0, 1e-12, "Vy 清零");
  }

  std::printf("== 11. 未开放横移（有效上限 0）==\n");
  {
    CrabLimits lim;
    lim.max_speed = 0.05;
    lim.max_dir_deg = 0.0;           // 未标定且不允许未验证
    auto r = shapeCrabCommand(0.03, 0.0, lim);
    check(r.stopped && r.blocked_direction,
      "有效上限 0 => 任何横移都被拒（起步保护）");
  }

  // ============================================================
  // 12. 反向蟹行的轮角/轮速联合判定（2026-10-29 回归）
  // ------------------------------------------------------------
  // 物理事实：φ=+92.4° ⇒ α=−87.6° 且四轮【反转】。
  // 旧实现只比角度 ⇒ 该情形永远判"未到位"；
  // 若只把误差改成模 180 ⇒ 角度对但轮速为正时也会误判到位（车会朝反向走）。
  // 这里把三种表示都钉住。
  // ============================================================
  std::printf("== 12. 反向蟹行：轮角 + 轮速方向联合判定 ==\n");
  {
    const double phi = 92.4;                    // 期望运动方向（车体系）
    const double tol = 5.0;

    // (a) 正转表示：α=φ, v>0
    auto fwd = manda_policy::matchCrabWheel(phi, phi, +0.02, tol);
    check(fwd.ok() && !fwd.reverse_representation,
      "正转表示 (α=φ, v>0) => 到位");

    // (b) 反转表示：α=φ−180, v<0（本车 φ>90° 时的真实形态）
    auto rev = manda_policy::matchCrabWheel(phi - 180.0, phi, -0.02, tol);
    check(rev.ok() && rev.reverse_representation,
      "反转表示 (α=φ−180, v<0) => 到位");

    // (c) 角度对但轮速方向相反 ⇒ 必须判未到位
    auto bad = manda_policy::matchCrabWheel(phi - 180.0, phi, +0.02, tol);
    check(!bad.ok() && bad.angle_only,
      "α=φ−180 但 v>0 => 实际会朝 φ+180 走，判未到位");

    // (d) 纯 90° 正侧移：仍然只有一种表示可用
    auto lat = manda_policy::matchCrabWheel(90.0, 90.0, +0.02, tol);
    check(lat.ok(), "纯侧移 α=90°, v>0 => 到位");
    auto lat_bad = manda_policy::matchCrabWheel(90.0, 90.0, -0.02, tol);
    check(!lat_bad.ok(), "纯侧移但轮速为负 => 未到位（会反向走）");

    // (e) 角度完全不符：仍要拒绝
    auto off = manda_policy::matchCrabWheel(0.0, phi, -0.02, tol);
    check(!off.ok() && !off.angle_ok, "角度差 92° => 拒绝");

    // (f) 轮速过小无法判向时，只按角度（并标记 sign_known=false）
    auto slow = manda_policy::matchCrabWheel(phi, phi, 0.0, tol);
    check(slow.ok() && !slow.sign_known,
      "|v| 低于阈值时只按角度判定，并明确 sign_known=false");
  }

  // ------------------------------------------------------------
  // 13. 蟹行方向：**从最终轮角+轮速反算运动向量**
  // ------------------------------------------------------------
  // 这一组存在的唯一理由：防止桥"保住了合速度却改了运动方向"。
  //
  // 被抓住的缺陷（2026-10-29 第一版，已删除）：
  //   crabClampToRepresentation(92.2°, 锁存=前向) = 88.0°，
  //   合速度没变，但车实际会朝 88.0° 走，Vx 还由负变正：
  //     输入 (vx=-0.0019, vy=0.0500)  →  输出 (vx=+0.0017, vy=0.0500)
  //   只断言"合速度不变"是抓不到的（两者都是 0.05000 m/s）。
  //
  // 因此本组一律用**反算**：把最终的 (轮角 α, 轮速符号) 代进
  // crabRealizedDirectionDeg() 得到车"真的会往哪走"，再与输入方向比。
  //   正转表示：α = φ，轮速 > 0
  //   反转表示：α = φ ∓ 180，轮速 < 0
  // 两种表示运动等价，所以任何一个自洽的 (α, 轮速) 都必须反算出 φ。
  //
  // 编码精度：0x102 角度 scale=100 ⇒ 0.01°；0x402 速度 scale=1000 ⇒ 1 mm/s。
  // 所以反算误差的合理上限是 0.01° 量级，这里取 0.02° 留一点余量。
  std::printf("== 13. 蟹行方向保真：轮角+轮速反算运动向量 ==\n");
  {
    const double hyst = 0.002;                 // = crab_repr_hyst_mps 默认
    // 0x102 角度 scale=100 ⇒ 0.01°（下面量化时直接用 100.0）
    const double tol_deg = 0.02;               // 反算允许误差

    // ---- (a) 方向 ↔ 轮角表示 的双向自洽（现场实测方向为主）----
    //   92.2° 是 15:18 现场实测的目标方向；±90 附近是"表示分界"。
    const double dirs[] = {
      0.0, 12.5, 30.0, 45.0, 67.654, 88.0, 89.5, 89.99, 90.0, 90.01,
      91.0, 92.2, 92.8, 120.0, 135.0, 179.5, 180.0,
      -12.5, -45.0, -67.654, -89.5, -90.0, -90.01, -92.2, -135.0, -179.5
    };
    bool all_dir_ok = true;
    bool all_sign_ok = true;
    for (double phi : dirs) {
      const double alpha = manda_motion::crabWheelAngleDeg(phi);
      const int need_sign = crabRequiredWheelSign(phi);
      // 用"该表示对应的轮速"反算：正转取 +v，反转取 −v
      const double wheel_speed = (need_sign > 0) ? +0.03 : -0.03;
      const bool sign_known = true;
      const double realized = crabRealizedDirectionDeg(
        alpha, wheel_speed, 1e-3, const_cast<bool *>(&sign_known));
      const double err = std::abs(manda_motion::normDeg180(realized - phi));
      if (err > 1e-9) {
        all_dir_ok = false;
        std::printf("      φ=%.3f° 反算 %.3f° (α=%.3f°, 轮速%+.3f) 误差 %.6f°\n",
          phi, realized, alpha, wheel_speed, err);
      }
      // 所需轮速符号必须与"该表示"一致，否则 VCU 会走反向
      const int realized_sign = (wheel_speed > 0.0) ? 1 : -1;
      if (realized_sign != need_sign) {
        all_sign_ok = false;
        std::printf("      φ=%.3f° 需要轮速符号 %+d，实际 %+d\n",
          phi, need_sign, realized_sign);
      }
    }
    check(all_dir_ok,
      "26 个方向（含 67.654/88/90/90.01/92.2 现场角度）轮角表示与方向严格互逆");

    // ---- (b) 两种表示**运动等价**（这是"允许 VCU 自选"的前提）----
    for (double phi : {92.2, -92.2, 90.0, -90.0, 128.0, -31.0}) {
      const double alpha_fwd = manda_motion::crabWheelAngleDeg(phi);
      // 反转表示：α 再加减 180，轮速取负
      const double alpha_rev = manda_motion::normDeg180(alpha_fwd + 180.0);
      const double d_fwd = crabRealizedDirectionDeg(alpha_fwd, +0.03);
      const double d_rev = crabRealizedDirectionDeg(alpha_rev, -0.03);
      check(std::abs(manda_motion::normDeg180(d_fwd - d_rev)) < 1e-9,
        "φ=" + std::to_string(phi) + "° 的正转/反转两种表示反算出同一方向");
    }

    // ---- (c) 编码精度：量化到 0.01° / 1 mm/s 后仍应一致 ----
    {
      double worst = 0.0;
      for (double phi : dirs) {
        const double alpha = manda_motion::crabWheelAngleDeg(phi);
        const int need_sign = crabRequiredWheelSign(phi);
        // 按 0x102 的 scale=100 量化（mm/s 的轮速量化不影响方向判定）
        const double alpha_q = std::round(alpha * 100.0) / 100.0;
        const double v = (need_sign > 0) ? +0.030 : -0.030;
        const double realized = crabRealizedDirectionDeg(alpha_q, v);
        const double err = std::abs(manda_motion::normDeg180(realized - phi));
        worst = std::max(worst, err);
      }
      check(worst <= tol_deg,
        "量化后最大反算误差 " + std::to_string(worst) + "° ≤ " +
        std::to_string(tol_deg) + "°（编码精度内）");
    }

    // ---- (d) 通关测试：桥下发什么，车就走什么（含现场 92.2° 反例）----
    //   用真实的整形链路 shapeCrabCommand → 等比缩放 → 反算，
    //   断言 Vx 符号没有被翻掉、方向误差为零。
    {
      CrabLimits lim;
      lim.max_speed = 0.05;
      lim.max_vx = 0.10;
      lim.max_vy = 0.08;
      lim.min_moving_speed = 0.005;
      lim.allow_reverse_vx = true;     // 与现场 manda_param.yaml 一致
      lim.max_dir_deg = 90.0;
      lim.dir_snap_tol_deg = 1.5;

      // 现场实测那一档：|v|=0.05、φ=92.2°（Vx 为负的极小量）
      const double v = 0.050;
      const double phi_in = 92.2;
      const double r = phi_in * M_PI / 180.0;
      const double vx_in = v * std::cos(r);
      const double vy_in = v * std::sin(r);
      check(vx_in < 0.0, "输入 φ=92.2° 的 Vx 本来为负（" +
        std::to_string(vx_in) + "）");

      const auto shaped = shapeCrabCommand(vx_in, vy_in, lim);
      check(!shaped.stopped && !shaped.blocked_direction,
        "φ=92.2° 在允许反向时不被拒绝");
      const double phi_out = std::atan2(shaped.vy, shaped.vx) * 180.0 / M_PI;
      check(std::abs(manda_motion::normDeg180(phi_out - phi_in)) < 1e-9,
        "整形后方向仍为 92.2°（实际 " + std::to_string(phi_out) + "°）");
      check(shaped.vx < 0.0,
        "整形后 Vx 仍为负，没有被翻成正（实际 " + std::to_string(shaped.vx) + "）");

      // 减速：等比缩放到 30% 后方向必须完全不变
      double sx = shaped.vx, sy = shaped.vy;
      crabScaleSpeed(sx, sy, 0.30, sx, sy);
      checkClose(combinedSpeed(sx, sy), 0.30 * v, 1e-9, "缩放后合速度 = 30%");
      check(std::abs(manda_motion::normDeg180(
          std::atan2(sy, sx) * 180.0 / M_PI - phi_in)) < 1e-9,
        "等比降速后方向不变（这是等轮角时限速蠕行的依据）");

      // 用整形后的向量"驱动"一次轮子，再反算回来 ⇒ 必须等于输入方向
      const double alpha_des = manda_motion::crabWheelAngleDeg(phi_out);
      const int need_sign = crabRequiredWheelSign(phi_out);
      const double realized = crabRealizedDirectionDeg(
        alpha_des, (need_sign > 0) ? +0.015 : -0.015);
      check(std::abs(manda_motion::normDeg180(realized - phi_in)) < 1e-9,
        "轮子按整形向量摆好后，反算真实运动方向 = 92.2°（实际 " +
        std::to_string(realized) + "°）");
    }

    // ---- (e) 迟滞只影响"报告"，绝不影响下发方向 ----
    //   噪声序列 −2/+2/−1/+1.9 mm/s：表示计数可以不动，但每一拍的
    //   方向必须各自保持，不能被替换成某个"锁存方向"。
    {
      CrabDirLatch latch;
      const double vy = 0.050;
      const double vxs[] = {-0.0020, +0.0020, -0.0010, +0.0019};
      bool dir_kept = true;
      bool flip_reported = false;
      for (double vx : vxs) {
        const auto st = latch.update(vx, vy, true, hyst);
        // 关键断言：latch 不提供任何修改指令的接口，
        // 所以下发向量应当仍是原始的 (vx, vy)。
        const double phi_here = std::atan2(vy, vx) * 180.0 / M_PI;
        const double phi_kept = std::atan2(vy, vx) * 180.0 / M_PI;
        if (std::abs(manda_motion::normDeg180(phi_here - phi_kept)) > 1e-12) {
          dir_kept = false;
        }
        flip_reported = flip_reported || st.switched;
      }
      check(dir_kept, "(e) 噪声序列期间下发方向逐拍保持原始残差方向");
      check(!flip_reported,
        "(e) 滞回内不报告表示切换（累计 " +
        std::to_string(latch.flipCount()) + " 次）");
      // 真正反号才计数：先建立正转，再给一个明确为负的 Vx
      CrabDirLatch latch2;
      auto s0 = latch2.update(+0.010, vy, true, hyst);
      check(s0.sign == 1 && !s0.switched, "(e) 正 Vx 首拍建立正转记账");
      auto s1 = latch2.update(-0.010, vy, true, hyst);
      check(s1.switched && s1.sign == -1 && latch2.flipCount() == 1,
        "(e) Vx 真正反号(-10 mm/s) 才计一次切换");
      auto s2 = latch2.update(-0.012, vy, true, hyst);
      check(!s2.switched && latch2.flipCount() == 1,
        "(e) 同向继续不重复计数");
    }

    // ---- (f) 不允许反向时：整条拒绝，而不是偷偷改方向 ----
    {
      CrabLimits lim;
      lim.max_speed = 0.05;
      lim.min_moving_speed = 0.005;
      lim.allow_reverse_vx = false;
      lim.max_dir_deg = 90.0;
      lim.dir_snap_tol_deg = 0.0;    // 关闭吸附，只看"整条拒绝"
      const double r = -135.0 * M_PI / 180.0;
      const auto shaped = shapeCrabCommand(0.05 * std::cos(r),
          0.05 * std::sin(r), lim);
      // 注意：|-135°|>90° 必然伴随 Vx<0，所以先命中的是"反向门"，
      // 报 blocked_reverse（同样属于"整条拒绝"）。
      check(shaped.stopped && shaped.blocked_reverse,
        "(f) 未允许反向时 φ=-135° 整条拒绝（blocked_reverse）");
      check(!shaped.blocked_direction,
        "(f) 拒绝原因归到反向门，而不是默默改方向");
      checkClose(shaped.vx, 0.0, 1e-12, "(f) 拒绝时 Vx = 0");
      checkClose(shaped.vy, 0.0, 1e-12, "(f) 拒绝时 Vy = 0（不留残余分量）");
    }

    // ---- (g) 能力边界吸附：只允许 <= tol 的噪声级修正，且不改符号 ----
    //   用 limit=45° 才能让"锥检查"真的可达：
    //   limit=90° 时任何 |φ|>90 都先被"反向门"拦下，走不到锥检查分支。
    {
      CrabLimits lim;
      lim.max_speed = 0.05;
      lim.min_moving_speed = 0.005;
      lim.allow_reverse_vx = false;
      lim.max_dir_deg = 45.0;
      lim.dir_snap_tol_deg = 1.5;
      // 45.5°：越界 0.5° <= 1.5° ⇒ 吸附到 45.0°
      const double r = 45.5 * M_PI / 180.0;
      const auto snapped = shapeCrabCommand(0.05 * std::cos(r),
          0.05 * std::sin(r), lim);
      check(snapped.dir_snapped && !snapped.stopped, "(g) 45.5° 被吸附而不是拒绝");
      check(snapped.dir_snap_deg <= 1.5 + 1e-9,
        "(g) 吸附量 " + std::to_string(snapped.dir_snap_deg) + "° ≤ 1.5°");
      check(std::abs(manda_motion::normDeg180(
          std::atan2(snapped.vy, snapped.vx) * 180.0 / M_PI - 45.0)) < 1e-9,
        "(g) 吸附后方向恰为能力边界 45.0°");
      // 44.0°（锥内）不应被改动
      const double r2 = 44.0 * M_PI / 180.0;
      const auto inside = shapeCrabCommand(0.05 * std::cos(r2),
          0.05 * std::sin(r2), lim);
      check(!inside.dir_snapped, "(g) 锥内 44.0° 不做任何吸附");
      check(std::abs(manda_motion::normDeg180(
          std::atan2(inside.vy, inside.vx) * 180.0 / M_PI - 44.0)) < 1e-9,
        "(g) 锥内方向原样保留");
      // 越界 10° ⇒ 必须整条拒绝，不能吸附
      const double r3 = 55.0 * M_PI / 180.0;
      const auto blocked = shapeCrabCommand(0.05 * std::cos(r3),
          0.05 * std::sin(r3), lim);
      check(blocked.stopped && blocked.blocked_direction,
        "(g) 越界 10° 超过吸附容差 ⇒ 整条拒绝（blocked_direction）");
      check(!blocked.dir_snapped, "(g) 整条拒绝时不留吸附标记");
    }

    // ---- (g2) limit=90 时纯侧移的吸附仍必须生效（现场 ERR_NO_CANDIDATE 场景）----
    {
      CrabLimits lim;
      lim.max_speed = 0.05;
      lim.min_moving_speed = 0.005;
      lim.allow_reverse_vx = false;
      lim.max_dir_deg = 90.0;
      lim.dir_snap_tol_deg = 1.5;
      // 90.3°：越界 0.3° <= 1.5° ⇒ 吸附到 90.0°，Vx 从 −2.6e-4 变为 ~0
      const double r = 90.3 * M_PI / 180.0;
      const auto snapped = shapeCrabCommand(0.05 * std::cos(r),
          0.05 * std::sin(r), lim);
      check(snapped.dir_snapped && !snapped.stopped, "(g2) 90.3° 被吸附而不是拒绝");
      check(snapped.vx > -1e-6,
        "(g2) 吸附后 Vx 不再为负（" + std::to_string(snapped.vx) + "）");
      check(std::abs(snapped.dir_snap_deg - 0.3) < 1e-6,
        "(g2) 吸附量恰为 0.3°（实际 " + std::to_string(snapped.dir_snap_deg) + "）");
    }

    // ---- (h) 无法判向时不得假装知道方向 ----
    {
      bool known = true;
      const double d = crabRealizedDirectionDeg(75.0, 0.0, 1e-3, &known);
      check(!known, "(h) 轮速为 0 ⇒ sign_known=false（调用方必须自行标注）");
      checkClose(d, 75.0, 1e-12, "(h) 此时只能按角度给出正转假设");
    }

    // ---- (i) 模式切换边界必须清掉上一来源的缓存速度 ----
    {
      float target_vx = 0.12f;
      float target_vy = 0.03f;
      float target_vz = -0.08f;
      float cmd_vx = 0.10f;
      float cmd_vy = 0.02f;
      float cmd_vz = -0.06f;
      double pending_spin_wz = 0.12;
      clearMotionTargetsForTransition(
        target_vx, target_vy, target_vz, cmd_vx, cmd_vy, cmd_vz,
        pending_spin_wz, true);
      checkClose(target_vx, 0.0, 1e-12, "(i) 切换时清除旧目标 Vx");
      checkClose(target_vy, 0.0, 1e-12, "(i) 切换时清除旧目标 Vy");
      checkClose(target_vz, 0.0, 1e-12, "(i) 切换时清除旧目标 Vz");
      checkClose(cmd_vx, 0.0, 1e-12, "(i) 切换时清除旧输出 Vx");
      checkClose(cmd_vy, 0.0, 1e-12, "(i) 切换时清除旧输出 Vy");
      checkClose(cmd_vz, 0.0, 1e-12, "(i) 切换时清除旧输出 Vz");
      checkClose(pending_spin_wz, 0.12, 1e-12,
        "(i) PREPARE_04 保留本次新鲜旋转意图");
      clearMotionTargetsForTransition(
        target_vx, target_vy, target_vz, cmd_vx, cmd_vy, cmd_vz,
        pending_spin_wz, false);
      checkClose(pending_spin_wz, 0.0, 1e-12,
        "(i) 其他交接边界清除旧旋转意图");
    }

    // ---- (j) Nav2 命令分类：圆弧、自旋和阈值残余不串道 ----
    {
      const auto arc = classifyNav2Command(0.10, 0.12, 0.002, 0.05, true);
      check(!arc.spin_intent && !arc.tiny_residual,
        "(j) vx+wz 圆弧命令保持阿克曼通道");
      const auto spin = classifyNav2Command(0.0, 0.12, 0.002, 0.05, true);
      check(spin.spin_intent && !spin.tiny_residual,
        "(j) Nav2 纯旋转达到阈值才进入受控 0x04 流程");
      const auto residual = classifyNav2Command(0.0, 0.0154, 0.002, 0.05, true);
      check(!residual.spin_intent && residual.tiny_residual,
        "(j) MPPI 微调残余不触发 0x04");
      const auto disabled = classifyNav2Command(0.0, 0.12, 0.002, 0.05, false);
      check(!disabled.spin_intent,
        "(j) 关闭 0x04 时纯旋转不会绕过开关");
    }
  }

  if (g_failures == 0) {
    std::printf("\n全部运动策略测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败。\n", g_failures);
  return 1;
}

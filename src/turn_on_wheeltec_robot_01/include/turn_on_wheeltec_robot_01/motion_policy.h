// ============================================================
// motion_policy.h — 底盘运动策略的纯函数层（可离线单测）
// ------------------------------------------------------------
// 为什么把这些逻辑从 manda_can_bridge.cpp 里抽出来：
//   0x02 斜移的速度整形有若干"反直觉但不能写错"的规则
//     · 不能用 |Vx| 当停驶判据（纯横移 Vx=0 会被整帧归零）
//     · 不能对单轴限幅（单轴削顶会改变斜移方向）
//     · 方向突变必须先减速到 0 再换向（VCU 收到矢量突变会顿挫/侧滑）
//     · 负 Vx 不能顺带放开"全局倒车限制"
//   这些规则一旦写错，只有在上车时才暴露。抽出纯函数后有离线测试。
// ============================================================
#ifndef MANDA_MOTION_POLICY_H_
#define MANDA_MOTION_POLICY_H_

#include <algorithm>
#include <cmath>
#include <cstdint>

// 蟹形能力边界：协调器 / crab_to_pose / 本桥【必须】用同一份计算
#include "manda_motion_interfaces/crab_capability.hpp"

namespace manda_policy
{

// ------------------------------------------------------------
// CAN 编码：有符号 int16 大端（协议 V1.24，Vx/Vy/Vz 均 ×1000）
// ------------------------------------------------------------
inline void encodeInt16BE(double value, double scale, uint8_t & hi, uint8_t & lo)
{
  double scaled = value * scale;
  // 饱和而非回绕：超量程必须是"被限幅"，不能变成反向大值
  if (scaled > 32767.0) {
    scaled = 32767.0;
  } else if (scaled < -32768.0) {
    scaled = -32768.0;
  }
  const int16_t raw = static_cast<int16_t>(std::lround(scaled));
  hi = static_cast<uint8_t>((static_cast<uint16_t>(raw) >> 8) & 0xFF);
  lo = static_cast<uint8_t>(static_cast<uint16_t>(raw) & 0xFF);
}

inline float decodeInt16BE(uint8_t hi, uint8_t lo, double scale)
{
  const int16_t raw = static_cast<int16_t>(
    (static_cast<uint16_t>(hi) << 8) | static_cast<uint16_t>(lo));
  return static_cast<float>(static_cast<double>(raw) / scale);
}

// ------------------------------------------------------------
// 合速度与停驶判据
// ------------------------------------------------------------
inline double combinedSpeed(double vx, double vy)
{
  return std::hypot(vx, vy);
}

/// 停驶判据：0x02 必须用合速度，不能用 |Vx|
inline bool isStopped(double vx, double vy, double min_moving_speed)
{
  return combinedSpeed(vx, vy) < std::abs(min_moving_speed);
}

/// 平移方向（车体系，rad）。零向量没有方向 —— 返回 0 并应由调用方判为无效。
inline double crabDirection(double vx, double vy)
{
  if (combinedSpeed(vx, vy) < 1e-9) {
    return 0.0;
  }
  return std::atan2(vy, vx);
}

// ------------------------------------------------------------
// 0x02 指令整形（限幅，无状态）
// ------------------------------------------------------------
struct CrabLimits
{
  double max_speed{0.05};        ///< 平移合速度上限 (m/s)
  double max_vx{0.10};           ///< 单轴 Vx 上限
  double max_vy{0.08};           ///< 单轴 Vy 上限
  double min_moving_speed{0.005};///< 低于此合速度视为停车
  bool allow_reverse_vx{false};  ///< 是否允许 Vx<0（独立策略，不与阿克曼倒车门共用）
  /// 四轮转角能力上限（度）。0 = 完全不放开横移。
  /// ★ 与阿克曼的 max_steer_angle 是**两回事**：
  ///   阿克曼 δ 决定转弯半径 R=L/tan(δ)；
  ///   蟹形 φ 是四轮同向摆角，协议 V1.24 给 0x02 的范围是 ±90°。
  ///
  /// 库默认取协议值 90°（"能力"本身），**安全门控由节点负责**：
  /// 桥按 crab_dir_verified_deg / crab_allow_unverified_start 算出
  /// 有效值再赋进来。这样默认不会被误解为"物理上只能 45°"。
  double max_dir_deg{90.0};
  /// 方向吸附容差（度）。0 = 关闭吸附。
  /// 越界量 <= 本值 时把方向旋到能力边界（仍在锥内）；超过则整条拒绝。
  /// 见 manda_motion::crabSnapDirToCone 的详细说明。
  double dir_snap_tol_deg{1.5};
};

struct CrabShaped
{
  double vx{0.0};
  double vy{0.0};
  bool stopped{true};
  bool clamped_speed{false};
  bool blocked_reverse{false};
  bool blocked_direction{false};   ///< 方向落在轮角能力之外
  bool dir_snapped{false};         ///< 方向越界但已吸附到能力边界（可执行）
  double dir_snap_deg{0.0};        ///< 吸附时旋转了多少度（绝对值）
};

inline CrabShaped shapeCrabCommand(double vx, double vy, const CrabLimits & lim)
{
  CrabShaped out;
  if (!std::isfinite(vx) || !std::isfinite(vy)) {
    return out;   // 非法输入直接当停车
  }
  // ============================================================
  // 限幅必须**保持方向**（2026-10-28 修正）
  // ------------------------------------------------------------
  // 缺陷（由 test_crab_any_direction 抓出）：旧实现先按单轴独立限幅
  //     if (|vx| > max_vx) vx = ±max_vx;
  //     if (|vy| > max_vy) vy = ±max_vy;
  // 再按合速度等比缩放。单轴那一步**会改变方向**：
  //     (0.1414, 0.1414) 即 45°、合速 0.20
  //     max_vx=0.10 / max_vy=0.08 ⇒ 先变 (0.10, 0.08)
  //     再缩到 0.05             ⇒ 方向变成 38.66°
  // 这正是复核明确禁止的"把不允许的速度向量截断成另一个方向继续行驶"。
  //
  // 正确做法：沿**当前方向**求允许的最大合速度，只做等比缩放。
  // 方向单位向量 (c, s) = (cosφ, sinφ)，则
  //     |vx| = v·|c| <= max_vx  ⇒  v <= max_vx / |c|
  //     |vy| = v·|s| <= max_vy  ⇒  v <= max_vy / |s|
  // 取三者最小值作为该方向的限速，方向永不改变。
  //
  // 说明：正式配置 max_speed=0.05 <= max_vx=0.10、max_vy=0.08，
  //       正常情况下合速度限幅先起作用，单轴那一项不会再收窄。
  //       但一旦有人改大 max_speed，这里也不会把方向带偏。
  // ============================================================
  {
    const double sp0 = combinedSpeed(vx, vy);
    if (sp0 < 1e-9) {
      out.vx = 0.0;
      out.vy = 0.0;
      out.stopped = true;
      return out;
    }
    const double c = std::abs(vx) / sp0;   // |cosφ|
    const double s = std::abs(vy) / sp0;   // |sinφ|
    double vmax = lim.max_speed;
    if (c > 1e-9) {
      vmax = std::min(vmax, lim.max_vx / c);
    }
    if (s > 1e-9) {
      vmax = std::min(vmax, lim.max_vy / s);
    }
    if (sp0 > vmax) {
      const double k = vmax / sp0;
      vx *= k;
      vy *= k;
      out.clamped_speed = true;
    }
  }
  // ★ 2026-10-28 新增：方向小量吸附（必须在反向门之前）★
  // ------------------------------------------------------------
  // 实测缺陷：目标是纯 90° 正侧移，车体前向分量理论为 0，实际只有
  // 零点几毫米；AMCL/TF 噪声使其变号 ⇒ φ 从 +89.9° 跳到 +90.3°。
  // 而下面“拒绝负 Vx”的门会在 90.3°（Vx=-2e-4）上先命中，
  // 整条向量被作废 ⇒ 一段完全正确的纯侧移判成不可行
  // （实车 ERR_NO_CANDIDATE：方向 +90.3°，需轮角 -89.7°）。
  // 故吸附必须放在反向门**之前**：越界量 <= dir_snap_tol_deg 时
  // 把方向旋到能力边界（仍在锥内），越界更多则照旧整条拒绝。
  {
    const double phi0 = std::atan2(vy, vx) * 180.0 / M_PI;
    if (manda_motion::crabSnapDirToCone(vx, vy, lim.max_dir_deg,
        lim.allow_reverse_vx, lim.dir_snap_tol_deg))
    {
      out.dir_snapped = true;
      out.dir_snap_deg = std::abs(manda_motion::normDeg180(
          std::atan2(vy, vx) * 180.0 / M_PI - phi0));
    }
  }
  if (vx < 0.0 && !lim.allow_reverse_vx) {
    // ★ 2026-10-27 修正（复核意见第 5 条）★
    // 旧写法只把 Vx 清成 0 就**继续执行**，等于把
    //   (Vx,Vy)=(-0.04,-0.03) 变成 (0,-0.03)
    // 行驶方向被悄悄改变（从"左后"变成"正左"），车会偏离目标，
    // 而且上游完全不知道自己的指令被改了。
    // 现在改为：**整条速度向量拒绝 + 停车**，并置 blocked_reverse，
    // 由上层据此报错（协调器/执行器都会停）。
    // 注意：0x02 的反向许可与 0x01 阿克曼倒车许可是两个独立开关，
    // 不能共用（阿克曼倒车由 vx_min/allow_reverse 控制）。
    out.vx = 0.0;
    out.vy = 0.0;
    out.stopped = true;
    out.blocked_reverse = true;
    return out;
  }
  if (isStopped(vx, vy, lim.min_moving_speed)) {
    out.vx = 0.0;
    out.vy = 0.0;
    out.stopped = true;
    return out;
  }
  // ---- 方向能力检查（整条向量拒绝，不改方向）----
  //   必须放在限幅之后、下发之前：限幅是等比缩放，不会改变方向；
  //   而方向一旦超能力，就只能整条拒绝 —— 只删掉一个分量
  //   等于偷偷改变行驶方向，是复核明确禁止的。
  //   （可容忍的噪声级越界已在更上面由 crabSnapDirToCone 处理完）
  {
    const double phi = std::atan2(vy, vx) * 180.0 / M_PI;
    if (!manda_motion::crabDirAllowed(phi, lim.max_dir_deg, lim.allow_reverse_vx)) {
      out.vx = 0.0;
      out.vy = 0.0;
      out.stopped = true;
      out.blocked_direction = true;
      out.dir_snapped = false;
      return out;
    }
  }
  out.vx = vx;
  out.vy = vy;
  out.stopped = false;
  return out;
}

/// 0x02 起步门控：是否允许下发【非零】速度。
///
/// 2026-10-28 真机缺陷（15:17:22 实测）：
///   旧实现只判断 "wheels_verified && require_wheel_ready"，完全没看
///   allow_unverified_start。而零向量没有方向，VCU 无法据此摆轮
///   ⇒ 0x102 永远是 0° ⇒ wheels_verified 永假 ⇒ 桥永远只发零速
///   ⇒ 0x02 在默认配置下【永远起不了步】，连标定都做不了。
///   与上述注释承诺的"allow_unverified_start=true 时边下发边观测 0x102"不符。
///
/// 三态语义（任一成立即允许驱动）：
///   ① wheels_verified            —— 0x102 已确认四轮到位（正常路径）
///   ② !require_wheel_ready       —— 显式不要求轮角验证
///   ③ allow_unverified_start     —— 受限标定：边下发边观测，
///                                   超时未到位由调用方停车报错
/// 三者都不满足 ⇒ 保持零速（默认配置的安全行为）
inline bool crabMayDrive(bool wheels_verified, bool require_wheel_ready,
  bool allow_unverified_start)
{
  return wheels_verified || (!require_wheel_ready) || allow_unverified_start;
}

// ------------------------------------------------------------
// 0x02 速度斜坡（有状态，20Hz/10Hz 均可）
// ------------------------------------------------------------
struct CrabRampConfig
{
  double accel{0.05};            ///< 合速度加速度上限 (m/s²)
  double decel{0.05};            ///< 合速度减速度上限 (m/s²)
  double max_dir_change_deg{30.0};///< 允许的方向突变（超过则先减速到 0）
  double min_moving_speed{0.005};
};

class CrabRamp
{
public:
  /// 返回整形后的 (vx, vy)。dt 单位秒。
  ///
  /// 状态机（务必保持这个顺序，否则会在"接近静止"时瞬跳方向）：
  ///   ① 目标为停车        → 沿当前方向减速到 0
  ///   ② 当前确实静止(≈0)   → 朝目标方向加速
  ///   ③ 方向差 > 门限      → holding 锁存，沿当前方向减速，必须到 0 才换向
  ///   ④ 其它              → 朝目标速度加速/减速（合速度标量）
  CrabShaped update(
    double target_vx, double target_vy, double dt,
    const CrabLimits & lim, const CrabRampConfig & cfg)
  {
    if (dt <= 0.0) {
      dt = 0.02;
    }
    const CrabShaped tgt = shapeCrabCommand(target_vx, target_vy, lim);
    const double cur_speed = combinedSpeed(vx_, vy_);
    const double stop_eps = 1e-9;

    // ① 目标停车
    if (tgt.stopped) {
      const double new_speed = std::max(0.0, cur_speed - std::abs(cfg.decel) * dt);
      setFromSpeed(new_speed, dir_);
      holding_ = false;
      return result();
    }

    const double tgt_speed = combinedSpeed(tgt.vx, tgt.vy);
    const double tgt_dir = crabDirection(tgt.vx, tgt.vy);

    // ② 已经静止：朝目标方向起步（此时换向不需要经过负速度）
    if (cur_speed <= stop_eps) {
      const double new_speed = std::min(tgt_speed, std::abs(cfg.accel) * dt);
      setFromSpeed(new_speed, tgt_dir);
      holding_ = false;
      return result();
    }

    // ③ 方向突变：必须先减到 0，不允许带着速度拐向
    const double dir_err_deg = std::abs(
      std::remainder(tgt_dir - dir_, 2.0 * M_PI)) * 180.0 / M_PI;
    if (holding_ || dir_err_deg > std::abs(cfg.max_dir_change_deg)) {
      if (dir_err_deg > std::abs(cfg.max_dir_change_deg)) {
        holding_ = true;
      }
      const double new_speed = std::max(0.0, cur_speed - std::abs(cfg.decel) * dt);
      setFromSpeed(new_speed, dir_);
      if (new_speed <= stop_eps) {
        // 真正归零后才解除 holding —— 下一周期从 ② 分支按新方向起步
        setFromSpeed(0.0, dir_);
        holding_ = false;
      }
      return result();
    }

    // ④ 同向：合速度标量逼近
    const double rate = (tgt_speed >= cur_speed)
      ? std::abs(cfg.accel) : std::abs(cfg.decel);
    const double new_speed = approach(cur_speed, tgt_speed, rate * dt);
    setFromSpeed(new_speed, tgt_dir);
    return result();
  }

  void reset()
  {
    vx_ = 0.0;
    vy_ = 0.0;
    dir_ = 0.0;
    holding_ = false;
  }

  double vx() const {return vx_;}
  double vy() const {return vy_;}
  bool holding() const {return holding_;}

private:
  static double approach(double cur, double tgt, double step)
  {
    if (cur < tgt) {
      return std::min(cur + step, tgt);
    }
    if (cur > tgt) {
      return std::max(cur - step, tgt);
    }
    return tgt;
  }

  void setFromSpeed(double speed, double dir)
  {
    vx_ = speed * std::cos(dir);
    vy_ = speed * std::sin(dir);
    if (speed > 1e-9) {
      dir_ = dir;
    }
  }

  CrabShaped result() const
  {
    CrabShaped out;
    out.vx = vx_;
    out.vy = vy_;
    out.stopped = combinedSpeed(vx_, vy_) < 1e-6;
    return out;
  }

  double vx_{0.0};
  double vy_{0.0};
  double dir_{0.0};
  bool holding_{false};
};

// ------------------------------------------------------------
// 0x02 四轮转角到位判定
// ------------------------------------------------------------
/// 0x02 下四轮同向，期望转角 = 平移方向（车体系 atan2(Vy,Vx)）。
///
/// ★ 2026-10-29 修正：角度必须与【轮速方向】联合判定 ★
/// ------------------------------------------------------------
/// 物理事实（V1.24 / 实车已验）：
///   运动方向 φ（车体系）由 (轮角 α, 轮速符号) 共同决定：
///     · 正转表示：α = φ,       轮速 > 0
///     · 反转表示：α = φ ∓ 180, 轮速 < 0
///   例：φ = +92.4° ⇒ α = −87.6° 且四轮【反转】。
///
/// 旧实现只用 `steerAngleErrorDeg()` 判角度，**注释却写着"相差 180°
/// 是同一方向"** —— 两句自相矛盾：
///   · 对 φ=92.4° 只比角度 ⇒ 永远判不匹配（实测轮角 −87.6°）；
///   · 若简单把误差改成模 180，则 α=−87.6° + 轮速 >0 也会"匹配"，
///     而那时车实际会朝 φ+180 走 —— 这正是不能只改角度的地方。
/// 所以这里返回三个独立结论，由调用方（桥）决定是否放行。
struct CrabWheelMatch
{
  /// 角度是否与某个等效表示相符
  bool angle_ok{false};
  /// 轮速方向是否与所选的等效表示一致
  bool sign_ok{false};
  /// 轮速是否足够大到可以判定方向
  bool sign_known{false};
  /// 命中的是"反转表示"（α = φ−180 且轮速 < 0）
  bool reverse_representation{false};
  /// 角度相符但轮速方向相反 ⇒ 实际会朝相反方向运动，绝不能算到位
  bool angle_only{false};

  bool ok() const {return angle_ok && sign_ok;}
};

/// 角度误差（度，0~180），对 360° 取模
inline double steerAngleErrorDeg(double actual_deg, double desired_deg)
{
  double e = std::fmod(actual_deg - desired_deg + 540.0, 360.0) - 180.0;
  return std::abs(e);
}

inline CrabWheelMatch matchCrabWheel(
  double actual_deg, double desired_deg, double wheel_speed,
  double tol_deg, double speed_eps = 1e-3)
{
  CrabWheelMatch m;
  const double tol = std::abs(tol_deg);
  const bool fwd_angle = steerAngleErrorDeg(actual_deg, desired_deg) <= tol;
  const bool rev_angle = steerAngleErrorDeg(actual_deg, desired_deg - 180.0) <= tol;
  m.sign_known = std::abs(wheel_speed) >= speed_eps;
  m.angle_ok = fwd_angle || rev_angle;

  if (fwd_angle && (!m.sign_known || wheel_speed > 0.0)) {
    m.sign_ok = !m.sign_known || (wheel_speed > 0.0);
    m.reverse_representation = false;
    return m;
  }
  if (rev_angle && (!m.sign_known || wheel_speed < 0.0)) {
    m.sign_ok = !m.sign_known || (wheel_speed < 0.0);
    m.reverse_representation = true;
    return m;
  }
  // 角度对但轮速方向相反（或角度完全不符）
  m.sign_ok = false;
  m.angle_only = m.angle_ok;
  return m;
}

/// 仅角度判定（保留给旧调用方/离线对比；**不可**用于"能否起步"的安全判断）
inline bool steerMatchesCrab(
  double actual_deg, double desired_deg, double tol_deg)
{
  return steerAngleErrorDeg(actual_deg, desired_deg) <= std::abs(tol_deg);
}

/// 90° 横移的期望轮角就是 ±90°，此时 |Vx| 可以接近 0；
/// 该函数只用于日志与判据，不修改任何速度。
inline bool crabNeedsPureLateral(double vx, double vy)
{
  if (combinedSpeed(vx, vy) < 1e-9) {
    return false;
  }
  return std::abs(vx) < 1e-6 && std::abs(vy) > 1e-6;
}

// ------------------------------------------------------------
// 0x02 方向表示（正转 / 反转）—— 2026-10-29 重做（第二版）
// ------------------------------------------------------------
// 物理事实：车体运动方向 φ 与【轮角 α + 轮速符号】是**一组**：
//   正转表示：α = φ,        轮速 > 0
//   反转表示：α = φ ∓ 180,  轮速 < 0
// 两者**运动等价**：φ = 92.2° 时，"α=+92.2°, 轮速>0" 与
// "α=−87.8°, 轮速<0" 让车走**同一个方向**。
//
// ★★ 最重要的一条约束（2026-10-29 复核意见第 1 条）★★
//   本车 0x402 只发 (Vx, Vy, Vz)，**桥没有任何"下发轮角"的能力**：
//   轮角是 VCU 自己按 (Vx,Vy) 解算的。因此在桥里改写 Vx/Vy 并不能
//   "锁住轮向"，只会让车真的走向另一个方向。
//   第一版实现里的 crabClampToRepresentation(92.2°, 前向) = 88.0°
//   就是这类错误：速度大小不变，但运动方向被旋转了 4.2°，Vx 甚至
//   由负变正 ⇒ 车走斜、到点仍留残差，而日志上写着"合速度不变"。
//
//   所以本版**删除了会旋转方向的那一层**。规则改为：
//     · 下发给 0x402 的向量永远等于原始目标向量（只做等比缩放，
//       缩放不改变方向）；
//     · 轮向表示只用来**观测**（记录 VCU 选了什么、切换了几次），
//       绝不反过来修改指令；
//     · 轮角尚未到位（含 VCU 正在换表示）时，沿**原方向**限速蠕行
//       等待；超时则零速并明确报错，而不是偷偷改方向蒙混过去。
//
// ⚠ 为什么不能"保持零次切换"：表示切换是 VCU 的行为，桥无法禁止。
//   迟滞只能减少桥**报告**切换的次数，不能用来替换目标方向。
//   要减少物理摆轮次数，只能靠上游别让 φ 在 ±90° 附近反复抖
//   （即残差本身要干净），而不是靠改指令。

/// 该运动方向在"协议/实测约定"下对应的轮速符号。
/// |φ| <= 90° ⇒ 正转（+1）；|φ| > 90° ⇒ 反转（−1）。
inline int crabRequiredWheelSign(double phi_deg)
{
  return manda_motion::crabNeedsReverse(phi_deg) ? -1 : 1;
}

/// 从【实测轮角 + 实测轮速】反算车的真实运动方向（度，车体系）。
///
/// 这是验证"桥有没有偷偷改方向"的唯一途径：把 0x102/0x101 的实测值
/// 代入这里，结果必须等于下发时的目标方向（在编码精度内）。
/// 单位：α 度，轮速 m/s。
inline double crabRealizedDirectionDeg(
  double alpha_deg, double wheel_speed, double speed_eps = 1e-3,
  bool * sign_known = nullptr)
{
  const bool known = std::abs(wheel_speed) >= std::abs(speed_eps);
  if (sign_known) {
    *sign_known = known;
  }
  double d = manda_motion::normDeg180(alpha_deg);
  if (!known) {
    // 轮速太小无法判向：只能给出角度本身（正转假设），调用方须自行标注
    return d;
  }
  if (wheel_speed < 0.0) {
    d = manda_motion::normDeg180(d + 180.0);
  }
  return d;
}

/// 方向误差（度，0~180）：实测轮态对应的真实运动方向 vs 目标方向。
/// 只要轮角与轮速自洽，无论 VCU 选了哪种表示，这里都应≈0。
inline double crabRealizedDirectionErrorDeg(
  double phi_cmd_deg, double alpha_deg, double wheel_speed,
  double speed_eps = 1e-3)
{
  const double realized = crabRealizedDirectionDeg(
    alpha_deg, wheel_speed, speed_eps);
  return std::abs(manda_motion::normDeg180(realized - phi_cmd_deg));
}

/// 等比缩放（只改大小、不改方向）—— 正常减速必须走这里。
/// k<=0 时返回零向量。
inline void crabScaleSpeed(double vx, double vy, double k,
  double & out_vx, double & out_vy)
{
  if (!(k > 0.0) || !std::isfinite(k)) {
    out_vx = 0.0;
    out_vy = 0.0;
    return;
  }
  out_vx = vx * k;
  out_vy = vy * k;
}

/// 把合速度限制到 max_speed 以内，方向严格不变。
/// 返回是否发生了缩放。
inline bool crabLimitSpeedKeepingDirection(double & vx, double & vy,
  double max_speed)
{
  const double sp = combinedSpeed(vx, vy);
  const double lim = std::abs(max_speed);
  if (!(sp > 1e-9) || sp <= lim) {
    return false;
  }
  const double k = lim / sp;
  vx *= k;
  vy *= k;
  return true;
}

/// 跟踪"当前目标方向需要哪种轮向表示"，**仅用于观测与超时选择**。
///
/// · 绝不修改任何速度指令（本类没有任何输出指令的接口）；
/// · 迟滞只减少**报告**的抖动，不改变行为；
/// · 用 flipCount() 可以把"VCU 在 ±90° 附近反复摆轮"这种真实现象
///   暴露成一条可诊断的告警，而不是靠改指令把它掩盖掉。
class CrabDirLatch
{
public:
  struct Step
  {
    int sign{1};            ///< +1 正转表示 / −1 反转表示
    bool switched{false};   ///< 本拍相对上一拍，所需表示发生了变化
    bool first{false};      ///< 本拍首次建立跟踪
  };

  void reset()
  {
    valid_ = false;
    sign_ = 1;
    flips_ = 0;
  }
  bool latched() const {return valid_;}
  int sign() const {return sign_;}
  /// 自 reset() 以来"所需表示"发生切换的次数（诊断用）
  int flipCount() const {return flips_;}

  /// vx/vy：本拍**原始**目标向量（只读，本函数不会修改它）
  /// allow_reverse：是否允许反向（false 时反转表示不成立，按正转记）
  /// hyst_mps：滞回阈值，Vx 反向且超过它才认为表示真的变了
  Step update(double vx, double vy, bool allow_reverse, double hyst_mps)
  {
    Step s;
    const double sp = combinedSpeed(vx, vy);
    if (!(sp > 1e-9)) {
      // 零向量没有方向：保持上次结论，但不计为切换
      s.sign = sign_;
      return s;
    }
    const double phi = std::atan2(vy, vx) * 180.0 / M_PI;
    int want = crabRequiredWheelSign(phi);
    if (want < 0 && !allow_reverse) {
      // 不允许反向时，|φ|>90 本来就会被方向锥整条拒绝，
      // 这里不做"假装是正转"的转换，只按正转记账。
      want = 1;
    }
    if (!valid_) {
      valid_ = true;
      sign_ = want;
      s.sign = sign_;
      s.first = true;
      return s;
    }
    const double h = std::max(1e-6, std::abs(hyst_mps));
    // 滞回判据用"沿运动方向的分量"：|v|·cos(φ) 即 Vx。
    // 只有 Vx 反号且幅度超过 hyst 才认为表示真的变了，
    // 这样 ±90° 附近的毫米级噪声不会把计数打满。
    const bool want_differs = (want != sign_);
    const bool strong_enough = (want < 0) ? (vx < -h) : (vx > h);
    if (want_differs && strong_enough) {
      sign_ = want;
      s.switched = true;
      ++flips_;
    }
    s.sign = sign_;
    return s;
  }

private:
  bool valid_{false};
  int sign_{1};
  int flips_{0};
};


// ------------------------------------------------------------
// 0x02 入口决策（供 cmdVelCrabCallback 使用，可离线单测）
// ------------------------------------------------------------
// 关键语义（首帧零速必须立刻生效）：
//   收到停止指令的那一帧就要 clear_all=true（清目标 + 清斜坡 + 清待发），
//   不能等第二帧确认，也不能依赖看门狗或 VCU 的 1 秒速度有效期。
struct CrabEntry
{
  bool clear_all{false};       ///< 立即清空目标速度/斜坡/待发值
  bool publish{false};         ///< 本帧是否产生有效的横移目标
  double vx{0.0};
  double vy{0.0};
  bool blocked_reverse{false};
  bool clamped{false};
  /// 方向越界但已吸附到能力边界（仍然下发，方向仍在锥内）
  bool dir_snapped{false};
  /// 吸附时旋转的角度（度，绝对值）
  double dir_snap_deg{0.0};
  /// 方向真正越界且无法吸附（已整条拒绝）
  bool blocked_direction{false};
  bool mode_not_active{false}; ///< 模式未激活：只记意图，不产生运动
};

inline CrabEntry crabEntry(
  double in_vx, double in_vy, const CrabLimits & lim, bool state_active)
{
  CrabEntry out;
  if (!std::isfinite(in_vx) || !std::isfinite(in_vy)) {
    out.clear_all = true;
    return out;
  }
  // 首帧停止：立刻清空
  if (isStopped(in_vx, in_vy, lim.min_moving_speed)) {
    out.clear_all = true;
    return out;
  }
  const CrabShaped shaped = shapeCrabCommand(in_vx, in_vy, lim);
  out.blocked_reverse = shaped.blocked_reverse;
  out.clamped = shaped.clamped_speed;
  out.dir_snapped = shaped.dir_snapped;
  out.dir_snap_deg = shaped.dir_snap_deg;
  out.blocked_direction = shaped.blocked_direction;
  if (shaped.stopped) {
    out.clear_all = true;
    return out;
  }
  if (!state_active) {
    out.mode_not_active = true;
    out.clear_all = true;   // 模式没激活就绝不能留待发值
    return out;
  }
  out.publish = true;
  out.vx = shaped.vx;
  out.vy = shaped.vy;
  return out;
}

// 清除模式切换前的速度缓存。模式切换期间不能把上一执行者的目标
// 带入新的运动模式；专用通道必须在模式确认后重新发送首帧速度。
inline void clearMotionTargetsForTransition(
  float & target_vx, float & target_vy, float & target_vz,
  float & cmd_vx, float & cmd_vy, float & cmd_vz)
{
  target_vx = 0.0f;
  target_vy = 0.0f;
  target_vz = 0.0f;
  cmd_vx = 0.0f;
  cmd_vy = 0.0f;
  cmd_vz = 0.0f;
}

inline void clearMotionTargetsForTransition(
  float & target_vx, float & target_vy, float & target_vz,
  float & cmd_vx, float & cmd_vy, float & cmd_vz,
  double & pending_spin_wz, bool preserve_spin_intent)
{
  clearMotionTargetsForTransition(
    target_vx, target_vy, target_vz, cmd_vx, cmd_vy, cmd_vz);
  if (!preserve_spin_intent) {
    pending_spin_wz = 0.0;
  }
}

struct Nav2CommandClass
{
  bool spin_intent{false};
  bool tiny_residual{false};
};

inline Nav2CommandClass classifyNav2Command(
  double vx, double wz, double vx_epsilon, double wz_enter, bool spin_enabled)
{
  const double abs_vx = std::abs(vx);
  const double abs_wz = std::abs(wz);
  const double vx_eps = std::abs(vx_epsilon);
  const double wz_threshold = std::max(1e-6, std::abs(wz_enter));
  return Nav2CommandClass{
    spin_enabled && abs_vx <= vx_eps && abs_wz >= wz_threshold,
    abs_vx <= vx_eps && abs_wz < wz_threshold};
}

}  // namespace manda_policy

#endif  // MANDA_MOTION_POLICY_H_

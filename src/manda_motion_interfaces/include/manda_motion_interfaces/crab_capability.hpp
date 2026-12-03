// Copyright 2026 manda
//
// 0x02 蟹形（斜移）能力边界 —— 跨包唯一真源
// ------------------------------------------------------------
// 2026-10-27 复核意见（第 2 条）：
//   "你上传的 V1.24 协议明确写着：0x02 斜移模式四轮转角范围为 ±90°。
//    旧源码里的 max_steer_angle=45° 属于另一套阿克曼解算，不能直接
//    当成蟹行的物理上限。"
//
// 这条批评成立。之前的代码把 `max_steer_angle`（阿克曼前轮转角，
// 由 `L/tan(δ)` 解算转弯半径）直接当成蟹形方向锥上限，二者物理含义
// 完全不同：
//   · 阿克曼 δ=45° ⇒ R_min≈0.67 m，是**转弯半径**约束；
//   · 蟹形 φ=90° ⇒ 四轮全部横过来，车沿车体正侧向平移，
//     与转弯半径无关，只受**轮系转角机械限位**约束。
// 协议 V1.24 给的 0x02 轮角范围是 ±90°，所以蟹形方向锥上限应是 90°，
// 而不是 45°。
//
// 但"协议声明"≠"本车已验证"。所以能力分三层表达，避免又一次
// "把文档值当实测值"：
//   ① protocol_deg   —— 协议声明上限（V1.24: 90°）
//   ② verified_deg   —— 实车实测确认过的角度（0 = 尚未标定）
//   ③ allow_unverified —— 未标定时是否仍按协议值放行
//
// 有效上限 = min(protocol, verified)            当 verified > 0
//          = protocol                          当未标定且允许未验证
//          = 0（拒绝一切横移）                   当未标定且不允许未验证
//
// 协调器、crab_to_pose、底盘桥**必须**都用本函数算出的同一个值，
// 否则又会出现"上游认为可行、下游静默截断"。
// 这是纯函数，无 ROS 依赖，可独立单测。

#ifndef MANDA_MOTION_INTERFACES__CRAB_CAPABILITY_HPP_
#define MANDA_MOTION_INTERFACES__CRAB_CAPABILITY_HPP_

#include <algorithm>
#include <cmath>

namespace manda_motion
{

/// 协议 V1.24：0x02 斜移模式四轮转角范围 ±90°
constexpr double kCrabProtocolDirDeg = 90.0;

struct CrabCapability
{
  /// 协议声明上限（度）。默认取 V1.24 的 90°。
  double protocol_deg{kCrabProtocolDirDeg};
  /// 实车实测确认过的上限（度）。0 表示尚未标定。
  double verified_deg{0.0};
  /// 未标定时是否仍然按协议值放行（对应桥的 crab_allow_unverified_start）
  bool allow_unverified{false};

  bool verified() const {return verified_deg > 0.0;}
};

/// 计算三处必须一致使用的有效轮角上限（度）。
/// 返回 0 表示"完全不放开横移"。
inline double effectiveCrabDirDeg(const CrabCapability & cap)
{
  const double proto = std::max(0.0, cap.protocol_deg);
  if (cap.verified()) {
    return std::min(proto, cap.verified_deg);
  }
  return cap.allow_unverified ? proto : 0.0;
}

/// 归一化角度到 (-180, 180]
inline double normDeg180(double d)
{
  while (d > 180.0) {d -= 360.0;}
  while (d <= -180.0) {d += 360.0;}
  return d;
}

/// 车体运动方向 phi（度，相对车头）是否在有效能力内。
///   · 前进分量：|phi| <= limit
///   · 后退分量（Vx<0）：|phi| >= 180 - limit，且必须允许反向
inline bool crabDirAllowed(double phi_deg, double limit_deg,
  bool allow_reverse_vx)
{
  if (limit_deg <= 0.0) {
    return false;                    // 未开放
  }
  const double d = std::abs(normDeg180(phi_deg));
  if (d <= limit_deg + 1e-9) {
    return true;                     // 前进
  }
  if (allow_reverse_vx && d >= 180.0 - limit_deg - 1e-9) {
    return true;                     // 后退
  }
  return false;
}

/// 该方向需要的轮角（度，等效到 ±90 内，带符号）。
/// 对 pure 90° 横移返回 ±90。
inline double crabWheelAngleDeg(double phi_deg)
{
  double d = normDeg180(phi_deg);
  if (d > 90.0) {d -= 180.0;}
  if (d < -90.0) {d += 180.0;}
  return d;
}

/// 该方向是否必须靠负 Vx 才能实现（|phi|>90）
inline bool crabNeedsReverse(double phi_deg)
{
  return std::abs(normDeg180(phi_deg)) > 90.0;
}

/// 允许集合内、离 phi 最近的方向（度，保持符号语义）。
///
/// 允许集合（allow_reverse_vx=false）：|φ| <= limit
/// 允许集合（allow_reverse_vx=true） ：|φ| in [0,limit] ∪ [180-limit,180]
/// 未开放（limit<=0）时原样返回，调用方应自行判定不可执行。
inline double crabNearestAllowedDirDeg(double phi_deg, double limit_deg,
  bool allow_reverse_vx)
{
  const double d = normDeg180(phi_deg);
  const double lim = std::max(0.0, limit_deg);
  if (lim <= 0.0) {
    return d;
  }
  if (std::abs(d) <= lim + 1e-9) {
    return d;
  }
  if (!allow_reverse_vx) {
    return (d > 0.0) ? lim : -lim;
  }
  // 允许后退：取 |φ| 侧的两个端点里更近的那个
  const double a = (d > 0.0) ? lim : -lim;                       // 前锥端点
  const double b = (d > 0.0) ? (180.0 - lim) : (-180.0 + lim);   // 后锥端点
  return (std::abs(d - a) <= std::abs(d - b)) ? a : b;
}

/// 方向吸附：**只**在越界量 <= tol_deg 时把速度向量旋转到能力边界，
/// 合速度大小不变。返回 true 表示发生了吸附。
///
/// 为什么需要（2026-10-28 真机缺陷）：
///   纯 90° 侧向目标在车体系里 bx 只有零点几毫米，TF/AMCL 噪声会让
///   bx 变号，于是 φ 从 +89.9° 跳到 +90.3°。而 90.3° 需要 Vx<0，
///   crab_allow_reverse_vx=false 时整条向量被拒 → 一段本来正确的
///   纯侧移被判成"不可行"。实测就是在 90.3° 上被拒（见
///   ERR_NO_CANDIDATE 日志）。
///
/// 为什么这不是"放宽能力"：
///   · 吸附后方向仍在能力锥**内**，下发给 VCU 的轮角不会超过已验证值；
///   · 越界量 <= tol_deg，位置残差上界 = 行程 · sin(tol_deg)，
///     tol=1.5° 时 0.3 m 行程只差 8 mm，远小于 pos_tol=0.05 m，
///     且闭环每拍都会按剩余误差重算方向，残差会被后续拍吃掉；
///   · 越界超过 tol_deg 时**照旧整条拒绝**，不静默改方向。
inline bool crabSnapDirToCone(double & vx, double & vy, double limit_deg,
  bool allow_reverse_vx, double tol_deg)
{
  const double sp = std::hypot(vx, vy);
  if (!(sp > 1e-9) || !(tol_deg > 0.0)) {
    return false;
  }
  const double phi = std::atan2(vy, vx) * 180.0 / M_PI;
  if (crabDirAllowed(phi, limit_deg, allow_reverse_vx)) {
    return false;                     // 本来就在能力内，不动
  }
  const double target = crabNearestAllowedDirDeg(phi, limit_deg,
      allow_reverse_vx);
  if (std::abs(normDeg180(phi - target)) > tol_deg) {
    return false;                     // 越界太多，不是噪声，拒绝
  }
  const double t = target * M_PI / 180.0;
  vx = sp * std::cos(t);
  vy = sp * std::sin(t);
  return true;
}

}  // namespace manda_motion

#endif  // MANDA_MOTION_INTERFACES__CRAB_CAPABILITY_HPP_

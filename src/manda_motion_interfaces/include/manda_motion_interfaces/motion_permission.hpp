// Copyright 2026 manda
//
// motion_permission — 运动保护（motion_guard）许可的唯一判定口径
// ============================================================
// 为什么需要它（2026-12-02 18:34 现场事故）：
//   航点末端做受控 0x04 旋转时，motion_guard 把这次被命令的旋转
//   误判成“静止时航向漂移 15.9°”，于是锁存并经 lifecycle manager
//   把整个导航栈 PAUSE。
//   随后航点器按 3cm 复测差 3.3cm，发起一次安全蟹行微调：
//     · 底盘桥仍然正常授予了 OWNER_CRAB（token=5）；
//     · 蟹行真的动了几厘米；
//     · 最后因为 /local_costmap/costmap 随 controller_server 去激活而
//       停发，报“运行图已过期，停止横移”而中止。
//   ⇒ 真正的问题有两个：
//     ① 锁存后**没有任何环节禁止新的执行权**（桥只看 owner 空闲）；
//     ② 停止依赖“代价图过期”这种间接超时，信息也误导成地图故障。
//
// 本文件只放纯判定，不依赖 ROS，便于离线单测：
//   · classifyGuardStatusText()  解析 /motion_guard/status 的状态机串
//   · decideGuardPermission()    给出 ALLOW / DENY_* / UNKNOWN
//   · GuardLatchTracker          锁存粘滞：只有 guard 重新给出 READY
//                                （= 人工重启过）才清除
//   · decideCrabAdmission()      “锁存期间收到新蟹行目标”必须拒绝
//
// 注意：UNKNOWN 不等于 ALLOW。调用方必须显式决定：
//   · 底盘桥：UNKNOWN 时按既有兼容行为放行（保证台架/手动调试可用），
//     但**一旦见过 FAULT_LATCHED 就粘滞拒绝**；
//   · 航点/蟹行/旋转：必须拿到 ALLOW，否则拒绝新目标。

#ifndef MANDA_MOTION_INTERFACES__MOTION_PERMISSION_HPP_
#define MANDA_MOTION_INTERFACES__MOTION_PERMISSION_HPP_

#include <cmath>
#include <limits>
#include <string>

namespace manda_motion
{

/// /motion_guard/status 的状态机分类（见 tools/localization_watchdog.py）。
struct GuardStatusKind
{
  bool latched{false};   ///< FAULT_LATCHED：人工确认前禁止任何新目标
  bool ready{false};     ///< READY：已武装且全链路健康
  bool starting{false};  ///< STARTING：启动中尚未武装
  bool fail{false};      ///< FAIL：已武装但存在不健康项
};

/// 解析状态串。空串/未知格式 ⇒ 全部 false（调用方会得到 UNKNOWN）。
inline GuardStatusKind classifyGuardStatusText(const std::string & text)
{
  GuardStatusKind k;
  // 前缀匹配与发布端契约一致：`FAULT_LATCHED: ...` / `READY` /
  // `STARTING: ...` / `FAIL: ...`
  if (text.rfind("FAULT_LATCHED", 0) == 0) {
    k.latched = true;
  } else if (text.rfind("READY", 0) == 0) {
    k.ready = true;
  } else if (text.rfind("STARTING", 0) == 0) {
    k.starting = true;
  } else if (text.rfind("FAIL", 0) == 0) {
    k.fail = true;
  }
  return k;
}

/// 运动许可判定结果
enum class GuardPermission
{
  kUnknown,       ///< 从未收到 / 状态已过期：调用方按自身策略处理
  kAllow,         ///< READY 且新鲜
  kDenyFault,     ///< FAIL 且新鲜：保护未就绪，禁止新运动
  kDenyLatched,   ///< 已锁存：无论如何都禁止（优先级最高）
};

inline const char * guardPermissionName(GuardPermission p)
{
  switch (p) {
    case GuardPermission::kUnknown: return "UNKNOWN";
    case GuardPermission::kAllow: return "ALLOW";
    case GuardPermission::kDenyFault: return "DENY_FAULT";
    case GuardPermission::kDenyLatched: return "DENY_LATCHED";
  }
  return "?";
}

/// 判定输入（全部由订阅/本地粘滞状态提供）
struct GuardSnapshot
{
  /// 本地粘滞锁存：一旦见过 FAULT_LATCHED 就置位，直到 guard 重新 READY
  bool latched{false};
  bool ready{false};
  bool status_seen{false};
  /// /motion_guard/status 的接收龄期（秒）；未知用 infinity
  double status_age_sec{std::numeric_limits<double>::infinity()};
};

/// 许可判定。锁存优先级最高；状态过期一律视为不可知，绝不当作放行。
inline GuardPermission decideGuardPermission(
  const GuardSnapshot & s, double max_status_age_sec = 3.0)
{
  if (s.latched) {
    return GuardPermission::kDenyLatched;
  }
  if (!s.status_seen || !std::isfinite(s.status_age_sec)) {
    return GuardPermission::kUnknown;
  }
  const double limit = (std::isfinite(max_status_age_sec) && max_status_age_sec > 0.0)
    ? max_status_age_sec : 3.0;
  if (s.status_age_sec < 0.0 || s.status_age_sec > limit) {
    return GuardPermission::kUnknown;
  }
  return s.ready ? GuardPermission::kAllow : GuardPermission::kDenyFault;
}

/// 锁存粘滞跟踪器（无 ROS 依赖）。
///
/// 关键语义：
///   · 见到 `FAULT_LATCHED` ⇒ **立刻**置位，且不因后续帧“看起来健康”而清除；
///   · 只有 guard 重新发布 `READY` 才清除 —— 那意味着人工已经重启过
///     导航栈（guard 自身的锁存不会自动解除）。
class GuardLatchTracker
{
public:
  /// @return true 表示本次调用**新进入**锁存（调用方应立即停车）
  bool observe(bool status_seen, const std::string & status_text, bool ready)
  {
    if (!status_seen) {
      return false;
    }
    const auto kind = classifyGuardStatusText(status_text);
    if (kind.latched) {
      const bool was = latched_;
      latched_ = true;
      return !was;
    }
    if (latched_ && kind.ready && ready) {
      latched_ = false;
    }
    return false;
  }

  bool latched() const {return latched_;}
  void reset() {latched_ = false;}

private:
  bool latched_{false};
};

// ============================================================
// 蟹行目标准入（“锁存期间收到新蟹行目标”必须拒绝）
// ============================================================
enum class CrabAdmission
{
  kAccept,
  kRejectLatched,   ///< 运动保护已锁存：拒绝，且不得回退成阿克曼绕行
  kRejectFault,     ///< 保护未就绪（FAIL）
  kRejectManual,    ///< 遥控器接管
  kRejectOwnerBusy, ///< 已有其它执行者
  kRejectDisabled,  ///< 0x02 未启用或能力未标定
};

inline const char * crabAdmissionName(CrabAdmission a)
{
  switch (a) {
    case CrabAdmission::kAccept: return "ACCEPT";
    case CrabAdmission::kRejectLatched: return "REJECT_LATCHED";
    case CrabAdmission::kRejectFault: return "REJECT_FAULT";
    case CrabAdmission::kRejectManual: return "REJECT_MANUAL";
    case CrabAdmission::kRejectOwnerBusy: return "REJECT_OWNER_BUSY";
    case CrabAdmission::kRejectDisabled: return "REJECT_DISABLED";
  }
  return "?";
}

struct CrabAdmissionInput
{
  GuardPermission guard{GuardPermission::kUnknown};
  bool owner_free{true};
  bool crab_enabled{true};
  bool remote_override{false};
};

/// 判定顺序：锁存 → 人工接管 → 保护未就绪 → 能力未开放 → 执行权占用。
/// 先判锁存是刻意的：锁存期间即使执行权空闲、蟹行能力已标定，也不得放行。
inline CrabAdmission decideCrabAdmission(const CrabAdmissionInput & in)
{
  if (in.guard == GuardPermission::kDenyLatched) {
    return CrabAdmission::kRejectLatched;
  }
  if (in.remote_override) {
    return CrabAdmission::kRejectManual;
  }
  if (in.guard == GuardPermission::kDenyFault) {
    return CrabAdmission::kRejectFault;
  }
  if (!in.crab_enabled) {
    return CrabAdmission::kRejectDisabled;
  }
  if (!in.owner_free) {
    return CrabAdmission::kRejectOwnerBusy;
  }
  return CrabAdmission::kAccept;
}

/// 是否属于“己方必须终止、且不得回退成其它运动模式”的拒绝。
inline bool crabAdmissionIsTerminal(CrabAdmission a)
{
  return a == CrabAdmission::kRejectLatched ||
         a == CrabAdmission::kRejectFault ||
         a == CrabAdmission::kRejectManual;
}

}  // namespace manda_motion

#endif  // MANDA_MOTION_INTERFACES__MOTION_PERMISSION_HPP_

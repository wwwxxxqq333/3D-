// Copyright 2026 manda project. MIT.
//
// safe_rotate_search — 恢复旋转的“角度选择”纯逻辑（无 ROS 依赖，可离线单测）
//
// ============================================================
// 为什么需要它
// ============================================================
// 旧行为树的恢复旋转是 <Spin spin_dist="1.570796"> —— 固定 90°，两个方向各一次。
// 现场后果（见 MULTIMODE_NAV_20261026.md 与 2026-11-30 复盘）：
//   · 窄走廊里 90° 转不过去，Spin 直接 Collision Ahead ABORT；
//   · 开阔处又只转到 90°，明明需要 30° 就够，却多转 60°，
//     接着重规划又要把车头掰回来 —— 白白浪费恢复预算。
//
// 本模块只负责一件事：**按“最小改动优先”的顺序给出候选转角**，
// 由调用方逐个做安全性检查（旋转扫掠 / 旋转后路径可行性），
// 选中第一个通过的。它不决定任何阈值，也不碰任何话题。
//
// 设计约束（与任务书第二层一致）：
//   · 不写死 90°、不写死 180°；
//   · 候选按 |转角| 升序，天然“能小转就不大转”；
//   · 同幅值下先试“更靠近目标方位”的方向（避免反向转 180°-ε）；
//   · 候选列表是有限的（外层 RecoveryNode 重试次数也有限），不会无限转圈。
// ============================================================
#ifndef MANDA_CONTROLLER_PLUGINS__SAFE_ROTATE_SEARCH_HPP_
#define MANDA_CONTROLLER_PLUGINS__SAFE_ROTATE_SEARCH_HPP_

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace manda_bt
{

/// 生成候选转角（单位：度，带符号）。
///
/// @param step_deg     相邻候选的幅值步长（度）。<=0 时返回空表。
/// @param max_deg      候选幅值上限（度）。<=0 时返回空表。
/// @param prefer_sign  同幅值下的优先方向：+1 = 先试正向（逆时针），
///                     -1 = 先试反向，0 = 无偏好（先正后负）。
///
/// 顺序示例（step=30, max=150, prefer_sign=+1）：
///   +30, -30, +60, -60, +90, -90, +120, -120, +150, -150
///
/// 说明：不生成 0°，因为“不转”不是恢复动作；调用方若想表示
/// “不需要转”，应在调用前自行判定。
inline std::vector<double> buildRotateCandidates(
  double step_deg, double max_deg, int prefer_sign)
{
  std::vector<double> out;
  if (!(step_deg > 0.0) || !(max_deg > 0.0) ||
    !std::isfinite(step_deg) || !std::isfinite(max_deg))
  {
    return out;
  }

  const int n = static_cast<int>(std::floor(max_deg / step_deg + 1e-9));
  out.reserve(static_cast<std::size_t>(n) * 2);

  const int first_sign = (prefer_sign < 0) ? -1 : 1;
  const int second_sign = -first_sign;

  for (int i = 1; i <= n; ++i) {
    const double mag = step_deg * static_cast<double>(i);
    if (prefer_sign == 0) {
      // 无偏好：先正后负（保持确定性，便于单测）
      out.push_back(+mag);
      out.push_back(-mag);
    } else {
      out.push_back(first_sign * mag);
      out.push_back(second_sign * mag);
    }
  }
  return out;
}

/// 从“到目标方位的航向差”推出优先转向。
/// @param bearing_err_rad  目标方位 - 当前朝向（已归一化到 [-π, π] 更好，
///                         但未归一化也能用：只看符号）。
/// @return +1（正转更接近目标）/ -1 / 0（几乎正对，无偏好）
inline int preferSignFromBearing(double bearing_err_rad, double deadband_rad = 0.087)
{
  if (!std::isfinite(bearing_err_rad)) {
    return 0;
  }
  if (bearing_err_rad > deadband_rad) {
    return +1;
  }
  if (bearing_err_rad < -deadband_rad) {
    return -1;
  }
  return 0;
}

/// 依次尝试候选，返回第一个通过 check 的转角。
///
/// @param candidates   buildRotateCandidates() 的输出
/// @param skip_mask    与 candidates 等长的布尔表；true = 本次跳过
///                     （用于“同一条任务里上一轮已经试过这个角度”）
/// @param check        安全性检查：true = 该转角可行
/// @param out_delta_deg 选中的转角（度，带符号）
/// @param out_index    选中的候选下标；未选中时为 candidates.size()
/// @return 是否选中
template<typename Check>
bool selectRotateDelta(
  const std::vector<double> & candidates,
  const std::vector<bool> & skip_mask,
  Check check,
  double & out_delta_deg,
  std::size_t & out_index)
{
  out_index = candidates.size();
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (i < skip_mask.size() && skip_mask[i]) {
      continue;
    }
    // 浮点 0 已被 buildRotateCandidates 排除，这里再兜一层
    if (std::abs(candidates[i]) < 1e-9) {
      continue;
    }
    if (check(candidates[i])) {
      out_delta_deg = candidates[i];
      out_index = i;
      return true;
    }
  }
  return false;
}

/// 人类可读的候选表，用于日志（现场必须能看出“试了哪些角度”）。
inline std::string rotateCandidatesToString(const std::vector<double> & c)
{
  std::string s;
  char buf[32];
  for (std::size_t i = 0; i < c.size(); ++i) {
    std::snprintf(buf, sizeof(buf), "%+.0f", c[i]);
    if (!s.empty()) {
      s += ",";
    }
    s += buf;
  }
  return s;
}

}  // namespace manda_bt

#endif  // MANDA_CONTROLLER_PLUGINS__SAFE_ROTATE_SEARCH_HPP_

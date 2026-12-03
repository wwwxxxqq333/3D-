// Copyright 2026 manda
//
// 途中进展监督（纯逻辑，无 ROS 依赖，可离线单测）
// ------------------------------------------------------------
// 2026-10-27 被指出的问题：
//   旧判定是
//       oscillating = travelled > max(0.5, 3.0 * max(0.0, best_remaining - rem))
//   其中 best_remaining / rem 都是**到目标的直线距离**。绕障时车必然
//   先远离目标，于是 best_remaining - rem < 0 → max(0.0, …) = 0 →
//   只要累计走过 0.5 m 就判振荡。结果是"正常绕障"被当成故障停车。
//
//   另一个问题是它完全没看**路径是否被重新规划**：重规划后路径长度
//   可能翻倍，用"到目标距离"衡量就会误判失败/成功。
//
// 现在的做法：以**沿执行路径的弧长进度**为核心信号。
//   · 绕障：车仍沿路径前进 → s 增长 → 刷新 best_s → 不触发
//   · 原地来回：s 不增长但 travelled 增长 → 抖动 → 触发
//   · 路径切换：path_version 变化 → 重置基准，给新路径完整观察窗
//   · 旋转阶段：s 天然不变，不能按位移判 → 交给时间上限
//
// 这是纯函数式逻辑，输入是一串采样，输出是"继续/停车重决策"，
// 因此可以在没有机器人、没有 ROS 的情况下用已知场景做回归测试。

#ifndef MANDA_MULTIMODE_NAVIGATION__LEG_SUPERVISOR_HPP_
#define MANDA_MULTIMODE_NAVIGATION__LEG_SUPERVISOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace manda_supervision
{

// ------------------------------------------------------------
// 带累积弧长的折线
// ------------------------------------------------------------
class PathPolyline
{
public:
  struct Projection
  {
    bool valid{false};
    double s{0.0};          // 投影点的累积弧长
    double total{0.0};      // 总长度
    double lateral{0.0};    // 横向偏差（垂直距离）
    double remaining{0.0};  // total - s
  };

  void reset() {xs_.clear(); ys_.clear(); cum_.clear();}

  void add(double x, double y)
  {
    if (!xs_.empty()) {
      const double d = std::hypot(x - xs_.back(), y - ys_.back());
      if (d < 1e-6) {
        return;  // 重复点不入表，避免零长段
      }
      cum_.push_back(cum_.back() + d);
    } else {
      cum_.push_back(0.0);
    }
    xs_.push_back(x);
    ys_.push_back(y);
  }

  bool empty() const {return xs_.size() < 2;}
  std::size_t size() const {return xs_.size();}
  double length() const {return cum_.empty() ? 0.0 : cum_.back();}

  /// 把 (x,y) 投影到折线上，返回最近点的弧长与横向偏差。
  Projection project(double x, double y) const
  {
    Projection out;
    if (empty()) {
      return out;
    }
    out.total = length();
    double best_d2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < xs_.size(); ++i) {
      const double ax = xs_[i - 1], ay = ys_[i - 1];
      const double bx = xs_[i], by = ys_[i];
      const double vx = bx - ax, vy = by - ay;
      const double len2 = vx * vx + vy * vy;
      double t = 0.0;
      if (len2 > 1e-12) {
        t = ((x - ax) * vx + (y - ay) * vy) / len2;
        t = std::clamp(t, 0.0, 1.0);
      }
      const double px = ax + t * vx;
      const double py = ay + t * vy;
      const double d2 = (x - px) * (x - px) + (y - py) * (y - py);
      if (d2 < best_d2) {
        best_d2 = d2;
        out.s = cum_[i - 1] + t * std::sqrt(len2);
        out.lateral = std::sqrt(d2);
        out.valid = true;
      }
    }
    out.remaining = std::max(0.0, out.total - out.s);
    return out;
  }

private:
  std::vector<double> xs_, ys_, cum_;
};

// ------------------------------------------------------------
// 阶段：不同阶段的"进展"含义不同
// ------------------------------------------------------------
enum class LegPhase
{
  DRIVING,   // 沿路径行驶（含倒车/掉头），用弧长进度判定
  CRABBING,  // 横移，位移方向与车头无关，用弧长进度判定
  ROTATING,  // 原地旋转，弧长基本不变，只能靠时间上限
};

inline const char * phaseName(LegPhase p)
{
  switch (p) {
    case LegPhase::DRIVING: return "driving";
    case LegPhase::CRABBING: return "crabbing";
    case LegPhase::ROTATING: return "rotating";
  }
  return "?";
}

// ------------------------------------------------------------
// 配置
// ------------------------------------------------------------
struct SupervisorConfig
{
  /// 弧长进度刷新阈值：超过这个增量才算"真的往前走了"。
  double progress_eps_m{0.08};

  /// 完全无弧长进展的容忍时间。
  double no_progress_sec{8.0};

  /// 抖动判定需要的最小累计位移（太小说明只是慢，不是抖）。
  /// 这个位移统计的区间是"自上次弧长进展以来"，不是全程累计。
  double min_travel_for_jitter_m{1.0};

  /// 允许的最大回退量；超过就开始计时（回退本身不直接判失败）。
  double backtrack_tol_m{0.30};

  /// 车偏离路径的容忍时间；超过认为已不在这条路上执行。
  double off_path_grace_sec{4.0};

  /// 偏离多远算"不在路径上"（横向）。
  double off_path_lateral_m{0.60};

  /// 抖动判定的最低门槛时间比例（相对于 no_progress_sec）。
  /// 例：0.5 表示抖动只要无进展 4 s（8 s 的一半）就可以停。
  double jitter_time_factor{0.5};
};

// ------------------------------------------------------------
// 输入采样 / 输出判决
// ------------------------------------------------------------
struct SupervisorInput
{
  double now{0.0};                  // 单调时钟秒
  double x{0.0};
  double y{0.0};
  int path_version{0};              // 参考路径的版本号（换路径就递增）
  bool projection_valid{false};     // 投影是否可用
  double s{0.0};                    // 沿路径弧长
  double lateral{0.0};              // 横向偏差
  LegPhase phase{LegPhase::DRIVING};
};

enum class SupervisorAction
{
  CONTINUE,
  STOP_REDESIGN,   // 停车并重新决策（不是"失败"，是"换方案"）
};

struct SupervisorVerdict
{
  SupervisorAction action{SupervisorAction::CONTINUE};
  const char * reason{"ok"};
  double no_progress_sec{0.0};
  double travelled_m{0.0};
  double path_gain_m{0.0};   // 本条路径上取得的弧长进展
  double s{0.0};
  double best_s{0.0};

  bool should_stop() const {return action == SupervisorAction::STOP_REDESIGN;}
};

// ------------------------------------------------------------
// 监督器
// ------------------------------------------------------------
class LegSupervisor
{
public:
  explicit LegSupervisor(const SupervisorConfig & cfg = SupervisorConfig())
  : cfg_(cfg) {}

  void setConfig(const SupervisorConfig & cfg) {cfg_ = cfg;}
  const SupervisorConfig & config() const {return cfg_;}

  void reset()
  {
    have_last_ = false;
    path_version_ = -1;
    best_s_ = 0.0;
    best_stamp_ = 0.0;
    travelled_ = 0.0;
    travel_since_progress_ = 0.0;
    path_start_s_ = 0.0;
    off_path_since_ = -1.0;
    backtrack_since_ = -1.0;
    have_clock_ = false;
  }

  SupervisorVerdict update(const SupervisorInput & in)
  {
    SupervisorVerdict v;
    v.s = in.s;
    v.best_s = best_s_;

    // ---- 旋转阶段：弧长天然不变，不能用位移判 ----
    if (in.phase == LegPhase::ROTATING) {
      maybeSwitchPath(in);
      v.reason = "rotating";
      v.best_s = best_s_;
      v.path_gain_m = best_s_ - path_start_s_;
      return v;
    }

    // ---- 路径切换：换基准，给新路径一个完整观察窗 ----
    if (in.path_version != path_version_) {
      path_version_ = in.path_version;
      best_s_ = in.s;
      best_stamp_ = in.now;
      path_start_s_ = in.s;
      travelled_ = 0.0;
      travel_since_progress_ = 0.0;
      off_path_since_ = -1.0;
      backtrack_since_ = -1.0;
      // 位姿历史不清空：位移统计仍然需要上一帧位置
      // （清空会导致切换后第一帧位移记 0，影响不大，但保持连续更稳）
      v.reason = "path-switched";
      v.best_s = best_s_;
      v.path_gain_m = 0.0;
      return v;
    }

    if (!have_clock_) {
      have_clock_ = true;
      best_stamp_ = in.now;
      if (in.projection_valid) {
        best_s_ = in.s;
        path_start_s_ = in.s;
      }
    }

    // ---- 累计位移（相邻采样点的实际移动） ----
    double step = 0.0;
    if (have_last_) {
      step = std::hypot(in.x - last_x_, in.y - last_y_);
      // 单步跳变过大视为定位跳变，不计入 travelled
      if (step < 1.0) {
        travelled_ += step;
      } else {
        step = 0.0;
      }
    }
    last_x_ = in.x;
    last_y_ = in.y;
    have_last_ = true;

    // ---- 投影失败：车不在参考路径附近 ----
    if (!in.projection_valid || in.lateral > cfg_.off_path_lateral_m) {
      if (off_path_since_ < 0.0) {
        off_path_since_ = in.now;
      }
      const double off = in.now - off_path_since_;
      if (off > cfg_.off_path_grace_sec) {
        v.action = SupervisorAction::STOP_REDESIGN;
        v.reason = "off-path";
        v.no_progress_sec = off;
        v.travelled_m = travelled_;
        v.path_gain_m = best_s_ - path_start_s_;
        v.best_s = best_s_;
        return v;
      }
      v.reason = "off-path-grace";
      v.no_progress_sec = in.now - best_stamp_;
      v.travelled_m = travelled_;
      v.path_gain_m = best_s_ - path_start_s_;
      v.best_s = best_s_;
      return v;
    }
    off_path_since_ = -1.0;

    // ---- 真进展：弧长刷新 ----
    if (in.s > best_s_ + cfg_.progress_eps_m) {
      best_s_ = in.s;
      best_stamp_ = in.now;
      backtrack_since_ = -1.0;
      travel_since_progress_ = 0.0;
      v.no_progress_sec = 0.0;
      v.travelled_m = travelled_;
      v.path_gain_m = best_s_ - path_start_s_;
      v.best_s = best_s_;
      v.reason = "progress";
      return v;
    }

    // ---- 没刷新弧长：把这段位移记入"无进展位移" ----
    travel_since_progress_ += step;

    // ---- 回退：弧长比历史最好值小很多 ----
    if (in.s < best_s_ - cfg_.backtrack_tol_m) {
      if (backtrack_since_ < 0.0) {
        backtrack_since_ = in.now;
      }
    } else {
      backtrack_since_ = -1.0;
    }

    const double no_prog = in.now - best_stamp_;
    const double gain = best_s_ - path_start_s_;

    // ---- 抖动：弧长没刷新，但车一直在动 ----
    // 这里**不能**用"总 gain 很小"当条件：来回摆动时第一个正向单程
    // 就会把 best_s 顶上去（例如摆 0.6 m），gain 从此固定在 0.6 m，
    // "gain 小"就永远不成立，抖动也就永远报不出来。
    // 正确信号是"自上次弧长进展以来累积的位移"：绕障时它被反复清零，
    // 原地打转时它一路涨上去。
    const bool jitter = travel_since_progress_ > cfg_.min_travel_for_jitter_m;

    // ---- 长时间回退也算停 ----
    const bool stuck_backtrack =
      (backtrack_since_ >= 0.0) &&
      (in.now - backtrack_since_ > cfg_.no_progress_sec);

    // 判定顺序：先报"更具体"的原因。
    // 抖动比"单纯没进展"信息量大（它说明车在动但位移没转成推进），
    // 旧逻辑里这种情况会被笼统报成 no-progress，日志看不出问题性质。
    if (jitter && no_prog > cfg_.no_progress_sec * cfg_.jitter_time_factor) {
      v.action = SupervisorAction::STOP_REDESIGN;
      v.reason = "jitter";
      v.no_progress_sec = no_prog;
      v.travelled_m = travelled_;
      v.path_gain_m = gain;
      v.best_s = best_s_;
      return v;
    }
    if (stuck_backtrack) {
      v.action = SupervisorAction::STOP_REDESIGN;
      v.reason = "backtrack";
      v.no_progress_sec = no_prog;
      v.travelled_m = travelled_;
      v.path_gain_m = gain;
      v.best_s = best_s_;
      return v;
    }
    if (no_prog > cfg_.no_progress_sec) {
      v.action = SupervisorAction::STOP_REDESIGN;
      v.reason = "no-progress";
      v.no_progress_sec = no_prog;
      v.travelled_m = travelled_;
      v.path_gain_m = gain;
      v.best_s = best_s_;
      return v;
    }

    v.reason = jitter ? "jitter-pending" : "stalled";
    v.no_progress_sec = no_prog;
    v.travelled_m = travelled_;
    v.path_gain_m = gain;
    v.best_s = best_s_;
    return v;
  }

  // 只读状态（供日志/测试）
  int pathVersion() const {return path_version_;}
  double bestS() const {return best_s_;}
  double travelled() const {return travelled_;}
  double travelSinceProgress() const {return travel_since_progress_;}
  double pathGain() const {return best_s_ - path_start_s_;}

private:
  void maybeSwitchPath(const SupervisorInput & in)
  {
    if (in.path_version != path_version_) {
      path_version_ = in.path_version;
      best_s_ = in.s;
      best_stamp_ = in.now;
      path_start_s_ = in.s;
      travelled_ = 0.0;
      travel_since_progress_ = 0.0;
      off_path_since_ = -1.0;
      backtrack_since_ = -1.0;
      if (!have_clock_) {
        have_clock_ = true;
      }
    }
  }

  SupervisorConfig cfg_;
  bool have_clock_{false};
  bool have_last_{false};
  double last_x_{0.0}, last_y_{0.0};
  int path_version_{-1};
  double best_s_{0.0};
  double path_start_s_{0.0};
  double best_stamp_{0.0};
  double travelled_{0.0};
  double travel_since_progress_{0.0};
  double off_path_since_{-1.0};
  double backtrack_since_{-1.0};
};

}  // namespace manda_supervision

#endif  // MANDA_MULTIMODE_NAVIGATION__LEG_SUPERVISOR_HPP_

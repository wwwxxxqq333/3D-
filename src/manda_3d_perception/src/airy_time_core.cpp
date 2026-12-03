// Copyright 2026 manda project. MIT.
#include "manda_3d_perception/airy_time_core.hpp"

#include <cmath>
#include <limits>

namespace manda_3d_perception
{

FrameTimeResult computeFrameTime(
  const double * abs_time,
  const std::uint8_t * xyz_valid,
  std::size_t n,
  double max_span_sec,
  bool require_monotonic,
  double mono_tolerance_sec,
  bool emit_only_valid)
{
  FrameTimeResult r;
  r.n_total = n;

  if (abs_time == nullptr || n == 0) {
    r.reason = "empty frame (n==0) or null time array";
    return r;
  }

  // ---- 1) 统计有限时间戳，并分别求「有效点」与「全部有限点」的极值 ----
  double t_min_valid = std::numeric_limits<double>::infinity();
  double t_min_all = std::numeric_limits<double>::infinity();
  std::size_t n_valid = 0;
  std::size_t n_finite = 0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = abs_time[i];
    if (!std::isfinite(t)) {
      continue;
    }
    ++n_finite;
    if (t < t_min_all) {
      t_min_all = t;
    }
    const bool v = (xyz_valid == nullptr) ? true : (xyz_valid[i] != 0u);
    if (v) {
      ++n_valid;
      if (t < t_min_valid) {
        t_min_valid = t;
      }
    }
  }

  r.n_time_finite = n_finite;
  r.n_xyz_valid = n_valid;

  if (n_finite == 0) {
    r.reason = "no finite per-point timestamp (time field missing or all NaN)";
    return r;
  }

  // ---- 2) 决定 t0 ----
  // ★ t0 必须覆盖「实际会被输出的全部点」：
  //   · emit_only_valid=true  → 输出只有有效点，t0 取有效点最小值即可
  //   · emit_only_valid=false → 无效点也会被输出，t0 必须取全体有限点最小值，
  //     否则那些更早的无效点会得到负的相对时间（下游会当成异常帧）
  double t0;
  const bool can_use_valid = (n_valid > 0) && std::isfinite(t_min_valid);
  if (emit_only_valid && can_use_valid) {
    t0 = t_min_valid;
    r.t0_from_valid_only = true;
  } else {
    t0 = t_min_all;
    r.t0_from_valid_only = false;
  }
  r.t0 = t0;

  // ---- 3) 检查单调性 / 负相对时间 / 帧内跨度 ----
  bool mono = true;
  std::size_t n_neg = 0;
  std::size_t n_regress = 0;
  double max_regress = 0.0;
  double t_max = -std::numeric_limits<double>::infinity();
  double prev = -std::numeric_limits<double>::infinity();
  std::size_t used = 0;
  const double tol = (mono_tolerance_sec > 0.0) ? mono_tolerance_sec : 0.0;

  std::size_t n_neg_invalid = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const double t = abs_time[i];
    if (!std::isfinite(t)) {
      continue;
    }
    const bool v = (xyz_valid == nullptr) ? true : (xyz_valid[i] != 0u);
    // 只统计「会被输出」的点：emit_only_valid 时跳过无效点，
    // 与 t0 的选择保持一致（两者必须同集合，否则会造出负相对时间）。
    if (emit_only_valid && !v) {
      continue;
    }
    ++used;
    const double rel = t - t0;   // double 域相减
    if (rel < 0.0) {
      ++n_neg;
      if (!v) {
        ++n_neg_invalid;
      }
    }
    if (rel > t_max) {
      t_max = rel;
    }
    if (std::isfinite(prev)) {
      const double reg = prev - t;
      if (reg > 0.0) {
        ++n_regress;
        if (reg > max_regress) {
          max_regress = reg;
        }
        // 超过容差的逆序才算“真正破坏单调性”
        if (reg > tol) {
          mono = false;
        }
      }
    }
    prev = t;
  }

  r.n_used_for_t0 = used;
  r.n_negative_rel_invalid = n_neg_invalid;
  r.n_negative_rel = n_neg;
  r.n_regress = n_regress;
  r.max_regress = max_regress;
  r.monotonic = mono;
  r.t_span = (std::isfinite(t_max) && t_max > 0.0) ? t_max : 0.0;

  if (n_neg > 0) {
    r.reason = "negative relative time encountered (t0 selection bug or time regression)";
    return r;
  }
  if (require_monotonic && !mono) {
    r.reason = "per-point timestamp is not monotonic non-decreasing";
    return r;
  }
  if (max_span_sec > 0.0 && r.t_span > max_span_sec) {
    r.reason = "frame time span exceeds limit";
    return r;
  }

  r.ok = true;
  return r;
}

bool floatRelativePrecisionOk(double t_span_sec, double * worst_ulp)
{
  // float32 有 24 位有效位；在 [0, t_span] 内，ulp 最大出现在 t_span 附近。
  float f = static_cast<float>(t_span_sec);
  double ulp = static_cast<double>(std::nextafter(f, std::numeric_limits<float>::infinity())) -
    static_cast<double>(f);
  if (worst_ulp != nullptr) {
    *worst_ulp = ulp;
  }
  if (ulp <= 0.0) {
    return false;
  }
  // 判据：一个 ulp 必须远小于 1 ms 的时间分辨率要求（取 1e-5 s = 10 us）。
  return ulp < 1.0e-5;
}

bool timeRegressed(double prev_t0, double cur_t0, double eps)
{
  if (!std::isfinite(prev_t0) || !std::isfinite(cur_t0)) {
    return false;
  }
  if (eps < 0.0) {
    eps = 0.0;
  }
  return cur_t0 < (prev_t0 - eps);
}

double decideHeaderStamp(StampMode mode, double t0, double host_now)
{
  return (mode == StampMode::kHost) ? host_now : t0;
}

bool clockBaseMismatch(double t0, double host_now)
{
  if (!std::isfinite(t0) || !std::isfinite(host_now)) {
    return false;
  }
  return std::fabs(t0 - host_now) > 1.0e6;
}

}  // namespace manda_3d_perception

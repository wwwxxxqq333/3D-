// Copyright 2026 manda project. MIT.
//
// 纯逻辑：从 Airy 逐点绝对时间戳计算帧起始时间与相对时间。
// 不依赖 rclcpp，可单独 gtest。
//
// 设计要点（对应阶段 1 书面方案 §4）：
//   1. 绝对时间一律用 double 参与运算，**禁止先把绝对时间转 float 再相减**。
//   2. t0 取「该帧最早有效采样时间」：优先用 xyz 有效点；无有效点时回退全体
//      有限时间戳的 min（并在结果里标注）。
//   3. 相对时间 = (double)abs - (double)t0，最后一步才收紧为 float。
//   4. 不填零伪造时间：全部时间戳非法时返回失败。
//   5. 时间回退 / 跨度异常 / 单调性破坏 都明确报告，由调用方决定拒绝。

#ifndef MANDA_3D_PERCEPTION__AIRY_TIME_CORE_HPP_
#define MANDA_3D_PERCEPTION__AIRY_TIME_CORE_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace manda_3d_perception
{

/// header.stamp 的取值来源。
enum class StampMode : std::uint8_t
{
  /// 与 t0 一致（雷达时间基）。方案 §4.5 的默认要求。
  kLidar = 0,
  /// 用主机 now()。用于雷达时钟与主机时钟不同基、需要与 IMU 对齐的场合。
  kHost = 1,
};

/// 单帧时间分析结果。
struct FrameTimeResult
{
  bool ok = false;             ///< false 表示该帧应被拒绝
  std::string reason;          ///< ok=false 时的原因；ok=true 时为空

  double t0 = 0.0;             ///< 帧起始绝对时间（雷达时间基，秒）
  double t_span = 0.0;         ///< 帧内最大相对时间（秒）
  bool monotonic = true;       ///< 逐点绝对时间是否单调不减
  bool t0_from_valid_only = true;  ///< t0 是否由 xyz 有效点决定

  std::size_t n_total = 0;         ///< 输入点数
  std::size_t n_time_finite = 0;   ///< 时间戳有限的点数
  std::size_t n_xyz_valid = 0;     ///< xyz 有效（有限且非全零）的点数
  std::size_t n_used_for_t0 = 0;   ///< 参与求 t0 的样本数
  std::size_t n_negative_rel = 0;  ///< 相对时间为负的点数（应为 0）
  std::size_t n_negative_rel_invalid = 0;  ///< 其中来自 xyz 无效点的数量
  std::size_t n_regress = 0;       ///< 逆序次数（前一点时间 > 当前点）
  double max_regress = 0.0;        ///< 最大逆序幅度（秒）
};

/// 分析一帧的时间戳。
///
/// @param abs_time  逐点绝对时间（秒），长度 n；可含 NaN。
/// @param xyz_valid 逐点 xyz 是否有效（非 0 = 有效），长度 n；
///                  可为 nullptr（视同全部有效）。用 uint8_t 而非 bool，
///                  便于以 std::vector<uint8_t> 直接传入。
/// @param n         点数。
/// @param max_span_sec 允许的帧内最大跨度（秒），超出判为异常帧；<=0 表示不检查。
/// @param require_monotonic 是否要求逐点时间单调不减。
/// @param mono_tolerance_sec 单调性容差（秒）。逆序幅度不超过该值视为无妨；
///        Airy 在每 10 帧中那 1 帧（带 32° 缺口）会在 ring 95->0 交界处
///        出现 1 处约 97 us 的逆序，属固件正常现象，需用容差放行。
/// @param emit_only_valid **关键**：为 true 表示下游只会输出 xyz 有效点
///        （drop_xyz_invalid=true），此时 t0 与负值/单调检查都只看有效点；
///        为 false 表示无效点也会被一并输出，因此 t0 必须取「全体有限点」的
///        最小值，否则被输出的无效点会拿到负的相对时间。
///
///        ★ 2026-11-11 七轮修正：旧实现固定 t0=min(有效点) 但负值检查遍历
///        全体有限点，两者集合不一致 ⇒ 只要某个 xyz 无效点时间更早，整帧就
///        被判 "negative relative time" 拒绝。实测该误拒丢掉约 16% 的帧
///        （/Odometry 从 10 Hz 掉到 8.2 Hz）。adapter 默认
///        drop_xyz_invalid=false，故必须传 false。
FrameTimeResult computeFrameTime(
  const double * abs_time,
  const std::uint8_t * xyz_valid,
  std::size_t n,
  double max_span_sec,
  bool require_monotonic,
  double mono_tolerance_sec = 0.0,
  bool emit_only_valid = false);

/// 计算相对时间（秒）。
///
/// 关键：接收 double 绝对时间与 double t0，先在 double 域相减，再收紧为 float。
/// 这样即使绝对时间达到 1.8e9 s，也能保住微秒级帧内分辨率。
inline float relativeSeconds(double abs_time, double t0)
{
  return static_cast<float>(abs_time - t0);
}

/// 检查 float32 相对时间在该帧内是否还有足够分辨率。
///
/// 只有当「一个 float32 ulp 相对于帧内跨度」小到可用时才返回 true。
/// @param worst_ulp 返回一个 ulp 对应的秒数（最大预期值），便于日志记录。
bool floatRelativePrecisionOk(double t_span_sec, double * worst_ulp);

/// 判断帧间是否发生时间回退。
/// 允许 eps 秒的抖动；返回 true 表示 cur 早于 prev - eps（异常）。
bool timeRegressed(double prev_t0, double cur_t0, double eps);

/// 计算 header.stamp。
/// @param mode kLidar -> 返回 t0；kHost -> 返回 host_now
double decideHeaderStamp(StampMode mode, double t0, double host_now);

/// 判断绝对时间基是否明显不是主机时钟（例如雷达内部计时）。
/// 阈值 abs(t0 - host_now) > 1e6 s（约 11.6 天）。
bool clockBaseMismatch(double t0, double host_now);

}  // namespace manda_3d_perception

#endif  // MANDA_3D_PERCEPTION__AIRY_TIME_CORE_HPP_

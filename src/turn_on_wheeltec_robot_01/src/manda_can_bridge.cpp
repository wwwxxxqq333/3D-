#include "turn_on_wheeltec_robot_01/manda_can_bridge.h"

#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <cstring>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <limits>
#include <algorithm>
// manda V2.11: 单实例锁 (flock) —— 防止两个底盘节点同时抢 can0
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

// ============================================================
// manda V2.06: steady_clock 当前毫秒数
//   watchdog 的心跳时间戳用它而非 rclcpp::Time:
//   - 不受 ROS 时钟源/仿真时间影响 (协议与看门狗计时必须单调)
//   - 存成 int64 毫秒后可用 std::atomic, 消除 cmd 回调与定时器之间的数据竞争
// ============================================================
int64_t MandaCanBridge::steadyNowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ============================================================
// manda V2.11: 单实例锁 (防两个底盘节点抢同一条 CAN 总线)
// ------------------------------------------------------------
// 事故背景见头文件说明: 两个 chassis_bridge_node 同时发 0x402,
// 一个发停车帧、一个发速度帧, VCU 在两者间跳变 → 车一顿一顿。
//
// 实现要点:
//   - 锁文件 /tmp/manda_chassis_bridge_<can_dev>.lock, 按设备名区分;
//   - flock(LOCK_EX|LOCK_NB) 非阻塞独占锁, 第二个实例立刻失败;
//   - 锁随进程消亡 (含 kill -9) 由内核自动释放,
//     因此 /tmp 里残留的锁文件不会造成"永久起不来";
//   - 失败时抛 std::runtime_error, 并由 main 捕获后以非零码退出,
//     使 launch 能立即报错而不是静默产生"两个驱动源"。
// ============================================================
bool MandaCanBridge::acquireSingletonLock(const std::string & can_dev) {
    singleton_lock_path_ = "/tmp/manda_chassis_bridge_" + can_dev + ".lock";

    singleton_lock_fd_ = ::open(
        singleton_lock_path_.c_str(), O_CREAT | O_RDWR, 0644);
    if (singleton_lock_fd_ < 0) {
        RCLCPP_ERROR(this->get_logger(),
            "单实例锁: 无法打开锁文件 %s (errno=%d: %s)",
            singleton_lock_path_.c_str(), errno, std::strerror(errno));
        return false;
    }

    if (::flock(singleton_lock_fd_, LOCK_EX | LOCK_NB) != 0) {
        const int saved_errno = errno;
        ::close(singleton_lock_fd_);
        singleton_lock_fd_ = -1;

        RCLCPP_FATAL(this->get_logger(),
            "另一个 chassis_bridge_node 已独占 %s, 拒绝启动!",
            can_dev.c_str());
        RCLCPP_FATAL(this->get_logger(),
            "两个底盘节点会同时发 0x402 (一个停车/一个给速), "
            "VCU 在两者间跳变 → 车辆一顿一顿、左右摇摆。");
        RCLCPP_FATAL(this->get_logger(),
            "排查: pgrep -af '[c]hassis_bridge_node'  (应只有 1 个); "
            "残留请执行 bash kill_all.sh");
        RCLCPP_FATAL(this->get_logger(),
            "锁文件 %s (errno=%d: %s) —— 该文件可安全删除, "
            "锁本身由内核随进程释放。",
            singleton_lock_path_.c_str(), saved_errno, std::strerror(saved_errno));
        return false;
    }

    // 写入自己的 PID, 便于事后排查"上次是谁占着锁"
    if (::ftruncate(singleton_lock_fd_, 0) == 0) {
        const std::string pid_str = std::to_string(::getpid()) + "\n";
        ssize_t ignored = ::write(singleton_lock_fd_, pid_str.c_str(), pid_str.size());
        (void)ignored;
    }

    RCLCPP_INFO(this->get_logger(),
        "单实例锁已获取: %s (pid=%d)",
        singleton_lock_path_.c_str(), static_cast<int>(::getpid()));
    return true;
}

void MandaCanBridge::releaseSingletonLock() {
    if (singleton_lock_fd_ >= 0) {
        ::flock(singleton_lock_fd_, LOCK_UN);
        ::close(singleton_lock_fd_);
        singleton_lock_fd_ = -1;
    }
}

// ============================================================
// 构造函数: 声明参数、激活 CAN、初始化收发
// ============================================================
MandaCanBridge::MandaCanBridge()
    : Node("manda_can_bridge") {
    // ---- 声明参数 ----
    this->declare_parameter("car_model", "manda_4wid_4wis_native_front_rear_ackermann");
    this->declare_parameter("can_device", "can0");
    this->declare_parameter("bitrate", 500000);
    this->declare_parameter("use_system_can_setup", true);
    this->declare_parameter("wheel_base_x", 0.24);
    this->declare_parameter("wheel_base_y", 0.19);
    this->declare_parameter("wheel_radius", 0.10);
    // 旧 0x08 逐轮控制的几何限制: 保留声明仅为兼容历史 yaml,
    // V2.08 正常运行路径 (0x01) 不再使用 —— 四轮转角/轮速由 VCU 解算。
    this->declare_parameter("max_steer_angle", 35.0);
    this->declare_parameter("max_wheel_speed", 2.0);

    // ---- manda V2.08: 整车运动限制 (0x01 模式下由上位机保证) ----
    // 0x01 的四轮解算已交给 VCU, 上位机只负责: 速度上限 / 加速度斜坡 /
    // 曲率约束 (R = |Vx|/|Vz| >= native_min_turning_radius) / 倒车门。
    this->declare_parameter("native_min_turning_radius", 1.0);  // m
    this->declare_parameter("max_forward_speed", 0.15);         // m/s
    this->declare_parameter("max_reverse_speed", 0.08);         // m/s
    this->declare_parameter("max_angular_vel", 0.20);           // rad/s
    this->declare_parameter("max_linear_accel", 0.15);          // m/s² 下发前斜坡
    this->declare_parameter("max_angular_accel", 0.30);         // rad/s² 下发前斜坡
    // manda V2.17: 最低行驶速度 —— 取代原 spin_vx_threshold_ (已删除)
    //   |Vx| < min_moving_speed  → Vx=0 且 Vz=0 (不允许只转不走)
    //   |Vx| >= min_moving_speed → |Vz| <= |Vx|/R_min (走圆弧拐弯)
    this->declare_parameter("min_moving_speed", 0.005);         // m/s

    this->declare_parameter("velocity_loop_hz", 10.0);
    this->declare_parameter("watchdog_timeout", 0.5);
    this->declare_parameter("odom_frame_id", "odom_combined");
    this->declare_parameter("base_frame_id", "base_footprint");
    this->declare_parameter("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter("odom_topic", "/odom_wheel");
    this->declare_parameter("battery_topic", "/battery_state");
    this->declare_parameter("joint_state_topic", "/joint_states");
    // 倒车安全门: 默认禁止倒车; 当前由原地旋转恢复方向
    this->declare_parameter("allow_reverse", false);

    // ---- manda V2.19: 分模式 vz 标度修正 ----
    // V2.08 曾在 0x08 (前轮转向 + 后轮锁直) 下标出单一系数 1.84,
    //   换到 0x01 官方运动学后该值很可能失效。
    //   0x01 初始按协议单位取 1.0, 待重新标定后再填实测值。
    //   0x04 原地旋转使用独立的目标角速度限幅，不复用该标度参数。
    this->declare_parameter("vz_scale_mode_01", 1.0);
    this->declare_parameter("vz_scale_mode_08", 1.84);  // 仅 LEGACY 回退参考

    // ★ 2026-11-24: 0x104 里程计积分的 dt 上限（秒）。
    //   0 = 关闭钳位（完全旧行为）；默认 0.20 s 只拦真正的接收停顿。
    //   详见 0x104 处理块内的说明：不钳位会把一帧速度外推到整段停顿上，
    //   在高 CPU 负载或 CAN 接收阻塞时造成位置/航向跳变。
    this->declare_parameter("odom_max_dt", 0.20);

    // ============================================================
    // ★ 2026-12-01：CAN 接收断流看门狗参数 ★
    // ------------------------------------------------------------
    //   can_rx_timeout_ms: 超过这么久没收到**任何** CAN 帧 ⇒ 判断流。
    //     底盘待机时也持续广播 0x100/0x101（20~50 Hz），0.5 s 静默已
    //     远大于正常间隔；正常调度抖动不会触发。
    //   can_rx_recover_ms: 静默这么久 ⇒ 认为 socket 的 RX 通道已失效
    //     （PCAN 重新枚举后 ifindex 可能不变，IFF_UP 也正常，但内核
    //      已经把这颗 socket 从接收链上摘掉了）。此时只重建 socket，
    //      不重跑 `ip link`（避免 sudo 卡住）。
    // ============================================================
    this->declare_parameter("can_rx_timeout_ms", 500.0);
    this->declare_parameter("can_rx_recover_ms", 3000.0);

    // ============================================================
    // manda V2.19: 0x04 原地自旋参数
    // ------------------------------------------------------------
    // VCU 不会因 "Vx≈0 且 Vz≠0" 自动进入 0x04；桥必须显式切换模式。
    // spin_* 参数控制纯旋转意图的识别、防抖和角速度限幅。
    //
    // ⚠ 这两个是**活参数**, 负责 0x01/0x04 切换时序:
    //   sendModeSwitch() / updateMotionStateMachine() 仍在用它们保证
    //   "0x401 前后 >= 250ms 完全静默" (协议硬性要求)。
    //   2026-09-17 事故: 清理 spin_* 时误删了这两个 declare_parameter,
    //   而下方读取代码与 manda_param.yaml 都还在 —— 于是启动即抛
    //   "[FATAL] 启动失败: mode_switch_silence_ms" 并 exit 1,
    //   底盘桥根本没起来 → /cmd_vel 订阅者=0 → 给点后车不动。
    //   (教训: 删参数要连带删干净"声明+读取+yaml"三处, 留一处就炸)
    // ============================================================
    this->declare_parameter("mode_switch_silence_ms", 250.0);   // ms (协议要求 200ms)
    this->declare_parameter("mode_switch_timeout_ms", 1500.0);  // ms

    // ============================================================
    // ★ 2026-09-28: 0x04 原地自旋相关参数 ★
    // ------------------------------------------------------------
    // enable_spin_mode 默认为 false —— 即使新代码存在问题, 首次启动
    //   仍保持原来的纯 0x01 行为, 确认稳定后再手动改为 true。
    // ⚠ 与 mode_switch_silence_ms / mode_switch_timeout_ms 的关系:
    //   那两个是【已存在】的静默/超时参数, 本段不重复声明, 直接复用,
    //   避免 "声明+读取+yaml 三处留一处就炸" 的历史事故重演。
    // ============================================================
    this->declare_parameter("enable_spin_mode", false);
    this->declare_parameter("spin_vx_epsilon", 0.002);          // m/s
    this->declare_parameter("spin_wz_enter", 0.05);             // rad/s
    this->declare_parameter("spin_wz_exit", 0.002);             // rad/s
    this->declare_parameter("spin_enter_confirm_frames", 3);
    // ⚠ 已废弃：仅保留为"保持窗口下限"的保护（见读取处说明）。
    //   真正控制"零速多久才认定旋转结束"的是 spin_zero_hold_sec。
    this->declare_parameter("spin_exit_confirm_frames", 2);
    // ★ 2026-10-29：0x04 保持/新鲜度/硬超时 ★
    //   spin_zero_hold_sec: 零速保持窗口。必须 > 一次模式切换耗时
    //     （停稳 400 + 静默 250 + 确认 ~300 ≈ 0.95 s），取 1.5 s。
    //     太小（旧值相当于 0.1 s）会导致"切进切出"死循环，
    //     实测一次导航目标内进出 5 次、净转角≈0 → 进度检查判死。
    //   spin_cmd_fresh_sec: 切换期间缓存的 wz 在确认 0x04 后还能用多久。
    //     超过就作废保持零速，避免朝 1 秒前的方向转。
    //   spin_max_duration_sec: 单次 0x04 硬超时，防"原地一直摆"被当进展。
    this->declare_parameter("spin_zero_hold_sec", 1.5);         // s
    this->declare_parameter("spin_cmd_fresh_sec", 0.35);        // s
    this->declare_parameter("spin_max_duration_sec", 60.0);     // s
    this->declare_parameter("max_spin_angular_vel", 0.20);      // rad/s
    this->declare_parameter("cmd_vel_timeout", 0.30);           // s

    // ============================================================
    // ★ 2026-10-26: 0x02 斜移/横移 与 执行权仲裁参数 ★
    // ------------------------------------------------------------
    // enable_crab_mode 默认 false —— 未启用时：
    //   · RequestMotionMode(0x02) 被拒绝
    //   · /cmd_vel_crab 被忽略
    //   系统行为与改造前完全一致（可用 ros2 param set 在线打开）。
    // ============================================================
    this->declare_parameter("enable_crab_mode", false);
    this->declare_parameter("cmd_vel_crab_topic", "/cmd_vel_crab");
    // ★ 2026-10-29：自研 Spin 的独立速度入口 ★
    //   不再靠"数值像不像纯旋转"猜测来源，而是给它独立话题 + 独立执行权
    //   (OWNER_SPIN)。独占期间 /cmd_vel（Nav2 / 平滑器）全部丢弃，
    //   持有者自己的零速立即生效。
    this->declare_parameter("cmd_vel_spin_topic", "/cmd_vel_spin");
    // 合速度/单轴限幅（首轮仅作待标定起点，现场按定位精度与制动距离调整）
    this->declare_parameter("crab_max_speed", 0.05);            // m/s 合速度
    this->declare_parameter("crab_max_vx", 0.10);               // m/s
    this->declare_parameter("crab_max_vy", 0.08);               // m/s
    this->declare_parameter("crab_min_moving_speed", 0.005);    // m/s
    this->declare_parameter("crab_max_accel", 0.05);            // m/s²
    this->declare_parameter("crab_max_decel", 0.05);            // m/s²
    this->declare_parameter("crab_max_dir_change_deg", 30.0);   // 超过先减速到 0
    this->declare_parameter("crab_allow_reverse_vx", false);    // 独立于 allow_reverse
    // ---- 蟹形轮角能力（与阿克曼 max_steer_angle 严格分开）----
    // 协议 V1.24：0x02 斜移模式四轮转角范围 ±90°。
    // 阿克曼的 max_steer_angle=45° 是前轮转角，决定 R=L/tan(δ)，
    // 与蟹形四轮同向摆角不是同一回事，**不能互相代替**。
    this->declare_parameter("crab_max_dir_deg", 90.0);         // 协议声明上限
    this->declare_parameter("crab_dir_verified_deg", 0.0);     // 实车实测上限，0=未标定
    // 方向吸附容差（度）：越界量不超过它时把方向旋到能力边界（仍在锥内），
    // 超过才整条拒绝。本车锥恰为 ±90°，纯侧移前向分量受 TF 噪声影响在
    // 0 附近变号，方向会从 +89.9° 跳到 +90.3°，不吸附就整段作废。
    this->declare_parameter("crab_dir_snap_tol_deg", 1.5);
    this->declare_parameter("crab_steer_tol_deg", 5.0);
    // 0x02 等轮角就位（2026-10-29 第二版）
    //   运动方向 φ 跨过 ±90° 时，等效四轮转角 α = φ∓180 会突变约 180°。
    //   桥无法下发轮角（0x402 只有 Vx/Vy/Vz），所以只能：
    //     · 沿**原方向**降到 crab_resteer_speed 蠕行，给 VCU 一个方向去摆轮；
    //     · 用 matchCrabWheel 判"是否已运动等价就位"（两种表示都接受）；
    //     · 超过 crab_resteer_timeout_ms 仍未就位 ⇒ 零速报错（不改方向）。
    //   不能用"停车等轮子摆"：本车 VCU 先驱动后转向，零向量不会摆轮。
    this->declare_parameter("crab_resteer_speed", 0.015);
    this->declare_parameter("crab_resteer_timeout_ms", 3000.0);
    // 2026-10-29 第二版：方向表示只做【观测】记账，不再改变下发方向。
    //   第一版的 crab_repr_margin_deg（把方向旋进锁存半平面）已删除：
    //   那种做法会让车真的走另一个方向（92.2°→88.0°，Vx 由负变正）。
    this->declare_parameter("crab_repr_hyst_mps", 0.002);
    this->declare_parameter("crab_steer_ready_frames", 3);
    this->declare_parameter("crab_steer_ready_timeout_ms", 1500.0);
    this->declare_parameter("crab_require_wheel_ready", true);
    this->declare_parameter("crab_allow_unverified_start", false);
    this->declare_parameter("crab_abort_on_wheel_timeout", true);
    this->declare_parameter("crab_cmd_timeout", 0.5);
    // 停车确认（切模式前的硬门控）
    this->declare_parameter("stop_confirm_window_ms", 400.0);
    this->declare_parameter("stop_confirm_timeout_ms", 1200.0);
    // 执行权默认租约
    this->declare_parameter("motion_owner_lease_sec", 10.0);
    this->declare_parameter("motion_state_topic", "/chassis/motion_state");

    wheel_base_x_ = this->get_parameter("wheel_base_x").as_double();
    wheel_base_y_ = this->get_parameter("wheel_base_y").as_double();
    wheel_radius_ = this->get_parameter("wheel_radius").as_double();
    max_steer_angle_ = this->get_parameter("max_steer_angle").as_double();
    max_wheel_speed_ = this->get_parameter("max_wheel_speed").as_double();
    if (max_wheel_speed_ <= 0.0) max_wheel_speed_ = 2.0;
    wheel_base_  = 2.0 * wheel_base_x_;
    track_width_ = 2.0 * wheel_base_y_;
    if (wheel_radius_ <= 0.0) wheel_radius_ = 0.10;

    // ---- manda V2.08: 整车运动限制读取 ----
    native_min_turning_radius_ = this->get_parameter("native_min_turning_radius").as_double();
    if (native_min_turning_radius_ <= 0.0) native_min_turning_radius_ = 1.0;
    max_forward_speed_ = this->get_parameter("max_forward_speed").as_double();
    if (max_forward_speed_ <= 0.0) max_forward_speed_ = 0.15;
    max_reverse_speed_ = this->get_parameter("max_reverse_speed").as_double();
    if (max_reverse_speed_ < 0.0) max_reverse_speed_ = 0.08;
    max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
    if (max_angular_vel_ <= 0.0) max_angular_vel_ = 0.20;
    min_moving_speed_ = this->get_parameter("min_moving_speed").as_double();
    if (min_moving_speed_ < 0.0) min_moving_speed_ = 0.005;
    max_linear_accel_ = this->get_parameter("max_linear_accel").as_double();
    if (max_linear_accel_ <= 0.0) max_linear_accel_ = 0.15;
    max_angular_accel_ = this->get_parameter("max_angular_accel").as_double();
    if (max_angular_accel_ <= 0.0) max_angular_accel_ = 0.30;

    odom_frame_id_ = this->get_parameter("odom_frame_id").as_string();
    base_frame_id_ = this->get_parameter("base_frame_id").as_string();

    // ---- 分模式 vz 标度读取 (V2.17: 只剩 0x01 生效) ----
    vz_scale_mode_01_ = this->get_parameter("vz_scale_mode_01").as_double();
    vz_scale_mode_08_ = this->get_parameter("vz_scale_mode_08").as_double();
    if (vz_scale_mode_01_ <= 0.0) vz_scale_mode_01_ = 1.0;
    if (vz_scale_mode_08_ <= 0.0) vz_scale_mode_08_ = 1.84;

    // ★ 2026-11-24: dt 上限（0 = 关闭）
    odom_max_dt_ = this->get_parameter("odom_max_dt").as_double();
    if (!std::isfinite(odom_max_dt_) || odom_max_dt_ < 0.0) odom_max_dt_ = 0.20;

    // ★ 2026-12-01: CAN 接收断流看门狗
    can_rx_timeout_ms_ = this->get_parameter("can_rx_timeout_ms").as_double();
    if (!std::isfinite(can_rx_timeout_ms_) || can_rx_timeout_ms_ <= 0.0) {
        can_rx_timeout_ms_ = 500.0;
    }
    can_rx_recover_ms_ = this->get_parameter("can_rx_recover_ms").as_double();
    if (!std::isfinite(can_rx_recover_ms_) ||
        can_rx_recover_ms_ <= can_rx_timeout_ms_) {
        can_rx_recover_ms_ = 3000.0;
    }

    double loop_hz = this->get_parameter("velocity_loop_hz").as_double();
    if (loop_hz <= 0.0) loop_hz = 10.0;
    loop_ms_ = static_cast<int>(1000.0 / loop_hz);

    watchdog_timeout_ = this->get_parameter("watchdog_timeout").as_double();
    if (watchdog_timeout_ <= 0.0) watchdog_timeout_ = 0.5;

    // ---- 模式切换参数读取 (V2.17: 已删除全部 spin_* 参数) ----
    mode_switch_silence_ms_  = this->get_parameter("mode_switch_silence_ms").as_double();
    mode_switch_timeout_ms_  = this->get_parameter("mode_switch_timeout_ms").as_double();
    if (mode_switch_silence_ms_ < 200.0) mode_switch_silence_ms_ = 250.0;
    if (mode_switch_timeout_ms_ <= 0.0) mode_switch_timeout_ms_ = 1500.0;

    // ---- 0x04 自旋参数读取 (2026-09-28) ----
    enable_spin_mode_ = this->get_parameter("enable_spin_mode").as_bool();
    spin_vx_epsilon_  = this->get_parameter("spin_vx_epsilon").as_double();
    spin_wz_enter_    = this->get_parameter("spin_wz_enter").as_double();
    spin_wz_exit_     = this->get_parameter("spin_wz_exit").as_double();
    max_spin_angular_vel_ = this->get_parameter("max_spin_angular_vel").as_double();
    cmd_vel_timeout_  = this->get_parameter("cmd_vel_timeout").as_double();
    if (spin_vx_epsilon_ < 0.0) spin_vx_epsilon_ = 0.002;
    if (spin_wz_enter_ <= 0.0) spin_wz_enter_ = 0.05;
    if (spin_wz_exit_ < 0.0) spin_wz_exit_ = 0.002;
    if (max_spin_angular_vel_ <= 0.0) max_spin_angular_vel_ = 0.20;
    if (cmd_vel_timeout_ <= 0.0) cmd_vel_timeout_ = 0.30;
    {
        const int n = this->get_parameter("spin_enter_confirm_frames").as_int();
        spin_enter_cfg_.confirm_frames = (n > 0) ? n : 3;
        // ★ 2026-10-29：spin_exit_confirm_frames 已废弃 ★
        //   旧语义"连续 N 帧无意图就退出 0x04"（N=2，20 Hz 下仅 100 ms）
        //   远小于一次模式切换的 0.65~1.2 s，是"切进切出"死循环的根因。
        //   现在改用 spin_zero_hold_sec（秒级）。旧参数仍接受但仅作下限保护：
        //   若现场把 spin_exit_confirm_frames 调大，不会把保持窗口缩到 0。
        const int legacy_exit_frames =
            this->get_parameter("spin_exit_confirm_frames").as_int();
        spin_zero_hold_sec_ =
            this->get_parameter("spin_zero_hold_sec").as_double();
        if (spin_zero_hold_sec_ <= 0.0) {
            spin_zero_hold_sec_ = 1.5;
        }
        // 旧参数不能把窗口压到低于一次模式切换的最小耗时
        const double legacy_min =
            std::max(2, legacy_exit_frames) * loop_ms_ / 1000.0;
        spin_zero_hold_sec_ = std::max(spin_zero_hold_sec_, legacy_min);
        spin_hold_cfg_.zero_hold_sec = spin_zero_hold_sec_;

        spin_cmd_fresh_sec_ =
            this->get_parameter("spin_cmd_fresh_sec").as_double();
        if (spin_cmd_fresh_sec_ <= 0.0) spin_cmd_fresh_sec_ = 0.35;
        spin_hold_cfg_.cmd_fresh_sec = spin_cmd_fresh_sec_;

        spin_max_duration_sec_ =
            this->get_parameter("spin_max_duration_sec").as_double();
        if (!std::isfinite(spin_max_duration_sec_) || spin_max_duration_sec_ <= 0.0) {
            spin_max_duration_sec_ = 60.0;
        }
        spin_hold_cfg_.max_spin_sec = spin_max_duration_sec_;
    }
    last_cmd_time_ = std::chrono::steady_clock::now();
    // ★ 2026-12-01：CAN 接收断流看门狗的"启动原点"
    //   用于"启动后底盘一帧都没回"的判定（不能把 now - 0 当成龄期）。
    bridge_start_ms_ = steadyNowMs();

    // ---- 2026-10-26: 0x02 / 仲裁 / 停车确认 参数读取 ----
    enable_crab_mode_ = this->get_parameter("enable_crab_mode").as_bool();
    crab_limits_.max_speed = this->get_parameter("crab_max_speed").as_double();
    if (crab_limits_.max_speed <= 0.0) crab_limits_.max_speed = 0.05;
    crab_limits_.max_vx = this->get_parameter("crab_max_vx").as_double();
    if (crab_limits_.max_vx <= 0.0) crab_limits_.max_vx = 0.10;
    crab_limits_.max_vy = this->get_parameter("crab_max_vy").as_double();
    if (crab_limits_.max_vy <= 0.0) crab_limits_.max_vy = 0.08;
    crab_limits_.min_moving_speed =
        this->get_parameter("crab_min_moving_speed").as_double();
    if (crab_limits_.min_moving_speed < 0.0) crab_limits_.min_moving_speed = 0.005;
    crab_limits_.allow_reverse_vx =
        this->get_parameter("crab_allow_reverse_vx").as_bool();

    // 蟹形有效轮角上限：三处（协调器 / crab_to_pose / 本桥）必须一致。
    //   verified>0  ⇒ min(protocol, verified)
    //   未标定      ⇒ allow_unverified_start ? protocol : 0（拒绝一切横移）
    {
        manda_motion::CrabCapability cap;
        cap.protocol_deg = this->get_parameter("crab_max_dir_deg").as_double();
        cap.verified_deg = this->get_parameter("crab_dir_verified_deg").as_double();
        cap.allow_unverified = this->get_parameter("crab_allow_unverified_start").as_bool();
        crab_limits_.max_dir_deg = manda_motion::effectiveCrabDirDeg(cap);
        RCLCPP_INFO(this->get_logger(),
            "[CRAB-CAP] 蟹形轮角: 协议=%.1f° 实测标定=%.1f° 允许未验证起步=%d "
            "⇒ 有效上限=%.1f°（与阿克曼 max_steer_angle=%.1f° 无关系）",
            cap.protocol_deg, cap.verified_deg,
            static_cast<int>(cap.allow_unverified),
            crab_limits_.max_dir_deg, max_steer_angle_);
    }
    crab_ramp_cfg_.accel = this->get_parameter("crab_max_accel").as_double();
    if (crab_ramp_cfg_.accel <= 0.0) crab_ramp_cfg_.accel = 0.05;
    crab_ramp_cfg_.decel = this->get_parameter("crab_max_decel").as_double();
    if (crab_ramp_cfg_.decel <= 0.0) crab_ramp_cfg_.decel = 0.05;
    crab_ramp_cfg_.max_dir_change_deg =
        this->get_parameter("crab_max_dir_change_deg").as_double();
    if (crab_ramp_cfg_.max_dir_change_deg <= 0.0) {
        crab_ramp_cfg_.max_dir_change_deg = 30.0;
    }
    crab_ramp_cfg_.min_moving_speed = crab_limits_.min_moving_speed;
    crab_steer_tol_deg_ = this->get_parameter("crab_steer_tol_deg").as_double();
    if (crab_steer_tol_deg_ <= 0.0) crab_steer_tol_deg_ = 5.0;
    crab_resteer_speed_ = this->get_parameter("crab_resteer_speed").as_double();
    if (crab_resteer_speed_ <= 0.0) crab_resteer_speed_ = 0.015;
    crab_resteer_timeout_ms_ =
        this->get_parameter("crab_resteer_timeout_ms").as_double();
    if (crab_resteer_timeout_ms_ <= 0.0) crab_resteer_timeout_ms_ = 3000.0;
    // ★ 2026-10-29 第二版：删除了 crab_repr_margin_deg ★
    //   第一版用它把方向旋进"锁存表示"的半平面（92.2° → 88.0°），
    //   运动方向因此被改变 4.2°，Vx 由负变正 —— 那是错的做法。
    //   现在只保留 hyst（纯记账滞回），不再有任何"改变方向"的参数。
    crab_repr_hyst_mps_ = this->get_parameter("crab_repr_hyst_mps").as_double();
    if (crab_repr_hyst_mps_ <= 0.0) crab_repr_hyst_mps_ = 0.002;
    {
        const int n = this->get_parameter("crab_steer_ready_frames").as_int();
        crab_steer_ready_frames_ = (n > 0) ? n : 3;
    }
    crab_steer_ready_timeout_ms_ =
        this->get_parameter("crab_steer_ready_timeout_ms").as_double();
    if (crab_steer_ready_timeout_ms_ <= 0.0) crab_steer_ready_timeout_ms_ = 1500.0;
    crab_require_wheel_ready_ =
        this->get_parameter("crab_require_wheel_ready").as_bool();
    crab_allow_unverified_start_ =
        this->get_parameter("crab_allow_unverified_start").as_bool();
    crab_abort_on_wheel_timeout_ =
        this->get_parameter("crab_abort_on_wheel_timeout").as_bool();
    crab_cmd_timeout_ = this->get_parameter("crab_cmd_timeout").as_double();
    if (crab_cmd_timeout_ <= 0.0) crab_cmd_timeout_ = 0.5;
    stop_confirm_window_ms_ =
        this->get_parameter("stop_confirm_window_ms").as_double();
    if (stop_confirm_window_ms_ <= 0.0) stop_confirm_window_ms_ = 400.0;
    stop_confirm_timeout_ms_ =
        this->get_parameter("stop_confirm_timeout_ms").as_double();
    if (stop_confirm_timeout_ms_ <= stop_confirm_window_ms_) {
        stop_confirm_timeout_ms_ = stop_confirm_window_ms_ * 3.0;
    }
    owner_default_lease_sec_ = this->get_parameter("motion_owner_lease_sec").as_double();
    if (owner_default_lease_sec_ <= 0.0) owner_default_lease_sec_ = 10.0;

    // 2026-10-26: 守卫类初始化（与离线单测共用同一实现）
    stop_check_.configure(stop_confirm_window_ms_, stop_confirm_timeout_ms_, 200.0);
    silence_.setDurationMs(mode_switch_silence_ms_);
    RCLCPP_INFO(this->get_logger(),
        "[GUARD] 静默窗口=%.0fms 停车确认=窗口%.0fms/超时%.0fms 执行权租约=%.1fs",
        silence_.durationMs(), stop_confirm_window_ms_,
        stop_confirm_timeout_ms_, owner_default_lease_sec_);

    std::string car_model = this->get_parameter("car_model").as_string();

    // ---- 0. 自动激活 CAN 接口 ----
    std::string can_dev = this->get_parameter("can_device").as_string();
    int bitrate = this->get_parameter("bitrate").as_int();
    // manda V2.21: 记录到成员, 供接收线程掉线自愈时重新配置
    can_dev_ = can_dev;
    bitrate_ = bitrate;
    use_system_can_setup_ = this->get_parameter("use_system_can_setup").as_bool();

    // ---- manda V2.11: 先抢单实例锁, 再碰 CAN ----
    // 必须在"配网/开 socket/起线程"之前: 一旦抢锁失败就立即退出,
    // 绝不能走到后面 —— 否则第二个节点仍会打开 can0 并开始发 0x402,
    // 那正是导致"一顿一顿"的根因。
    if (!acquireSingletonLock(can_dev)) {
        throw std::runtime_error(
            "Duplicate chassis_bridge_node for " + can_dev +
            " (另一个实例已独占该 CAN 总线)");
    }

    if (this->get_parameter("use_system_can_setup").as_bool()) {
        std::string cmd = "sudo ip link set " + can_dev + " type can bitrate " + std::to_string(bitrate) + " 2>/dev/null";
        system(cmd.c_str());
        cmd = "sudo ip link set up " + can_dev + " 2>/dev/null";
        system(cmd.c_str());
        rclcpp::sleep_for(std::chrono::milliseconds(100));
    }

    // ---- 1. 初始化 SocketCAN ----
    can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_socket_ < 0) {
        RCLCPP_FATAL(this->get_logger(), "Failed to create CAN socket!");
        rclcpp::shutdown();
        return;
    }
    struct ifreq ifr{};
    strcpy(ifr.ifr_name, can_dev.c_str());
    if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0) {
        RCLCPP_FATAL(this->get_logger(), "Failed to get CAN interface index for %s!", can_dev.c_str());
        close(can_socket_);
        can_socket_ = -1;
        rclcpp::shutdown();
        return;
    }
    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(can_socket_.load(), (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        RCLCPP_FATAL(this->get_logger(), "Failed to bind CAN socket to %s!", can_dev.c_str());
        close(can_socket_);
        can_socket_ = -1;
        rclcpp::shutdown();
        return;
    }
    can_ifindex_ = ifr.ifr_ifindex;   // manda V2.21: 供掉线检测比对

    // ---- 1.1 manda V2.11: 给 CAN socket 加接收超时 (修复退出卡死) ----
    // ------------------------------------------------------------
    // 事故: 未设置超时时 read() 会**永久阻塞**, 析构函数里
    //       receive_thread_.join() 因此永远等不到接收线程退出,
    //       整个进程僵死在退出流程 —— 日志停在 signal_handler(signum=2)
    //       之后再无输出, 而节点其实还活着、还占着 can0。
    //       这正是"Ctrl+C 后重复节点"反复出现的根源:
    //       操作者以为已停止, 旧节点仍持有总线, 新节点一启动就抢帧。
    //
    // 修法: SO_RCVTIMEO 让 read() 每 100ms 超时返回一次,
    //       循环得以检查 receive_running_ / rclcpp::ok() 后干净退出。
    //       超时返回 EAGAIN/EWOULDBLOCK 属正常, 由循环 continue 处理。
    // ------------------------------------------------------------
    struct timeval rcv_timeout{};
    rcv_timeout.tv_sec = 0;
    rcv_timeout.tv_usec = 100000;   // 100ms
    if (setsockopt(can_socket_, SOL_SOCKET, SO_RCVTIMEO,
                   &rcv_timeout, sizeof(rcv_timeout)) < 0) {
        RCLCPP_WARN(this->get_logger(),
            "无法设置 CAN socket 接收超时 (errno=%d: %s); "
            "退出时可能卡在接收线程 join", errno, std::strerror(errno));
    }

    // ---- 2. manda V2.08: 不在构造函数里抢发 0x401#01 ----
    // 原因: 上电时底盘可能仍处于遥控器控制 (0x100 Byte[1]=0x01),
    //       此时抢先发送 0x401 会与操作者争权, 且违反"先确认控制权再发帧"原则。
    // 现在改为: 状态机先进入 WAIT_CONTROL, 收到首帧 0x100 并确认
    //           Byte[1]==0x02 (指令控制) 后, 才由 PREPARE_01 发出 0x401#01。
    // 注意: 接收线程在步骤 6 才启动, 因此这里不等待, 由状态机异步完成。
    RCLCPP_INFO(this->get_logger(),
        "Waiting for control mode confirmation (0x100 Byte[1]==0x02) before sending 0x401...");

    // ---- manda V2.08: 状态机计时初始化 ----
    // 初始状态为 WAIT_CONTROL, 尚未确认控制权, 不发任何运动帧。
    state_enter_ts_    = std::chrono::steady_clock::now();
    mode_cmd_sent_ts_  = std::chrono::steady_clock::now();

    // ---- 3. 订阅 cmd_vel + 发布 odom / battery / joint_states ----
    std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").as_string();
    std::string odom_topic = this->get_parameter("odom_topic").as_string();
    std::string battery_topic = this->get_parameter("battery_topic").as_string();
    std::string joint_state_topic = this->get_parameter("joint_state_topic").as_string();

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic, 10,
        std::bind(&MandaCanBridge::cmdVelCallback, this, std::placeholders::_1));
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(battery_topic, 10);
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(joint_state_topic, 10);
    // 2026-10-23: 底盘运动模式状态（只读，供航点/恢复逻辑做交接门控）
    mode_pub_ = this->create_publisher<std_msgs::msg::Int32MultiArray>(
        "/chassis/motion_mode", 10);
    // 2026-10-26: 可扩展状态消息（真实 CAN 反馈时间/序号、执行权、轮角验证）
    state_pub_ = this->create_publisher<manda_motion_interfaces::msg::MotionState>(
        this->get_parameter("motion_state_topic").as_string(),
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    // 0x02 横移速度专用入口（与 /cmd_vel 完全隔离，由执行权仲裁决定谁生效）
    {
        const std::string crab_topic =
            this->get_parameter("cmd_vel_crab_topic").as_string();
        cmd_crab_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            crab_topic, 10,
            std::bind(&MandaCanBridge::cmdVelCrabCallback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(),
            "横移速度入口: %s (enable_crab_mode=%d)", crab_topic.c_str(),
            static_cast<int>(enable_crab_mode_));
    }
    // ============================================================
    // ★ 2026-10-29：自研 Spin 的独立速度入口 ★
    // ------------------------------------------------------------
    // 与 /cmd_vel_crab 对称：话题独立、执行权独立（OWNER_SPIN）。
    // 不复用 /cmd_vel 的原因见 manda_can_bridge.h 的说明：
    //   · Nav2 RotationShim 也发 (vx≈0, wz≠0)，数值上无法区分来源；
    //   · velocity_smoother 的平滑零速会与持有者的停车帧混在一起。
    // ============================================================
    {
        const std::string spin_topic =
            this->get_parameter("cmd_vel_spin_topic").as_string();
        cmd_spin_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            spin_topic, 10,
            std::bind(&MandaCanBridge::cmdVelSpinCallback, this,
                std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(),
            "自研 Spin 速度入口: %s (enable_spin_mode=%d，仅 OWNER_SPIN 可写)",
            spin_topic.c_str(), static_cast<int>(enable_spin_mode_));
    }
    // 执行权 / 模式请求服务：单独回调组，避免与定时器/订阅互斥而互相阻塞
    service_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    acquire_owner_srv_ =
        this->create_service<manda_motion_interfaces::srv::AcquireMotionOwner>(
            "/chassis/acquire_motion_owner",
            std::bind(&MandaCanBridge::handleAcquireOwner, this,
                std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, service_cb_group_);
    release_owner_srv_ =
        this->create_service<manda_motion_interfaces::srv::ReleaseMotionOwner>(
            "/chassis/release_motion_owner",
            std::bind(&MandaCanBridge::handleReleaseOwner, this,
                std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, service_cb_group_);
    request_mode_srv_ =
        this->create_service<manda_motion_interfaces::srv::RequestMotionMode>(
            "/chassis/request_motion_mode",
            std::bind(&MandaCanBridge::handleRequestMode, this,
                std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, service_cb_group_);
    // manda V2.06.1: 不再创建 tf_broadcaster_ —— TF 由 EKF 独占发布, 见头文件说明。

    // ---- 4. 心跳看门狗 ----
    last_cmd_time_ms_.store(steadyNowMs());
    watchdog_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&MandaCanBridge::watchdogCheck, this));

    // ---- 5. 循环下发线程 ----
    velocity_running_ = true;
    // ============================================================
    // ★ 2026-12-02：订阅运动保护许可（唯一判定口径在 motion_permission.hpp）
    // ------------------------------------------------------------
    // 为什么底盘必须自己检查：
    //   18:34 锁存后，桥仍按“owner 空闲 + 0x02 已标定”授予了 OWNER_CRAB，
    //   蟹行真的动了几厘米，最后才因局部代价图停发而中止。
    //   把许可放在最底层，才能做到“锁存后任何模式都拿不到新执行权”。
    // transient_local：晚启动也能立刻拿到最近一次状态。
    // ============================================================
    guard_status_max_age_sec_ = this->declare_parameter("guard_status_max_age_sec", 3.0);
    if (guard_status_max_age_sec_ <= 0.0) {
        guard_status_max_age_sec_ = 3.0;
    }
    guard_enforce_.store(this->declare_parameter("guard_permission_enforce", true));
    {
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        guard_ready_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/motion_guard/ready", qos,
            std::bind(&MandaCanBridge::onGuardReady, this, std::placeholders::_1));
        guard_status_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/motion_guard/status", qos,
            std::bind(&MandaCanBridge::onGuardStatus, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(),
            "[GUARD] 运动许可门控: enforce=%d status_max_age=%.1fs "
            "(锁存后拒绝一切新执行权，并立即清零速度目标)",
            static_cast<int>(guard_enforce_.load()), guard_status_max_age_sec_);
    }

    velocity_thread_ = std::thread(&MandaCanBridge::velocityLoop, this);

    // ---- 6. CAN 接收线程 ----
    receive_thread_ = std::thread(&MandaCanBridge::canReceiveLoop, this);
    RCLCPP_INFO(this->get_logger(),
        "Manda CAN Bridge Started (V2.08 native 0x01 front/rear Ackermann)! "
        "car=%s Loop=%dms Watchdog=%.1fs Rmin=%.2fm Vx=[%.2f,%.2f] wz=%.2f "
        "allow_reverse=%d",
        car_model.c_str(), loop_ms_, watchdog_timeout_, native_min_turning_radius_,
        -max_reverse_speed_, max_forward_speed_, max_angular_vel_,
        static_cast<int>(this->get_parameter("allow_reverse").as_bool()));
}

// ============================================================
// 析构函数
// ============================================================
MandaCanBridge::~MandaCanBridge() {
    // manda V2.06 安全修复: 顺序必须是"先停 TX 线程 → 再发最后一帧零速 → 再关 CAN"。
    // ------------------------------------------------------------
    // 原顺序 (先发零速, 再置 velocity_running_=false) 存在竞争:
    //   1) 析构线程发送零速;
    //   2) velocityLoop 恰好又跑一轮 (此时标志还没置 false),
    //      把 target_vx_/target_vz_ 里残留的旧值再发出去;
    //   → 最后一帧可能是非零速度, 车停不下来。
    // 现在先 join 掉 TX 线程, 保证此后没有其它线程再写 socket,
    // 再安全地补发零速, 最后才关闭 socket。
    // ------------------------------------------------------------
    // 注意: 仅覆盖正常退出 (ROS shutdown / Ctrl-C)。
    //       kill -9 不执行析构函数, 禁止在自旋过程中强杀本节点。

    // ---- 1. 先禁止速度线程继续产生新命令, 并等待其完全退出 ----
    velocity_running_ = false;
    if (velocity_thread_.joinable()) {
        velocity_thread_.join();
    }

    // ---- 2. TX 线程已退出, 现在独占发送最后一帧零速 ----
    // manda V2.08: 按"底盘当前实际模式"选匹配的停车帧:
    //   0x01/0x02/0x04 → 0x402 Vx=Vy=Vz=0
    //   0x08           → 0x403 四轮线速度全 0
    //   其它/未知      → 按状态机预期模式推断
    // 处于 250ms 静默窗口内 (PREPARE_*/WAIT_*) 时一个字节都不发 ——
    // 静默期发帧会破坏 0x401 模式切换。
    {
        std::lock_guard<std::mutex> lock(velocity_mutex_);
        if (can_socket_ >= 0) {
            const bool in_silence_window =
                motion_state_ == MotionState::WAIT_CONTROL ||
                motion_state_ == MotionState::PREPARE_01 ||
                motion_state_ == MotionState::WAIT_01 ||
                motion_state_ == MotionState::PREPARE_02 ||
                motion_state_ == MotionState::WAIT_02 ||
                motion_state_ == MotionState::PREPARE_RETURN_01 ||
                motion_state_ == MotionState::REMOTE_OVERRIDE ||
                motion_state_ == MotionState::MODE_ERROR;
            if (!in_silence_window) {
                sendZeroForConfirmedMode(state_.current_mode);
            }
        }
    }

    // ---- 3. 停止接收线程并关闭 socket ----
    receive_running_ = false;
    if (can_socket_ >= 0) {
        close(can_socket_);
        can_socket_ = -1;
    }
    if (receive_thread_.joinable()) {
        receive_thread_.join();
    }

    // ---- 4. manda V2.11: 释放单实例锁 ----
    // 放在最后、所有线程都已 join 之后: 保证"本节点确实不再发任何帧"
    // 才让下一个实例能启动, 避免交接瞬间出现两个驱动源。
    // (即便这里不执行, 进程退出时内核也会自动释放, 此处仅为确定性释放。)
    releaseSingletonLock();
}

// ============================================================
// 数据转换工具 (大端字节序)
// ------------------------------------------------------------
// 2026-10-26: 改为调用 manda_policy::encodeInt16BE()。
//   旧实现是 static_cast<int16_t>(v*1000) —— 溢出时是【未定义行为】，
//   实际会回绕成反向大值（例如 40 m/s ×1000 溢出后可能变成负速度）。
//   新实现饱和到 ±32767/-32768，并且与离线测试共用同一段代码。
// ============================================================
inline void MandaCanBridge::speedToCanBytes(float speed_mps, uint8_t &hi, uint8_t &lo) {
    manda_policy::encodeInt16BE(static_cast<double>(speed_mps), 1000.0, hi, lo);
}

inline void MandaCanBridge::angleToCanBytes(float angle_deg, uint8_t &hi, uint8_t &lo) {
    manda_policy::encodeInt16BE(static_cast<double>(angle_deg), 100.0, hi, lo);
}

inline float MandaCanBridge::canBytesToSpeed(uint8_t hi, uint8_t lo) {
    return manda_policy::decodeInt16BE(hi, lo, 1000.0);
}

inline float MandaCanBridge::canBytesToAngle(uint8_t hi, uint8_t lo) {
    return manda_policy::decodeInt16BE(hi, lo, 100.0);
}

// ============================================================
// manda V2.08: 按底盘上报的运动模式选择 vz 标度系数
// ------------------------------------------------------------
// 0x104 Byte[4-5] 的 Vz 在不同运动模式下很可能有不同的标度:
//   0x01 前后轮阿克曼 / 0x04 原地自旋 是 VCU 自行解算的官方运动学,
//        旧的 0x08 标定值 (1.84) 不能沿用, 初始都取 1.0 (协议单位),
//        待按新标定流程实测后再填。
//   0x08 用户逐轮控制 保留历史标定值, 供回退对照。
// 未知模式 (含上电初期的 mode=0) 按 1.0 处理, 不引入人为比例误差。
// ============================================================
double MandaCanBridge::vzScaleForMode(uint8_t mode) const {
    switch (mode) {
        case manda_mode::FRONT_REAR_ACKERMANN: return vz_scale_mode_01_;
        // ★ 2026-09-28 恢复: 0x04 自旋模式标度 (待标定, 先 1.0)
        case manda_mode::SPIN:                 return vz_scale_mode_04_;
        case manda_mode::INDIVIDUAL:           return vz_scale_mode_08_;
        default:                               return 1.0;
    }
}

// ============================================================
// ============================================================
// [LEGACY 0x08] 逐轮控制辅助 — 以下至 "LEGACY 0x08 段结束" 为止
// ------------------------------------------------------------
// manda V2.08 起正常运行路径不再调用本段任何函数。
// 保留原因:
//   1) 它是 0x08 (用户逐轮控制) 模式下唯一的实现, 需要回退时可直接启用;
//   2) computeAckermannKinematics 的右转符号处理 / 曲率限幅 / 轮速等比
//      缩小等修复经验值得对照 (曾在 V1.09 修好过"直行却猛打方向")。
// 何时才需要它: 把 normal_motion_mode 改回 0x08, 并在 velocityLoop 中
//   恢复调用 sendAckermannCommand。
// ============================================================
// ============================================================
// 纯阿克曼 (Ackermann) 逆运动学
// 物理模型: 前轮转向 + 后轮直行驱动 (自行车模型扩展)
//   1. 后轮转角恒为 0 (后轴固定, 不可转向)
//   2. 旋转瞬心 (ICR) 位于后轴延长线上, 后轴中心横向速度为 0
//   3. 内侧前轮转角 > 外侧前轮转角 (真正阿克曼几何)
//   4. 转弯半径受限幅保护 (R_min 由内侧前轮最大转角决定)
//
// 注意: 这正是 V2.08 要废弃的方案 —— 前轮转向 + 后轮锁直, 小半径转弯时
//       前后轮瞬时运动方向不一致, 轮胎只能靠侧滑释放几何冲突。
//       0x01 模式把这套解算交给 VCU 的官方运动学 (前后轮反向转向)。
// ============================================================
void MandaCanBridge::computeAckermannKinematics(float vx, float omega,
                                                float speeds[4], float angles[4]) {
    // 纯阿克曼的后轮转角永远为 0
    angles[1] = 0.0f; // RL
    angles[3] = 0.0f; // RR

    // 1. 直行模式
    if (std::abs(omega) < 1e-5) {
        for (int i = 0; i < 4; i++) {
            speeds[i] = vx;
            angles[i] = 0.0f;
        }
        return;
    }

    // 2. 原地旋转保护（纯阿克曼物理上无法原地旋转）
    if (std::abs(vx) < 0.01) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Pure Ackermann cannot rotate in place. Output zero.");
        for (int i = 0; i < 4; i++) { speeds[i] = 0.0f; angles[i] = 0.0f; }
        return;
    }

    const double L = wheel_base_;      // 前后轴距 (2 * Lx)
    const double W = track_width_;     // 左右轮距 (2 * Ly)
    // manda V2.03: max_steer_angle 安全上限 45° (原 90° 是 atan 渐近边界,
    // cos(90°)=0 轮速会爆 + 轮胎必然侧滑)。45° 时 R_min≈0.67m, 转弯稳。
    const double max_steer_rad = max_steer_angle_ * M_PI / 180.0;
    // 内部实际使用最大转角 = 配置值 (45° 时无需额外 hack; 代码仍保留 90° 时的
    // 防护逻辑以防用户改回大角度)。
    const double max_steer_rad_eff =
        (max_steer_rad >= M_PI / 2.0 - 1e-6) ? (M_PI / 2.0 - 0.02) : max_steer_rad;

    // 3. 计算后轴中心的目标转弯半径 R
    // 约定：omega > 0 为左转，R > 0；omega < 0 为右转，R < 0
    double R = vx / omega;

    // 计算最小允许转弯半径 (由内侧前轮的最大转角决定)
    // 注意: max_steer_angle=90° 时 tan→∞, L/tan→0, R_min→W/2 (约 0.19m)。
    double R_min = L / std::tan(max_steer_rad_eff) + W / 2.0;

    // 4. 曲率限幅 (如果指令要求的转弯半径太小，限制角速度)
    if (std::abs(R) < R_min) {
        R = (R > 0) ? R_min : -R_min;
        omega = vx / R; // 等比例缩小角速度
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Steer angle exceeds %.1f deg! Limiting turning radius to %.2fm",
            max_steer_angle_, R_min);
    }

    // ============================================================
    // manda 修复 (V1.09): 纯阿克曼转角计算, 正确处理右转 (R<0)
    // ------------------------------------------------------------
    // 旧实现用 atan2(L, R_L) 直接算转角: 当 R<0 (右转) 时, R_L/R_R 均为负,
    // atan2 落在第二象限 → 算出 >90° 的荒谬角度 (如 156°), 远超物理限位,
    // 导致前轮猛打方向 + 车身颤抖。这正是导航"直行却猛打方向"的根因。
    //
    // 正确做法: 内侧/外侧前轮转角应关于 R 的符号对称。
    //   左转 (R>0): delta_FL = +atan(L/r_inner) 内侧 > delta_FR = +atan(L/r_outer) 外侧
    //   右转 (R<0): delta_FL = -atan(L/r_outer) 外侧 > delta_FR = -atan(L/r_inner) 内侧
    // 这样右转 (R<0) 时转角为负, 左转 (R>0) 时转角为正, 且角度大小正确。
    // 最后再对每个转角做 ±max_steer_angle 硬限幅, 物理上不可能超过。
    // ============================================================
    const double abs_R = std::abs(R);

    // 内侧轮半径 = |R| - W/2 (靠近转弯中心), 需防除 0/负值
    // 大转角时 abs_R 接近 W/2, r_inner 接近 0 → atan(L/r_inner) 接近 90°。
    // 用 r_inner_min 钳制, 使 atan 结果不超过 max_steer_rad_eff。
    double r_inner = abs_R - W / 2.0;
    double r_outer = abs_R + W / 2.0;   // 外侧轮半径恒 > 0
    // 由 atan(L / r) <= max_steer_rad_eff 反推 r 的下限:
    double r_inner_min = L / std::tan(max_steer_rad_eff);
    if (r_inner < r_inner_min) r_inner = r_inner_min;
    if (r_inner < 0.05) r_inner = 0.05; // 最终防线, 防除 0

    // 前轮转角 (带符号, 弧度): FL 与 FR 中, 靠近转弯中心的是内侧轮。
    // 左转 (R>=0): 左侧(FL)是内侧轮 → |FL| > |FR|
    // 右转 (R<0):  右侧(FR)是内侧轮 → |FR| > |FL|
    double delta_FL;
    double delta_FR;

    if (R >= 0.0) {
        // 左转：左前轮为内侧，右前轮为外侧
        delta_FL = std::atan(L / r_inner);
        delta_FR = std::atan(L / r_outer);
    } else {
        // 右转：右前轮为内侧，左前轮为外侧
        delta_FL = -std::atan(L / r_outer);
        delta_FR = -std::atan(L / r_inner);
    }

    // 硬限幅到物理转向角范围 [-max_steer_angle, +max_steer_angle]
    delta_FL = std::max(-max_steer_rad, std::min(max_steer_rad, delta_FL));
    delta_FR = std::max(-max_steer_rad, std::min(max_steer_rad, delta_FR));

    // 6. 计算四个车轮的线速度
    // 后轮 (直行轮) 速度 = 角速度 * 各自半径 (带符号, 倒车自动为负)
    speeds[1] = static_cast<float>(omega * (R - W / 2.0)); // RL
    speeds[3] = static_cast<float>(omega * (R + W / 2.0)); // RR

    // 前轮速度 = 后轮速度 / cos(转角)。大转角时 cos→0 会使轮速放大。
    // cos 下限对应 ~88.85° (与 max_steer_rad_eff 一致), 防除 0。
    const double cos_FL = std::max(std::cos(delta_FL), std::cos(max_steer_rad_eff));
    const double cos_FR = std::max(std::cos(delta_FR), std::cos(max_steer_rad_eff));
    speeds[0] = static_cast<float>(speeds[1] / cos_FL); // FL
    speeds[2] = static_cast<float>(speeds[3] / cos_FR); // FR

    // ---- 单轮速度上限: 整组等比缩放, 保持阿克曼几何一致性 ----
    // 大转角 (接近90°) 时前轮线速度 = 后轮速度 / cos(δ) 会被显著放大,
    // 若某个轮速超过 max_wheel_speed_, 将所有轮速等比缩小, 避免下发超速。
    // 这样运动学比例不变 (仍是正确阿克曼), 只是整体减速。
    double max_spd = 0.0;
    for (int i = 0; i < 4; i++)
        max_spd = std::max(max_spd, static_cast<double>(std::abs(speeds[i])));
    if (max_spd > max_wheel_speed_) {
        double k = max_wheel_speed_ / max_spd;   // 0 < k < 1
        for (int i = 0; i < 4; i++) speeds[i] = static_cast<float>(speeds[i] * k);
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Wheel speed limited: max %.2f m/s > %.2f, scaled all by %.2f",
            max_spd, max_wheel_speed_, k);
    }

    // 转换为角度 (度)
    angles[0] = static_cast<float>(delta_FL * 180.0 / M_PI); // FL
    angles[2] = static_cast<float>(delta_FR * 180.0 / M_PI); // FR
}

// ============================================================
// manda V2.07: 转向就绪判定
// ------------------------------------------------------------
// 检查 0x102 反馈的前轮实际转角是否接近目标转角。
// 仅检查两个前轮 (index 0=FL, 2=FR), 后轮转角恒为 0 不参与。
// 误差 < steer_ready_tolerance_ (度) 才算"就绪", 连续满足
// steer_ready_frames_ 帧后返回 true。
// ============================================================
bool MandaCanBridge::isSteerReady() {
    // 直行 (无转向请求) 永远就绪
    const bool straight =
        std::abs(target_vz_) < 1e-5f || std::abs(target_vx_) < 0.01f;
    if (straight) {
        return true;
    }

    const double tol = steer_ready_tolerance_;  // 度
    const double err_fl = std::abs(state_.steer_angle[0] - target_angles_[0]);
    const double err_fr = std::abs(state_.steer_angle[2] - target_angles_[2]);

    if (err_fl < tol && err_fr < tol) {
        if (steer_ok_counter_ < 1000) steer_ok_counter_++;
    } else {
        steer_ok_counter_ = 0;
    }

    return steer_ok_counter_ >= steer_ready_frames_;
}

// ============================================================
// manda V2.07: 速度斜坡
// ------------------------------------------------------------
// 每轮调用, 将当前实际下发速度从 ramp_current_speed_ 向目标速度
// 逼近, 每次最多变化 max_wheel_accel_ * dt, 避免 0→目标速度的瞬跳。
// 斜坡同时作用于四个轮 (按比例), 保持阿克曼几何一致性。
// ============================================================
void MandaCanBridge::applySpeedRamp(float speeds[4], float target_speeds[4], double dt) {
    if (dt <= 0.0) dt = 0.1;

    const double step = max_wheel_accel_ * dt;   // 每轮最多变化量 (m/s)
    const bool any_motion =
        std::abs(target_vx_) > 0.01f || std::abs(target_vz_) > 0.01f;

    // 无运动请求 → 立即归零停车 (不斜坡减速, 保证安全停车)
    if (!any_motion) {
        ramp_current_speed_ = 0.0;
        ramp_active_ = false;
        for (int i = 0; i < 4; i++) speeds[i] = 0.0f;
        return;
    }

    // 计算目标最大轮速 (用于归一化斜坡)
    double max_target = 0.0;
    for (int i = 0; i < 4; i++)
        max_target = std::max(max_target, std::abs(static_cast<double>(target_speeds[i])));
    if (max_target < 1e-4) {
        // 目标基本为 0, 直接归零
        ramp_current_speed_ = 0.0;
        ramp_active_ = false;
        for (int i = 0; i < 4; i++) speeds[i] = 0.0f;
        return;
    }

    // 斜坡爬升 (只在加速方向限制; 减速直接跟随目标, 保证及时停车)
    if (!ramp_active_) {
        ramp_active_ = true;
        ramp_current_speed_ = 0.0;
    }

    if (ramp_current_speed_ < max_target) {
        ramp_current_speed_ += step;
        if (ramp_current_speed_ > max_target) ramp_current_speed_ = max_target;
    } else if (ramp_current_speed_ > max_target) {
        // 目标变小 (减速), 直接跟随, 不限制减速率 (安全优先)
        ramp_current_speed_ = max_target;
    }

    const double scale = ramp_current_speed_ / max_target;
    for (int i = 0; i < 4; i++) {
        speeds[i] = static_cast<float>(target_speeds[i] * scale);
    }
}
// ============================================================
// [LEGACY 0x08 段结束] 以下恢复为 V2.08 正常运行路径
// ============================================================

// ============================================================
// 【已注释】原 4WS (四轮转向) 实现 — 保留对照, 不再使用
// 物理谬误: 给后轮也计算了转向角, ICR 设在车体几何中心, 非纯阿克曼
// ============================================================
// void MandaCanBridge::computeAckermannKinematics(float vx, float omega,
//                                                 float speeds[4], float angles[4]) {
//     const double Lx = wheel_base_x_;
//     const double Ly = wheel_base_y_;
//     const double max_steer_rad = max_steer_angle_ * M_PI / 180.0;
//     const double halfPi = M_PI / 2.0;
//
//     // 原地旋转保护: vx≈0 且 omega≠0 时纯阿克曼无法表达, 拒绝
//     constexpr double kMinLinearSpeed = 0.01;
//     if (std::abs(vx) < kMinLinearSpeed && std::abs(omega) > 1e-6) {
//         RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
//             "Ackermann: in-place rotation rejected (vx=%.3f, wz=%.3f), output zero.",
//             vx, omega);
//         for (int i = 0; i < 4; i++) { speeds[i] = 0.0f; angles[i] = 0.0f; }
//         return;
//     }
//
//     const double wx[4] = { Lx, -Lx,  Lx, -Lx};  // FL, RL, FR, RR
//     const double wy[4] = { Ly,  Ly, -Ly, -Ly};  // FL, RL, FR, RR
//
//     for (int i = 0; i < 4; i++) {
//         double xi = wx[i];
//         double yi = wy[i];
//
//         double vx_wheel = static_cast<double>(vx) - static_cast<double>(omega) * yi;
//         double vy_wheel = static_cast<double>(omega) * xi;
//
//         double delta = std::atan2(vy_wheel, vx_wheel);
//         if (delta >  halfPi) delta -= M_PI;
//         else if (delta < -halfPi) delta += M_PI;
//
//         if (delta >  max_steer_rad) delta =  max_steer_rad;
//         if (delta < -max_steer_rad) delta = -max_steer_rad;
//
//         double speed = vx_wheel * std::cos(delta) + vy_wheel * std::sin(delta);
//
//         angles[i] = static_cast<float>(delta * 180.0 / M_PI);
//         speeds[i] = static_cast<float>(speed);
//     }
// }

// ============================================================
// CAN 基础发送
// ============================================================
bool MandaCanBridge::sendFrame(const struct can_frame &frame) {
    if (can_socket_ < 0) {
        return false;
    }

    // ============================================================
    // manda V2.06.1: 统一发送门控 (唯一出口)
    // ------------------------------------------------------------
    // 0x401~0x404 全部是运动相关帧, 必须满足:
    //   1) 已确认控制权 (收到过 0x100);
    //   2) 控制权在 CAN 手里 (Byte[1]==0x02 指令控制);
    //   3) 未处于人工接管锁存态。
    // 任一不满足则直接丢弃, 不发送。
    //
    // 为什么收敛到 sendFrame:
    //   构造函数/看门狗/析构函数/接收线程都可能触发发送, 逐个加判定容易漏;
    //   放在唯一出口后, 即使其他线程发生竞态, 也不可能在遥控接管期间
    //   发出运动帧。
    //
    // 例外说明: 0x401 本身也走这里。WAIT_CONTROL 期间不发 401 是有意的 ——
    //   必须先确认控制权, 才谈得上切运动模式。
    // ============================================================
    if (!allowMotionTx()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
            "[TX-GATE] 丢弃运动帧 0x%03X (控制权未确认/非指令模式/人工接管中) "
            "control_known=%d control_mode=0x%02X remote_override=%d",
            frame.can_id,
            static_cast<int>(control_mode_known_.load()),
            control_mode_.load(),
            static_cast<int>(remote_override_.load()));
        return false;
    }

    // ============================================================
    // 2026-10-26: 统一门控（含【静默窗口】）
    // ------------------------------------------------------------
    // 之前静默窗口只在 PREPARE_* 状态里检查，任何其它调用路径
    // （零速帧、看门狗、析构补发、其它线程）仍可能插进 0x401 后的
    // 200ms 静默期，导致底盘放弃模式切换。
    // 现在收敛到唯一出口，判据是纯函数 manda_guard::frameGate()，
    // 可离线断言（见 test/test_can_tx_sequence.cpp）。
    // ============================================================
    {
        manda_guard::GateInput in;
        in.in_silence = silenceWindowOpen();
        in.control_known = control_mode_known_.load();
        in.control_is_can = (control_mode_.load() == 0x02);
        in.remote_override = remote_override_.load();
        const auto verdict = manda_guard::frameGate(in);
        if (verdict != manda_guard::GateVerdict::Allow) {
            const double since_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - mode_cmd_sent_ts_).count();
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[TX-GATE] 丢弃运动帧 0x%03X: %s (已静默 %.0fms / 要求 %.0fms)",
                frame.can_id, manda_guard::gateVerdictName(verdict),
                since_ms, mode_switch_silence_ms_);
            return false;
        }
    }

    int nbytes = write(can_socket_, &frame, sizeof(struct can_frame));
    if (nbytes != static_cast<int>(sizeof(struct can_frame))) {
        // manda V2.21: CAN 掉线期间 velocityLoop 每 50~100ms 重试一次,
        // 这里节流, 避免刷屏掩盖真正原因。
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "CAN send failed (id=0x%03x, errno=%d: %s), 等待链路自愈",
            frame.can_id, errno, std::strerror(errno));
        return false;
    }
    return true;
}

// ============================================================
// manda V2.21: CAN 链路健康检查与自动恢复
// ------------------------------------------------------------
// 背景见头文件。要点:
//   - PCAN-USB 重新枚举后 can0 会重建, bitrate/UP 全部丢失,
//     ifindex 通常也会变化;
//   - 旧 socket 绑定的是失效的 netdev, read() 只会超时或返回 ENETDOWN,
//     既不会崩溃也不会自动恢复;
//   - 因此接收线程每 100ms 超时后调用本函数, 1s 节流巡检一次。
// ============================================================
bool MandaCanBridge::canLinkUsable(int & ifindex) {
    ifindex = static_cast<int>(::if_nametoindex(can_dev_.c_str()));
    if (ifindex <= 0) {
        return false;
    }
    // 用普通 UDP socket 查 IFF_UP (CAN socket 也可以, 但这里不必切换协议族)
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return true;    // 无法查询时按可用处理, 避免误触发重连
    }
    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_dev_.c_str(), IFNAMSIZ - 1);
    const bool up = (::ioctl(fd, SIOCGIFFLAGS, &ifr) == 0) &&
                    (ifr.ifr_flags & IFF_UP);
    ::close(fd);
    return up;
}

void MandaCanBridge::tryRecoverCanLink() {
    if (!receive_running_.load() || !rclcpp::ok()) {
        return;
    }
    // 1s 节流: 接收超时本身就是 100ms 一次, 不必每帧都查
    const int64_t now_ms = steadyNowMs();
    if (now_ms - last_can_recover_ms_.load() < 1000) {
        return;
    }
    last_can_recover_ms_.store(now_ms);

    int idx = 0;
    const bool usable = canLinkUsable(idx);
    const bool ifindex_ok = (idx > 0 && idx == can_ifindex_);
    // ★ 2026-12-01：TX 正常但 RX 静默 ★
    //   设备重新枚举后 ifindex 可能不变（实测 5 → 6，也见过同号复用），
    //   IFF_UP 也正常，但内核已在 NETDEV_UNREGISTER 时把本 socket 从
    //   CAN 接收链上摘除 ⇒ read() 永远超时、TX 却继续计数。
    //   唯一能发现它的判据是"多久没收到任何一帧"。
    const int64_t rx_age = canRxAgeMs(now_ms);
    const bool rx_silent = rx_age > static_cast<int64_t>(can_rx_recover_ms_);
    if (usable && ifindex_ok && can_socket_.load() >= 0 && !rx_silent) {
        return;     // 链路正常
    }

    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "CAN %s 链路异常 (exists=%d ifindex=%d 旧=%d socket=%d rx_silent=%d), "
        "尝试自动恢复...",
        can_dev_.c_str(), idx > 0 ? 1 : 0, idx, can_ifindex_,
        can_socket_.load(), rx_silent ? 1 : 0);

    // ---- 1. 重新配置接口 (重新枚举后 bitrate 与 UP 都会丢失) ----
    //   ★ 2026-12-01：接口本来就 UP、ifindex 也没变（只是 RX 通道死了）时
    //     不重跑 `ip link` —— 它要 sudo，无人值守时会卡在密码提示上，
    //     把接收线程一起拖死。这种情况只需要重建 socket。
    if (use_system_can_setup_ && !(usable && rx_silent)) {
        const std::string set_bitrate = "sudo ip link set " + can_dev_ +
            " type can bitrate " + std::to_string(bitrate_) + " 2>/dev/null";
        std::system(set_bitrate.c_str());
        const std::string set_up = "sudo ip link set up " + can_dev_ +
            " 2>/dev/null";
        std::system(set_up.c_str());
    }

    int new_idx = 0;
    if (!canLinkUsable(new_idx)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "CAN %s 仍不可用 (USB 可能已拔出), 1s 后重试", can_dev_.c_str());
        return;     // 保留旧 socket, 等设备回来再重建
    }

    // ★ 2026-12-01：仅"RX 静默"触发重建时，5 s 一次即可。
    //   底盘彻底不回帧时，每秒 close/bind 一次毫无意义，还会不断打断 TX。
    if (rx_silent && ifindex_ok) {
        if (now_ms - last_can_rx_rebuild_ms_.load() < 5000) {
            return;
        }
        last_can_rx_rebuild_ms_.store(now_ms);
        RCLCPP_WARN(this->get_logger(),
            "CAN %s 接收通道已静默 %.0f ms（TX 正常），重建 socket 以重新注册接收",
            can_dev_.c_str(), static_cast<double>(rx_age));
    }

    reopenCanSocketOnly();
}

// ============================================================
// ★ 2026-12-01：只重建 CAN socket（不重跑 ip link）★
// ------------------------------------------------------------
// 与 tryRecoverCanLink() 的区别：这里不调用 sudo/ip link，纯粹
// close + socket + bind + SO_RCVTIMEO。
// 用途：PCAN-USB 重新枚举后 ifindex 可能不变、接口也 UP，但旧 socket
//   的接收注册已被 NETDEV_UNREGISTER 摘除（TX 仍可用）—— 只能用
//   "重建 socket"修复。
// 注意：TX 线程可能正在写 can_socket_，与既有的自动恢复路径风险相同
//   （write 失败只会打节流告警，下一拍继续重试）。
// ============================================================
void MandaCanBridge::reopenCanSocketOnly() {
    if (can_socket_.load() >= 0) {
        ::close(can_socket_.load());
        can_socket_ = -1;
    }

    int s = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) {
        RCLCPP_ERROR(this->get_logger(),
            "CAN 重连失败: socket() errno=%d: %s", errno, std::strerror(errno));
        return;
    }
    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_dev_.c_str(), IFNAMSIZ - 1);
    if (::ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
        RCLCPP_ERROR(this->get_logger(),
            "CAN 重连失败: SIOCGIFINDEX errno=%d: %s", errno, std::strerror(errno));
        ::close(s);
        return;
    }
    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        RCLCPP_ERROR(this->get_logger(),
            "CAN 重连失败: bind errno=%d: %s", errno, std::strerror(errno));
        ::close(s);
        return;
    }
    struct timeval rcv_timeout{};
    rcv_timeout.tv_sec = 0;
    rcv_timeout.tv_usec = 100000;
    ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &rcv_timeout, sizeof(rcv_timeout));

    can_socket_ = s;
    can_ifindex_ = ifr.ifr_ifindex;
    RCLCPP_WARN(this->get_logger(),
        "CAN %s socket 已重建 (ifindex=%d)，等待底盘反馈重新建立里程计",
        can_dev_.c_str(), can_ifindex_);
}

// ============================================================
// ★ 2026-12-01：CAN 接收断流判定 ★
// ------------------------------------------------------------
// 只认"最近一次收到任意 CAN 帧"的本地单调时钟。
// 从未收到过（last=0）时，用"距进程启动的时长"代替：
//   桥启动后底盘一直不回帧同样是断流（现场 18:17 就会这样），
//   超过 can_rx_recover_ms 后照样要报故障、发零速里程计。
//   注意：正常上电时底盘在 1 s 内即开始广播，3 s 宽限足够。
// ============================================================
int64_t MandaCanBridge::canRxAgeMs(int64_t now_ms) const {
    const int64_t last = last_rx_frame_ms_.load();
    const int64_t base = (last > 0) ? last : bridge_start_ms_;
    return now_ms - base;
}

bool MandaCanBridge::canRxStale(int64_t now_ms) const {
    const int64_t last = last_rx_frame_ms_.load();
    if (last <= 0) {
        // 从未收到：启动宽限期用 can_rx_recover_ms（正常 <1 s 就有帧）
        return (now_ms - bridge_start_ms_) >
               static_cast<int64_t>(can_rx_recover_ms_);
    }
    return (now_ms - last) > static_cast<int64_t>(can_rx_timeout_ms_);
}

// ============================================================
// ★ 2026-12-01：发布"位姿冻结 + 零速度"的 /odom_wheel ★
// ------------------------------------------------------------
// 为什么必须发布（而不是"不发"）：
//   robot_localization 对输入没有超时机制，没有新测量时会保持上一次
//   速度继续预测。2026-12-01 18:17 的 PCAN 掉线就是这样让
//   odom_combined→base_footprint 以 0.19~0.43 m/s 一直往前跑。
// 这里把 twist 明确置 0（协方差取小值 = "确信静止"），EKF 立即停住。
// 位姿用当前积分值（不再推进）—— 宁可冻结，也不能让位姿自己飞。
// 调用方必须已持 velocity_mutex_。
// ============================================================
void MandaCanBridge::publishZeroOdom() {
    auto odom = nav_msgs::msg::Odometry();
    odom.header.stamp = this->now();
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = base_frame_id_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0, 0, th_);
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    // twist 全 0：明确告诉 EKF "现在没有速度"
    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.angular.z = 0.0;
    const double zero_twist_cov[36] = {
        1.0e-4, 0, 0, 0, 0, 0,
        0, 1.0e-4, 0, 0, 0, 0,
        0, 0, 1.0e-6, 0, 0, 0,
        0, 0, 0, 1.0e-6, 0, 0,
        0, 0, 0, 0, 1.0e-6, 0,
        0, 0, 0, 0, 0, 1.0e-4
    };
    std::copy(std::begin(zero_twist_cov), std::end(zero_twist_cov),
              odom.twist.covariance.begin());
    odom_pub_->publish(odom);
}

bool MandaCanBridge::sendWheelSpeeds(float v_fl, float v_rl, float v_fr, float v_rr) {
    struct can_frame frame;
    frame.can_id = 0x403;
    frame.can_dlc = 8;
    speedToCanBytes(v_fl, frame.data[0], frame.data[1]);
    speedToCanBytes(v_rl, frame.data[2], frame.data[3]);
    speedToCanBytes(v_fr, frame.data[4], frame.data[5]);
    speedToCanBytes(v_rr, frame.data[6], frame.data[7]);
    return sendFrame(frame);
}

bool MandaCanBridge::sendSteerAngles(float a_fl, float a_rl, float a_fr, float a_rr) {
    struct can_frame frame;
    frame.can_id = 0x404;
    frame.can_dlc = 8;
    angleToCanBytes(a_fl, frame.data[0], frame.data[1]);
    angleToCanBytes(a_rl, frame.data[2], frame.data[3]);
    angleToCanBytes(a_fr, frame.data[4], frame.data[5]);
    angleToCanBytes(a_rr, frame.data[6], frame.data[7]);
    return sendFrame(frame);
}

bool MandaCanBridge::sendAckermannCommand(float speeds[4], float angles[4]) {
    bool ok = sendWheelSpeeds(speeds[0], speeds[1], speeds[2], speeds[3]);
    ok = sendSteerAngles(angles[0], angles[1], angles[2], angles[3]) && ok;
    return ok;
}

// ============================================================
// manda V2.06: 0x401 运动模式切换
//   0x08 = 用户自主控制 (Ackermann: 0x403/0x404)
//   0x04 = 自旋转模式 (只收 0x402 的 Vz, VCU 自动摆四轮)
// 切换后需保持静默 >= mode_switch_silence_ms_ (协议要求 200ms)
// manda V2.08: 正常路径只发 0x01 (前后轮阿克曼); 0x04 仅作为兜底
// ============================================================
// ============================================================
// manda V2.18: 切换到 0x01 前后轮阿克曼 (本车唯一的运动模式)
// ------------------------------------------------------------
// 【原地自旋 0x04 已被彻底移除, 且此接口不再接受任何模式参数】
//   早期版本是 sendModeSwitch(uint8_t mode), 靠"拒绝 0x04"来保证安全;
//   那仍然留下了一个"传入任意模式"的入口。
//   现在改为无参形式: 帧内容在函数内部写死为 0x01,
//   调用方无法传入 0x04 / 0x02 / 0x08 等任何其它值 ——
//   不是"被拒绝", 而是根本"构造不出来"。
// 时序要求: 发出前后需保持 >= mode_switch_silence_ms_ 的完全静默
//   (协议要求 200ms; 静默期内发 0x402 会让底盘放弃模式切换)。
// ============================================================
bool MandaCanBridge::sendModeSwitch(uint8_t target_mode) {
    // ★ 2026-10-28: 允许 0x01 / 0x02 / 0x04。
    //   0x08/0x10 仍不允许从控制器主动请求（见 manda_mode::isRequestedMode）。
    if (!manda_mode::isRequestedMode(target_mode)) {
        RCLCPP_ERROR(this->get_logger(),
            "[MODE-REQUEST] 非法目标模式 0x%02X (仅允许 0x01/0x02/0x04), 拒绝发送",
            target_mode);
        return false;
    }

    struct can_frame frame{};
    frame.can_id = 0x401;
    frame.can_dlc = 1;
    frame.data[0] = target_mode;

    const bool ok = sendFrame(frame);
    if (ok) {
        // 静默期基准: 本帧发出后 >= mode_switch_silence_ms_ 不得再发任何帧
        mode_cmd_sent_ts_ = std::chrono::steady_clock::now();
        // 2026-10-26: 静默窗口与"只接受请求后新反馈"都由 bridge_guard 管理，
        //   记录此刻的真实 0x104 序号，之后 seq 小于等于它的帧一律不算确认。
        silence_.setDurationMs(mode_switch_silence_ms_);
        silence_.onModeRequestSent(steadyNowMs());
        mode_req_.onRequest(target_mode, fb_seq_.load(), steadyNowMs());
        const char * name = (target_mode == manda_mode::SPIN)
            ? "SPIN 原地自旋"
            : (target_mode == manda_mode::CRAB ? "CRAB 四轮同向斜移" : "前后轮阿克曼");
        RCLCPP_INFO(this->get_logger(),
            "[MODE-REQUEST] 0x401 Byte0=0x%02X (%s) | 静默 %.0fms 起, "
            "只接受 fb_seq>%u 的新反馈",
            target_mode, name, silence_.durationMs(), mode_req_.requestSeq());
    }
    return ok;
}

// ============================================================
// manda V2.17: 0x402 整车速度控制 —— 本车【唯一】的运动指令出口
// ------------------------------------------------------------
// 协议 V1.24: DLC=8, Vx/Vy/Vz 均为 int16 (m/s ×1000 与 rad/s ×1000),
//             Byte[6]/Byte[7] 为预留 (填 0)。
//   0x01 前后轮阿克曼: VCU 只认 Vx 与 Vz (Vy 必须为 0)
//   0x08 用户逐轮控制: 本帧无效 (那个模式用 0x403/0x404)
// 注: 协议里的 0x02 斜移 / 0x04 自旋本车不使用;
//     模式切换只有无参的 sendAckermannModeSwitch() 一个入口。
//
// ---- 阿克曼运动约束 (在 CAN 最终出口强制执行) ----
// 只有前后轮阿克曼一种运动方式, 数学上可接受的速度组合为:
//     |Vx| >= min_moving_speed  →  |Vz| <= |Vx| / R_min   (沿圆弧行驶)
//     |Vx| <  min_moving_speed  →  Vx = 0 且 Vz = 0       (停车)
// 被禁止的只有 "Vx=0 且 Vz≠0" (原地旋转), 因为阿克曼几何下前轮
//   必须依靠车身前进才能产生横摆, 静止时无论怎么打方向盘都不会转。
//
// 为何要放在这一层 (而不是只靠 cmdVelCallback):
//   cmdVelCallback 只能检查"刚收到的指令"。velocityLoop 里还有一层
//   加速度斜坡 approach(): 减速时 cmd_vx_ 从 0.10 依次经过
//   0.005 / 0.002 / ... 趋近 0, 若此刻 cmd_vz_ 仍为 0.10, 就会拼出
//   一帧 "Vx≈0 且 Vz≠0"。在本函数(0x402 唯一出口)整形, 可保证
//   不论指令来自 MPPI / 行为树 / 速度斜坡 / 调试脚本,
//   总线上绝不会出现会引起原地旋转的速度组合。
//
// ⚠ 绝不能把 Vz 一律置零 —— 那会连正常拐弯一起干掉。
//   这里只是在 |Vx| 足够时按 R_min 限制 |Vz|, 在 |Vx| 太小时才归零。
// ============================================================
// ============================================================
// 2026-10-23: 底盘运动模式状态发布
// ------------------------------------------------------------
// 只读接口：不参与任何控制决策，仅把内部状态暴露给外部节点。
// 用途：航点程序在 Spin 之后需要确认「已回到 0x01 且切换完成」，
//       否则只能靠 odom 速度间接推测。
// 布局见头文件注释：
//   [0]=实际模式字(0x104 Byte0) [1]=motion_state 编码
//   [2]=estop                  [3]=1 表示 0x01 已确认且 ACTIVE_01
// ============================================================
int MandaCanBridge::motionStateCode() const {
    switch (motion_state_) {
        case MotionState::WAIT_CONTROL:      return kStateWaitControl;
        case MotionState::PREPARE_01:        return kStatePrepare01;
        case MotionState::WAIT_01:           return kStateWait01;
        case MotionState::ACTIVE_01:         return kStateActive01;
        case MotionState::PREPARE_04:        return kStatePrepare04;
        case MotionState::WAIT_04:           return kStateWait04;
        case MotionState::ACTIVE_04:         return kStateActive04;
        case MotionState::PREPARE_RETURN_01: return kStatePrepareReturn01;
        case MotionState::WAIT_RETURN_01:    return kStateWaitReturn01;
        case MotionState::REMOTE_OVERRIDE:   return kStateRemoteOverride;
        case MotionState::MODE_ERROR:        return kStateModeError;
        case MotionState::PREPARE_02:        return kStatePrepare02;
        case MotionState::WAIT_02:           return kStateWait02;
        case MotionState::ACTIVE_02:         return kStateActive02;
        case MotionState::STOP_TIMEOUT:      return kStateStopTimeout;
    }
    return kStateWaitControl;
}

// ============================================================
// 当前状态期望的底盘模式（用于模式异常判定与状态发布）
// ============================================================
uint8_t MandaCanBridge::expectedModeForState() const {
    switch (motion_state_) {
        case MotionState::ACTIVE_02:
        case MotionState::PREPARE_02:
        case MotionState::WAIT_02:
            return manda_mode::CRAB;
        case MotionState::ACTIVE_04:
        case MotionState::PREPARE_04:
        case MotionState::WAIT_04:
            return manda_mode::SPIN;
        default:
            return manda_mode::FRONT_REAR_ACKERMANN;
    }
}

// ============================================================
// 2026-10-26: 可扩展状态消息
// ------------------------------------------------------------
// 与旧话题 /chassis/motion_mode 的区别（旧话题保持不变，避免破坏消费者）：
//   * fb_seq / fb_age_sec 来自【真实 0x104 帧到达时刻】，
//     不是本话题的发布时刻 —— 缓存重发不会被误认为新反馈；
//   * 带执行权 owner/token、四轮轮速轮角、轮角验证结果、故障位。
// ============================================================
void MandaCanBridge::publishMotionState() {
    if (!state_pub_) {
        return;
    }
    manda_motion_interfaces::msg::MotionState msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_footprint";
    const auto ownerSnap = ownerSnapshot();
    msg.actual_mode = state_.current_mode;
    msg.requested_mode = requested_mode_.load();
    msg.stage = static_cast<uint8_t>(motionStateCode());
    msg.switch_in_progress = (state_.mode_switch_state != 0x00);
    const uint8_t expected = expectedModeForState();
    const bool active_state =
        (motion_state_ == MotionState::ACTIVE_01 ||
         motion_state_ == MotionState::ACTIVE_02 ||
         motion_state_ == MotionState::ACTIVE_04);
    msg.mode_ready = active_state && (state_.current_mode == expected) &&
                     (state_.mode_switch_state == 0x00);
    msg.estop = is_estopped_.load() || hw_estop_active_.load();
    msg.remote_override = remote_override_.load();
    msg.owner = static_cast<uint8_t>(ownerSnap.kind);
    msg.owner_token = ownerSnap.token;
    msg.control_mode = control_mode_.load();
    msg.fb_seq = fb_seq_.load();
    const int64_t last104 = last_104_ms_.load();
    if (last104 > 0) {
        msg.fb_age_sec = static_cast<float>(
            static_cast<double>(steadyNowMs() - last104) / 1000.0);
    } else {
        msg.fb_age_sec = -1.0f;   // 从未收到过真实 0x104
    }
    msg.mode_switch_silence_ms =
        static_cast<uint32_t>(mode_switch_silence_ms_);
    msg.vx = state_.motion_vx;
    msg.vy = state_.motion_vy;
    msg.vz = state_.motion_vz;
    for (int i = 0; i < 4; ++i) {
        msg.wheel_speed[i] = state_.wheel_speed[i];
        msg.steer_angle[i] = state_.steer_angle[i];
    }
    msg.wheel_angle_verified = crab_wheels_verified_;
    msg.crab_start_verified = crab_allow_unverified_start_;
    msg.fault_flags = static_cast<uint8_t>(fault_flags_.load() & 0xFF);
    msg.reason = getReason();
    state_pub_->publish(msg);
}

void MandaCanBridge::publishChassisMode() {
    if (!mode_pub_) {
        return;
    }
    std_msgs::msg::Int32MultiArray msg;
    msg.data.resize(4);
    msg.data[0] = static_cast<int32_t>(state_.current_mode);
    const int code = motionStateCode();
    msg.data[1] = code;
    msg.data[2] = (is_estopped_ || hw_estop_active_) ? 1 : 0;
    msg.data[3] = (state_.current_mode == 0x01 && code == kStateActive01) ? 1 : 0;
    mode_pub_->publish(msg);
}

bool MandaCanBridge::sendVelocityCommand(float vx, float vy, float vz) {
    // ============================================================
    // ★ 2026-10-26: 0x02 斜移态 ★
    // ------------------------------------------------------------
    // 协议规定 0x02 下 0x402 只认 Vx/Vy，Vz 必须为 0。
    // 这里【绝不能】套用下面 0x01 的 "|Vx| < min_moving_speed 就整帧归零"
    // 规则 —— 纯横移时 Vx 恰为 0，一归零横移就永远发不出去。
    // 停驶判据一律用合速度 sqrt(Vx²+Vy²)。
    // ============================================================
    if (motion_state_ == MotionState::ACTIVE_02) {
        const double sp = manda_policy::combinedSpeed(vx, vy);
        float out_vx = vx;
        float out_vy = vy;
        if (!std::isfinite(out_vx) || !std::isfinite(out_vy) ||
            sp < crab_limits_.min_moving_speed)
        {
            out_vx = 0.0f;
            out_vy = 0.0f;
        } else {
            // 最终出口再限幅一次（斜坡/外部都可能绕过入口整形）
            const double k_max = crab_limits_.max_speed;
            if (sp > k_max) {
                const double k = k_max / sp;
                out_vx = static_cast<float>(out_vx * k);
                out_vy = static_cast<float>(out_vy * k);
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[CRAB-LIMIT] 合速度 %.4f -> %.4f (Vx=%.4f Vy=%.4f)",
                    sp, k_max, static_cast<double>(out_vx), static_cast<double>(out_vy));
            }
        }
        struct can_frame cf;
        cf.can_id = 0x402;
        cf.can_dlc = 8;
        speedToCanBytes(out_vx, cf.data[0], cf.data[1]);   // Vx
        speedToCanBytes(out_vy, cf.data[2], cf.data[3]);   // Vy
        speedToCanBytes(0.0f, cf.data[4], cf.data[5]);     // Vz 强制 0
        cf.data[6] = 0;
        cf.data[7] = 0;
        return sendFrame(cf);
    }

    // ============================================================
    // ★ 2026-09-28: 0x04 自旋态跳过阿克曼低速判断 ★
    // ------------------------------------------------------------
    // 0x04 下协议只认 0x402 的 Vz (VCU 自动摆四轮做原地自旋),
    // 因此 Vx 必然为 0 —— 若走下面的 min_moving_speed_ 分支,
    // 会把要发的 Vz 一并归零, 车就永远转不起来。
    // 这里单独短路, 并做 max_spin_angular_vel_ 硬限幅。
    // ============================================================
    if (motion_state_ == MotionState::ACTIVE_04) {
        const float spin_wz = std::clamp(
            vz,
            -static_cast<float>(max_spin_angular_vel_),
             static_cast<float>(max_spin_angular_vel_));

        struct can_frame sf;
        sf.can_id = 0x402;
        sf.can_dlc = 8;
        speedToCanBytes(0.0f, sf.data[0], sf.data[1]);   // Vx = 0
        speedToCanBytes(0.0f, sf.data[2], sf.data[3]);   // Vy = 0
        speedToCanBytes(spin_wz, sf.data[4], sf.data[5]); // Vz = 自旋角速度
        sf.data[6] = 0;
        sf.data[7] = 0;
        return sendFrame(sf);
    }

    const float abs_vx = std::abs(vx);

    if (abs_vx < static_cast<float>(min_moving_speed_)) {
        if (std::abs(vz) > 1e-6f) {
            // |Vx| 低于最低行驶速度: 归零 + 停止。
            // ⚠ 日志措辞说明 (2026-09-28 修正):
            //   这里被拦下的大多【不是】真正意义的原地旋转请求, 而是
            //   MPPI 为“微调航向”产生的极低速阿克曼圆弧, 如
            //       (vx=0.0002, wz=0.0004) -> R = vx/wz = 0.50m —— 几何上完全合法,
            //   只是 |Vx| 已低于 min_moving_speed, 车辆物理上走不出这条曲线。
            //   真正的原地旋转 (vx=0, wz≣0) 已改由 spin_intent 通路处理:
            //   它会在入口层被识别 -> 切 0x04 -> 走上面的 ACTIVE_04 短路。
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[ACKERMANN-STOP] 低速阿克曼命令归零: |Vx|=%.4f < %.4f (wz=%.4f, "
                "若 Vx≠0 则 R=%.3fm 几何合法; 真自旋需经 spin_intent 切 0x04)",
                static_cast<double>(abs_vx), min_moving_speed_,
                static_cast<double>(vz),
                std::abs(vz) > 1e-9f
                    ? static_cast<double>(abs_vx / std::abs(vz)) : 0.0);
        }
        vx = 0.0f;
        vy = 0.0f;
        vz = 0.0f;
    } else {
        // |Vx| 足够: 按 R >= R_min 限制 |Vz| (走圆弧, 保留正常转弯能力)
        const float max_curve_wz =
            static_cast<float>(abs_vx / native_min_turning_radius_);
        if (std::abs(vz) > max_curve_wz) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[ACKERMANN-CURVE] |Vz| %.4f -> %.4f (Vx=%.4f, R_min=%.2fm)",
                static_cast<double>(std::abs(vz)),
                static_cast<double>(max_curve_wz),
                static_cast<double>(vx), native_min_turning_radius_);
            vz = (vz > 0.0f) ? max_curve_wz : -max_curve_wz;
        }
        vy = 0.0f;   // 阿克曼无横向速度
    }

    struct can_frame frame;
    frame.can_id = 0x402;
    frame.can_dlc = 8;   // 协议 V1.24: DLC=8, Byte6/Byte7 为预留
    speedToCanBytes(vx, frame.data[0], frame.data[1]);
    speedToCanBytes(vy, frame.data[2], frame.data[3]);
    speedToCanBytes(vz, frame.data[4], frame.data[5]);
    frame.data[6] = 0;
    frame.data[7] = 0;
    return sendFrame(frame);
}

// ============================================================
// manda V2.17: 运动状态机 —— 纯前后轮阿克曼 (只使用 0x01)
// ------------------------------------------------------------
// 时序规范:
//   WAIT_CONTROL      : 等 0x100 Byte[1]==0x02, 一个字节都不发
//   PREPARE_01        : 静默满 250ms → 0x401#01 → WAIT_01
//   WAIT_01           : 等 0x104=(01,00) 且静默期满 → ACTIVE_01; 超时 → 恢复
//   ACTIVE_01         : 周期下发 0x402(Vx, 0, Vz)   ← 唯一的运动状态
//   PREPARE_RETURN_01 : 静默 250ms → 0x401#01 → WAIT_01 (异常恢复兜底)
//   REMOTE_OVERRIDE   : 人工接管, 完全静默, 不抢控制权
//   MODE_ERROR        : 自动恢复预算耗尽, 锁存静默, 需人工重启/交还控制权
// 【已删除】原 PREPARE_SPIN_04 / WAIT_SPIN_04 / AUTO_SPIN_04 /
//   EXIT_GRACE_04 四个状态 (0x04 原地自旋), 详见文件末尾说明。
// 核心原则: 任何 0x401 前后必须保证 >= mode_switch_silence_ms_ 的完全静默,
//           否则模式切换会被正在发送的 0x402 打断 (实测已确认)。
// ============================================================
namespace {
inline double steadyElapsedMs(const std::chrono::steady_clock::time_point &from) {
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - from).count();
}

// 底盘上报模式 → 人类可读名称 (仅用于日志)
// 只命名本车真正可能遇到的模式。
// 【0x04 必须在此列出】2026-09 实测确认 VCU 支持 0x04 自旋; 若此处漏掉,
//   自旋链路的所有 [MODE] 日志都会退化成 "(unexpected)", 极难排查。
//   注: 兜底分支 default 保留, 用于捕捉 0x02 蟹行等非预期接管态。
inline const char *modeName(uint8_t mode) {
    switch (mode) {
        case manda_mode::FRONT_REAR_ACKERMANN: return "0x01 front/rear Ackermann";
        case manda_mode::CRAB:                 return "0x02 crab";
        case manda_mode::SPIN:                 return "0x04 spin";
        case manda_mode::INDIVIDUAL:           return "0x08 individual";
        case manda_mode::PARK:                 return "0x10 park";
        default:                               return "unexpected";
    }
}
}  // namespace

// ============================================================
// 进入新状态: 统一复位状态计时器
// ------------------------------------------------------------
// 所有状态迁移都必须经过这里, 避免某条分支忘记更新 state_enter_ts_
// 而让静默计时/超时判定基于一个陈旧的时间戳。
// ============================================================
void MandaCanBridge::enterState(MotionState s) {
    motion_state_ = s;
    state_enter_ts_ = std::chrono::steady_clock::now();
    // 2026-09-28: 新增状态标志复位, 供 0x04 流程使用
    zero_frame_sent_ = false;
    mode_confirmed_ = false;
    // 2026-10-26: 0x02 / 停车确认标志复位
    //   停车确认窗口必须从【进入本状态】重新起算，
    //   否则上一个状态累积的"已稳定"会把本次切换直接放行。
    stop_check_.reset();
    // 切模式期间不允许留任何待发速度（含 0x02 斜坡）
    crab_vel_.clear();
    crab_ramp_.reset();
    crab_ramp_active_ = false;
    crab_steer_ok_counter_ = 0;
    crab_wheels_verified_ = false;
    // 每次状态迁移都要复位"等轮角"阶段：
    //   否则上一次会话的计时会被带进来，新一段刚起步就被判超时。
    crab_settle_active_ = false;
    crab_start_ts_ = std::chrono::steady_clock::now();
    if (s != MotionState::ACTIVE_02) {
        crab_ramp_.reset();
    }
    // 交接边界必须清空上一来源的目标/输出缓存。
    // PREPARE_04 例外保留 pending_spin_wz_：它是本次 Nav2 或专用
    // Spin 刚收到的、还要经过新鲜度检查的旋转意图，不能在 enterState
    // 中被清成 0；其余模式切换都必须清掉旧的旋转目标。
    const bool clear_motion_cache =
        s == MotionState::WAIT_CONTROL ||
        s == MotionState::PREPARE_01 ||
        s == MotionState::PREPARE_04 ||
        s == MotionState::PREPARE_02 ||
        s == MotionState::PREPARE_RETURN_01 ||
        s == MotionState::STOP_TIMEOUT ||
        s == MotionState::MODE_ERROR ||
        s == MotionState::REMOTE_OVERRIDE;
    if (clear_motion_cache)
    {
        manda_policy::clearMotionTargetsForTransition(
            target_vx_, target_vy_, target_vz_, cmd_vx_, cmd_vy_, cmd_vz_,
            pending_spin_wz_, s == MotionState::PREPARE_04);
    }

    // ============================================================
    // ★ 2026-10-29：0x04 进入门控的复位点 ★
    // ------------------------------------------------------------
    //   只有回到 ACTIVE_01 才允许发起**下一次**进入请求。
    //   这样"同一次旋转只进入一次准备状态"：即使旋转指令在
    //   PREPARE_04/WAIT_04 期间持续到来，也不会重复触发 0x401。
    //   实测旧行为下一条导航目标里 0x04 进出 5 次，
    //   每次切换 0.65~1.2 s，净转角≈0 → 5 s 位移不足 0.10 m → ABORTED。
    // ============================================================
    if (s == MotionState::ACTIVE_01) {
        manda_motion::rearmSpinEnter(spin_enter_state_);
        // 回到正常行驶：清掉上一次会话的指令新鲜度基线
        spin_sec_since_intent_ = -1.0;
        spin_sec_since_pending_ = -1.0;
    }
    // 注意：进入 PREPARE_04 时**不**重置 spin_sec_since_intent_ ——
    //   保持窗口要按"距上次真正收到旋转指令"来算，而不是按进入时刻。
    //   否则切换期间指令已经消失，进去以后还要多等一个完整窗口。
}

// ============================================================
// 反馈静止判定 (用于切模式前的"车已停稳"门控)
// ------------------------------------------------------------
// 0x104 上报的 motion_vx/vy/vz 是底盘实际运动速度。
// 阈值 0.01 略大于反馈量化步长, 又远小于任何有效行驶速度。
// ============================================================
bool MandaCanBridge::feedbackStopped() const {
    return std::abs(state_.motion_vx) < 0.01f &&
           std::abs(state_.motion_vy) < 0.01f &&
           std::abs(state_.motion_vz) < 0.01f;
}

// ============================================================
// 按"底盘当前实际模式"发送匹配的零速停车帧
// ------------------------------------------------------------
// 应用场景: 退出运行态、模式异常、人工接管前的最后停车。
// 必须按底盘真实模式选帧型, 用错帧型会被底盘忽略, 导致停不下来:
//   0x08 用户逐轮控制 → 0x403 四轮线速度全 0
//   其它 (含 0x01 / 未知)  → 0x402 整车速度 Vx=Vy=Vz=0
// 注意: 调用方需已持 velocity_mutex_, 且控制权仍在 CAN (allowMotionTx)。
// ============================================================
void MandaCanBridge::sendZeroForConfirmedMode(uint8_t mode) {
    if (!allowMotionTx()) {
        return;   // 控制权已不在 CAN 手里, 不可再发任何运动帧
    }

    if (mode == manda_mode::INDIVIDUAL) {
        // 用户逐轮控制 (LEGACY): 四轮线速度清零
        sendWheelSpeeds(0.0f, 0.0f, 0.0f, 0.0f);
    } else {
        // 0x01 前后轮阿克曼 (以及任何其它值): 整车速度清零 (0x402)
        // V2.17: 不再区分 0x02/0x04 —— 它们不是本车会进入的模式,
        //        统一用 0x402 停车是最安全的做法。
        sendVelocityCommand(0.0f, 0.0f, 0.0f);
    }
}

// ============================================================
// 模式异常/切换失败时的统一恢复入口
// ------------------------------------------------------------
// 处理: 先按实际模式发零速停车 → 进 PREPARE_RETURN_01 静默 250ms
//       → 发一次 0x401#01 → WAIT_01
// 预算限制: resync_retry_count_ 与 MODE_ERROR 共享同一预算, 避免
//   "异常 → 恢复 → 再异常" 在遥控器残留模式时变成无限循环。
// ============================================================
void MandaCanBridge::scheduleRecoveryTo01(const char *reason, uint8_t observed_mode) {
    // 先停止一切速度输出 (按底盘实际模式选帧型)
    if (motion_state_ == MotionState::ACTIVE_01 ||
        motion_state_ == MotionState::ACTIVE_02 ||
        motion_state_ == MotionState::ACTIVE_04)
    {
        sendZeroForConfirmedMode(observed_mode);
    }

    mode_mismatch_streak_ = 0;
    cmd_vx_ = 0.0f;
    cmd_vy_ = 0.0f;
    cmd_vz_ = 0.0f;
    crab_ramp_.reset();
    // 2026-10-26: 模式异常时执行权必须一并回收，否则 CrabToPose 会以为
    // 自己仍有执行权而持续下发速度，与恢复流程打架。
    if (ownerSnapshot().kind != OWNER_NONE) {
        setReason(std::string("模式异常恢复: ") + reason);
        clearOwner("scheduleRecoveryTo01");
    }
    fault_flags_.fetch_or(kFaultModeTimeout);

    if (resync_retry_count_ >= kMaxAutoRecovery) {
        enterState(MotionState::MODE_ERROR);
        RCLCPP_ERROR(this->get_logger(),
            "[MODE] %s (0x104 报 0x%02X %s): 自动恢复预算已用尽 %d/%d "
            "-> MODE_ERROR 锁存, 保持静默, 需人工重启或交还控制权",
            reason, observed_mode, modeName(observed_mode),
            resync_retry_count_, kMaxAutoRecovery);
        return;
    }

    ++resync_retry_count_;
    enterState(MotionState::PREPARE_RETURN_01);
    RCLCPP_WARN(this->get_logger(),
        "[MODE] %s (0x104 报 0x%02X %s): 停发速度 -> 停车确认 -> 静默 %.0fms -> "
        "0x401#01 (消耗自动恢复预算 %d/%d)",
        reason, observed_mode, modeName(observed_mode),
        mode_switch_silence_ms_, resync_retry_count_, kMaxAutoRecovery);
}

// ============================================================
// 2026-10-26: 运动执行权 / 停车确认 / 0x02 轮角验证
// ============================================================

void MandaCanBridge::setReason(const std::string & r) {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    last_reason_ = r;
}

std::string MandaCanBridge::getReason() const {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    return last_reason_;
}

// ------------------------------------------------------------
// 0x401 前后的静默窗口
// ------------------------------------------------------------
// 协议硬性要求：0x401 发出后 >= 200ms 内不得发任何上位机 CAN 帧，
// 否则底盘会放弃模式切换。这里统一成一个判据，被所有 PREPARE_* 状态使用，
// 保证"零速帧"也不会插进静默窗口。
bool MandaCanBridge::silenceWindowOpen() const
{
    return silence_.blocked(steadyNowMs());
}

MandaCanBridge::OwnerSnapshot MandaCanBridge::ownerSnapshot() const
{
    std::lock_guard<std::mutex> lock(owner_mutex_);
    OwnerSnapshot s;
    s.kind = owner_.kind();
    s.token = owner_.token();
    s.name = owner_.name();
    return s;
}

bool MandaCanBridge::ownerAllows(int src) const
{
    std::lock_guard<std::mutex> lock(owner_mutex_);
    return owner_.allows(src, steadyNowMs());
}

// token==0 表示"调用方不带令牌"（旧调用方式），仅在执行权空闲时放行
bool MandaCanBridge::ownerTokenValid(uint32_t token) const
{
    std::lock_guard<std::mutex> lock(owner_mutex_);
    if (token == 0) {
        return owner_.kind() == OWNER_NONE;
    }
    return owner_.tokenValid(token, steadyNowMs());
}

void MandaCanBridge::clearOwner(const char * why)
{
    OwnerSnapshot snap;
    {
        std::lock_guard<std::mutex> lock(owner_mutex_);
        snap.kind = owner_.kind();
        snap.name = owner_.name();
        owner_.release(why);
    }
    // ★ 2026-10-29：执行权已交还 ⇒ 释放态簿记也结束。
    //   不清会让"已释放的旧令牌"一直命中 already_releasing，
    //   把下一位持有者的重复请求误判成 duplicate。
    release_token_ = 0;
    if (snap.kind != OWNER_NONE) {
        RCLCPP_INFO(this->get_logger(),
            "[OWNER] 执行权已释放 (prev=%d, name=%s, reason=%s)",
            snap.kind, snap.name.c_str(), why);
    }
}

void MandaCanBridge::expireOwnerIfNeeded()
{
    const int64_t now = steadyNowMs();
    OwnerSnapshot snap;
    {
        std::lock_guard<std::mutex> lock(owner_mutex_);
        if (!owner_.leaseExpired(now)) {
            return;
        }
        snap.kind = owner_.kind();
        snap.name = owner_.name();
    }
    RCLCPP_WARN(this->get_logger(),
        "[OWNER] 执行权租约超时 (owner=%d, name=%s) -> 主动停车并交还",
        snap.kind, snap.name.c_str());
    setReason("执行权租约超时，已主动停车");
    owner_.release("lease_expired");
    // 清掉一切待发值（目标 + 斜坡 + 缓存）
    target_vx_ = 0.0f;
    target_vy_ = 0.0f;
    target_vz_ = 0.0f;
    cmd_vx_ = 0.0f;
    cmd_vy_ = 0.0f;
    cmd_vz_ = 0.0f;
    crab_vel_.clear();
    crab_ramp_.reset();
    crab_ramp_active_ = false;
    // ★ 2026-10-29：0x04 的目标角速度也必须清 ★
    //   ACTIVE_04 分支每拍发的是 pending_spin_wz_，不看 target_vz_；
    //   只清 target_* 会让"租约过期后继续按旧 wz 旋转"——正是
    //   本轮要禁止的"接管后仍继续运动"。
    pending_spin_wz_ = 0.0f;
    last_spin_wz_ = 0.0f;
    // 会话级状态同步清空：旧会话的保持窗口/新鲜度不得带到新会话
    manda_motion::rearmSpinEnter(spin_enter_state_);
    spin_sec_since_intent_ = -1.0;
    spin_sec_since_pending_ = -1.0;

    // ★ 必须【主动发零帧】，不能只"停发所有帧"★
    //   只停发的话，底盘会继续执行最后一条速度直到 1 s 有效期结束。
    //   帧层门控不再包含执行权（见 bridge_guard.h 说明），所以零帧能发出去；
    //   而【非零】指令在来源回调层就被 OwnerArbiter::allows() 挡住了。
    manda_guard::GateInput gate;
    gate.in_silence = silenceWindowOpen();
    gate.control_known = control_mode_known_.load();
    gate.control_is_can = (control_mode_.load() == 0x02);
    gate.remote_override = remote_override_.load();
    const auto duty = manda_guard::stopDuty(gate);
    if (duty == manda_guard::StopDuty::MustSendZero) {
        sendZeroForConfirmedMode(state_.current_mode);
        RCLCPP_WARN(this->get_logger(),
            "[OWNER] 已发出主动停车零帧 (mode=0x%02X)", state_.current_mode);
    } else {
        RCLCPP_WARN(this->get_logger(),
            "[OWNER] 停车零帧按策略跳过: %s",
            duty == manda_guard::StopDuty::SkipSilence ? "静默窗口内(协议要求)" :
            "人工接管中(不争控制权)");
    }

    if (motion_state_ == MotionState::ACTIVE_02) {
        enterState(MotionState::PREPARE_RETURN_01);
    } else if (motion_state_ == MotionState::ACTIVE_04 ||
        motion_state_ == MotionState::PREPARE_04 ||
        motion_state_ == MotionState::WAIT_04)
    {
        // 0x04 也必须走完整的"停 → 静默 → 0x401#01"，
        // 不能留在 0x04 里等下一个来源接管（0x04 下 /cmd_vel 会被丢）。
        enterState(MotionState::PREPARE_RETURN_01);
    }
}

// ------------------------------------------------------------
// 停车确认（切模式前的硬门控）
// ------------------------------------------------------------
// 实际判定在 manda_guard::StopConfirmation（可离线单测）：
//   1) 必须有【新鲜】的 0x104 与 0x101（超过 200ms 视为不新鲜）；
//   2) 0x104 的 Vx/Vy/Vz 与四轮轮速同时小于阈值；
//   3) 连续满足 stop_confirm_window_ms_ 才算停稳；
//   4) 超时【不】视为停稳 —— 调用方必须转 STOP_TIMEOUT。
// ------------------------------------------------------------
bool MandaCanBridge::updateStopConfirmation(double dt_ms) {
    bool wheels_still = true;
    for (int i = 0; i < 4; ++i) {
        if (std::abs(state_.wheel_speed[i]) > 0.01f) {
            wheels_still = false;
            break;
        }
    }
    manda_guard::StopConfirmation::Input in;
    in.fb_fresh = true;
    in.wheel_fresh = true;
    in.fb_stopped = feedbackStopped();
    in.wheels_still = wheels_still;
    in.last_fb_ms = last_104_ms_.load();
    in.last_wheel_ms = last_101_ms_.load();
    in.now_ms = steadyNowMs();
    in.dt_ms = dt_ms;
    const auto st = stop_check_.update(in);
    if (st == manda_guard::StopConfirmation::State::TimedOut) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[STOP-CHECK] 停车确认超时: 反馈新鲜=%d 轮速静止=%d 速度静止=%d "
            "(fb_age=%lldms, wheel_age=%lldms)",
            static_cast<int>(in.last_fb_ms > 0),
            static_cast<int>(wheels_still),
            static_cast<int>(in.fb_stopped),
            static_cast<long long>(in.now_ms - in.last_fb_ms),
            static_cast<long long>(in.now_ms - in.last_wheel_ms));
    }
    return st == manda_guard::StopConfirmation::State::Confirmed;
}

bool MandaCanBridge::stopConfirmTimedOut() const
{
    return stop_check_.timedOut();
}

void MandaCanBridge::resetStopConfirmation() {
    stop_check_.reset();
}

// ------------------------------------------------------------
// 0x02 四轮转角到位判定
// ------------------------------------------------------------
// 期望方向 = atan2(Vy, Vx)（车体系），单位换算成度。
// 说明（协议没有承诺的部分，代码里不编造）：
//   0x104 的 "切换完成" 只代表运动模式切到了 0x02，
//   【不代表】四轮已经转到本次平移所需的角度。
//   车轮不会凭空知道方向：零速度向量没有方向。
//   因此本函数只能"观测 0x102 是否已经到达期望角度"，
//   不能主动把车轮摆过去。
//   默认配置 (crab_allow_unverified_start_=false) 下，桥在
//   verified 之前不下发非零速度，于是 0x02 实际上无法起步 ——
//   这正是"VCU 起步行为未现场验证时，自动横移保持禁用"。
// ------------------------------------------------------------
bool MandaCanBridge::updateCrabWheelReadiness(double vx, double vy) {
    if (!crab_require_wheel_ready_) {
        crab_wheels_verified_ = true;
        return true;
    }
    if (crab_wheels_verified_) {
        return true;
    }
    if (manda_policy::combinedSpeed(vx, vy) < crab_limits_.min_moving_speed) {
        return false;   // 没有方向，无从判定
    }
    crab_desired_steer_deg_ = manda_policy::crabDirection(vx, vy) * 180.0 / M_PI;
    // ============================================================
    // ★ 2026-10-29：轮角必须与【轮速方向】联合判定 ★
    // ------------------------------------------------------------
    // 物理事实：φ 由 (α, 轮速符号) 共同决定
    //   正转：α = φ      且轮速 > 0
    //   反转：α = φ−180  且轮速 < 0   （例 φ=+92.4° ⇒ α=−87.6° 反转）
    // 旧实现只比角度 ⇒ 反向斜移永远判"未到位"（实测 −87.6° vs 92.4°）；
    // 若只把角度误差改成模 180 ⇒ 角度对、轮速反向时也会被当成到位，
    // 而那时车实际朝 φ+180 走。两种都是错的，必须同时看轮速符号。
    // ============================================================
    bool all_ok = true;
    bool any_angle_only = false;
    bool any_reverse = false;
    int bad_index = -1;
    for (int i = 0; i < 4; ++i) {
        const auto m = manda_policy::matchCrabWheel(
            static_cast<double>(state_.steer_angle[i]),
            crab_desired_steer_deg_,
            static_cast<double>(state_.wheel_speed[i]),
            crab_steer_tol_deg_);
        if (m.reverse_representation) {
            any_reverse = true;
        }
        if (!m.ok()) {
            all_ok = false;
            if (m.angle_only) {
                any_angle_only = true;
            }
            if (bad_index < 0) {
                bad_index = i;
            }
            break;
        }
    }
    if (all_ok) {
        if (crab_steer_ok_counter_ < 1000) {
            ++crab_steer_ok_counter_;
        }
    } else {
        crab_steer_ok_counter_ = 0;
        if (any_angle_only) {
            // 角度对但轮子转的方向相反：继续走会朝期望的反方向移动
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                "[CRAB-WHEEL] 轮角已对但轮速方向相反（φ=%.1f°, 轮 %d: α=%.1f°, "
                "v=%.3f）⇒ 实际运动方向会差 180°，判定未到位",
                crab_desired_steer_deg_, bad_index,
                static_cast<double>(state_.steer_angle[bad_index]),
                static_cast<double>(state_.wheel_speed[bad_index]));
        }
    }
    if (crab_steer_ok_counter_ >= crab_steer_ready_frames_) {
        crab_wheels_verified_ = true;
        RCLCPP_INFO(this->get_logger(),
            "[CRAB-WHEEL] 四轮已到位: 期望 %.1f°%s, 实际 %.1f/%.1f/%.1f/%.1f° "
            "(轮速 %.3f/%.3f/%.3f/%.3f, 容差 %.1f°)",
            crab_desired_steer_deg_, any_reverse ? "（反转表示）" : "",
            state_.steer_angle[0], state_.steer_angle[1],
            state_.steer_angle[2], state_.steer_angle[3],
            state_.wheel_speed[0], state_.wheel_speed[1],
            state_.wheel_speed[2], state_.wheel_speed[3],
            crab_steer_tol_deg_);
    }
    return crab_wheels_verified_;
}

void MandaCanBridge::abortCrabWithFault(uint32_t fault, const char * why) {
    fault_flags_.fetch_or(fault);
    setReason(why);
    target_vx_ = 0.0f;
    target_vy_ = 0.0f;
    target_vz_ = 0.0f;
    cmd_vx_ = 0.0f;
    cmd_vy_ = 0.0f;
    cmd_vz_ = 0.0f;
    crab_ramp_.reset();
    RCLCPP_ERROR(this->get_logger(), "[CRAB-ABORT] %s", why);
    clearOwner("crab_abort");
    enterState(MotionState::STOP_TIMEOUT);
    // 保持零速：STOP_TIMEOUT 状态每周期都会按当前实际模式发零速帧
}

// ============================================================
// 0x104 反馈处理: 模式确认 + 稳定态模式异常检测
// ------------------------------------------------------------
// 只在"稳定态"检查模式是否与预期一致:
//   ACTIVE_01 期望 0x01 (本车唯一运动模式)
// 切换过程中的过渡帧 (WAIT_01 里先看到旧的 0x08 等) 是正常的, 不能误判。
// 非预期模式 (典型: 遥控器按过模式键留下的 0x02 斜移 / 0x08 逐轮 / 0x10 驻车)
//   若继续按错误预期发帧会造成意外运动, 因此必须停车并恢复 0x01。
// ============================================================
void MandaCanBridge::onModeFeedback(uint8_t mode, uint8_t switch_flag) {
    // 由 canReceiveLoop 的 0x104 处理调用 (调用处需持 velocity_mutex_)
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
        "[MODE] feedback=0x%02X (%s) flag=%d state=%d",
        mode, modeName(mode), switch_flag, static_cast<int>(motion_state_));

    const bool confirmed = (switch_flag == 0x00);

    // ============================================================
    // 2026-10-26: 模式确认门控（bridge_guard::ModeReqTracker）
    // ------------------------------------------------------------
    // 只有同时满足下列条件，本帧才能作为"目标模式已确认"：
    //   · 本帧序号 > 发出 0x401 时的序号（排除请求前就排队的旧帧）
    //   · Byte[7]=0x00（切换完成，不是切换中）
    //   · Byte[6] == 请求的目标模式
    //   · 静默窗口已结束
    // 旧实现只判 `silence_done`，切换边缘夹带的旧值/切换中帧也可能通过，
    // 随后按新模式的限幅发速度 —— 这是最危险的组合。
    // ============================================================
    manda_guard::ModeReqTracker::Feedback fb;
    fb.seq = fb_seq_.load();
    fb.mode = mode;
    fb.switch_flag = switch_flag;
    fb.now_ms = steadyNowMs();
    fb.silence_ms = mode_switch_silence_ms_;
    const bool mode_accepted = mode_req_.accept(fb);

    // ============================================================
    // 稳定态的模式迁移 + 异常计数  (manda V2.18: 纯 0x01 阿克曼)
    // ------------------------------------------------------------
    // 通用规则: 本车只支持 0x01 前后轮阿克曼。
    //   ACTIVE_01 下底盘报的只要不是 0x01, 一律计为异常, 随后恢复 0x01。
    //   这里【不再为任何具体模式写特例】—— 原 V2.17 曾把 0x04 单独列出
    //   并立即恢复, 现在该分支已删除, 0x04 与 0x02/0x08/0x10 走完全相同的
    //   通用路径, 代码中不存在任何指向 0x04 的符号。
    // 为何保留"连续 N 帧确认"而不直接单帧恢复:
    //   0x104 约 100Hz 上报, 0x401 切换刚结束的边缘可能夹带 1~2 帧旧值;
    //   单帧就恢复会把宝贵的自动恢复预算 (kMaxAutoRecovery=2) 浪费在
    //   噪声上, 一旦耗尽就锁存 MODE_ERROR 需人工重启。
    //   3 帧 @100Hz = 30ms, 而 0x402 下发周期为 100ms, 反应仍然充分。
    // 切换过程中的过渡态 (WAIT_01 / PREPARE_* / REMOTE_OVERRIDE /
    //   MODE_ERROR / WAIT_CONTROL) 不做异常判定, 过渡帧是正常的。
    // ============================================================
    switch (motion_state_) {
        case MotionState::ACTIVE_01: {
            if (!confirmed) {
                break;
            }
            if (mode == manda_mode::FRONT_REAR_ACKERMANN) {
                // 期望模式
                mode_mismatch_streak_ = 0;
            } else {
                // 非前后轮阿克曼 (含意外 0x04): 计入异常, 连续 N 帧后恢复 0x01
                mode_mismatch_streak_ = (mode_mismatch_streak_ < 255)
                                            ? static_cast<uint8_t>(mode_mismatch_streak_ + 1)
                                            : 255;
            }
            break;
        }
        case MotionState::WAIT_01: {
            if (mode_accepted) {
                mode_req_.confirmed();
                enterState(MotionState::ACTIVE_01);
                resync_retry_count_ = 0;   // 确认落定 → 恢复预算回满
                mode_mismatch_streak_ = 0;
                requested_mode_.store(manda_mode::FRONT_REAR_ACKERMANN);
                fault_flags_.store(0);
                RCLCPP_INFO(this->get_logger(),
                    "[MODE] 0x01 (前后轮阿克曼) confirmed -> ACTIVE_01 (fb_seq=%u)",
                    fb.seq);
            }
            break;
        }

        // --------------------------------------------------------
        // ★ 0x04 自旋通路 (2026-09-28 恢复) ★
        //   这两个状态下 0x04 是【期望模式】, 必须接受而不能当异常。
        //   若沿用旧逻辑 (非 0x01 一律计异常), 切过去约 30ms 就会被
        //   拉回 0x01 —— 车永远转不起来。
        // --------------------------------------------------------
        case MotionState::WAIT_04: {
            if (mode_accepted) {
                mode_req_.confirmed();
                enterState(MotionState::ACTIVE_04);
                resync_retry_count_ = 0;
                mode_mismatch_streak_ = 0;
                RCLCPP_INFO(this->get_logger(),
                    "[MODE-ACTIVE] 0x04 原地自旋 已确认 -> ACTIVE_04 (fb_seq=%u)",
                    fb.seq);
            }
            break;
        }

        // --------------------------------------------------------
        // ★ 2026-10-26: 0x02 斜移链路 ★
        //   这两个状态下 0x02 是【期望模式】，必须接受而不能当异常。
        //   若沿用旧逻辑（非 0x01 一律计异常），切过去 30ms 就会被
        //   拉回 0x01 —— 横移根本发不出去。
        // --------------------------------------------------------
        case MotionState::WAIT_02: {
            if (mode_accepted) {
                mode_req_.confirmed();
                enterState(MotionState::ACTIVE_02);
                resync_retry_count_ = 0;
                mode_mismatch_streak_ = 0;
                RCLCPP_INFO(this->get_logger(),
                    "[MODE-ACTIVE] 0x02 四轮同向斜移 已确认 -> ACTIVE_02 "
                    "(fb_seq=%u, 轮角验证: require=%d allow_unverified=%d)",
                    fb.seq,
                    static_cast<int>(crab_require_wheel_ready_),
                    static_cast<int>(crab_allow_unverified_start_));
            }
            break;
        }
        case MotionState::ACTIVE_02: {
            if (!confirmed) {
                break;
            }
            if (mode == manda_mode::CRAB) {
                mode_mismatch_streak_ = 0;
            } else if (mode == manda_mode::FRONT_REAR_ACKERMANN) {
                // 底盘自己回到 0x01：不是错误，但必须同步，否则会继续往
                // 0x01 发 "0x02 的 Vy"（阿克曼下 Vy 必须为 0）
                RCLCPP_WARN(this->get_logger(),
                    "[MODE] 斜移中底盘自行回到 0x01 -> 同步为 ACTIVE_01");
                crab_ramp_.reset();
                target_vy_ = 0.0f;
                cmd_vy_ = 0.0f;
                enterState(MotionState::ACTIVE_01);
            } else {
                mode_mismatch_streak_ = (mode_mismatch_streak_ < 255)
                                            ? static_cast<uint8_t>(mode_mismatch_streak_ + 1)
                                            : 255;
            }
            break;
        }
        case MotionState::ACTIVE_04: {
            if (!confirmed) {
                break;
            }
            if (mode == manda_mode::SPIN) {
                mode_mismatch_streak_ = 0;   // 期望模式
            } else if (mode == manda_mode::FRONT_REAR_ACKERMANN) {
                // 底盘自己回到了 0x01 (例如固件超时) —— 不是错误,
                // 但必须同步状态, 否则会继续向 0x01 发 "0x04 的 Vz"。
                RCLCPP_WARN(this->get_logger(),
                    "[MODE] 自旋中底盘自行回到 0x01 -> 同步为 ACTIVE_01");
                pending_spin_wz_ = 0.0;
                spin_exit_reason_ = manda_motion::SpinExitReason::VcuLeftSpin;
                RCLCPP_WARN(this->get_logger(),
                    "[SPIN-EXIT] session=%u reason=%s -> 同步为 ACTIVE_01",
                    spin_session_id_,
                    manda_motion::spinExitReasonName(spin_exit_reason_));
                enterState(MotionState::ACTIVE_01);
            } else {
                // 意外进入 0x02/0x08/0x10: 计异常, 连续 N 帧后回到 0x01
                mode_mismatch_streak_ = (mode_mismatch_streak_ < 255)
                                            ? static_cast<uint8_t>(mode_mismatch_streak_ + 1)
                                            : 255;
            }
            break;
        }
        case MotionState::WAIT_RETURN_01: {
            if (mode_accepted) {
                mode_req_.confirmed();
                pending_spin_wz_ = 0.0;
                last_spin_wz_ = 0.0;
                enterState(MotionState::ACTIVE_01);
                resync_retry_count_ = 0;
                mode_mismatch_streak_ = 0;
                requested_mode_.store(manda_mode::FRONT_REAR_ACKERMANN);
                fault_flags_.store(0);
                // 2026-10-26: 回 0x01 已确认 → 才释放执行权。
                // 提前释放会让 Nav2 的 /cmd_vel 在 0x02 下被当成"纯前进平移"，
                // 这是真正的安全隐患。
                // ★ 2026-10-29：必须对**所有** kind 生效（原来只放 CRAB，
                //   导致自研 Spin 走完 0x04 后 owner=SPIN 一直挂着不释放）。★
                if (ownerSnapshot().kind != OWNER_NONE) {
                    clearOwner("returned_to_ackermann");
                }
                RCLCPP_INFO(this->get_logger(),
                    "[MODE-ACTIVE] 0x01 阿克曼 已恢复 -> ACTIVE_01");
            }
            break;
        }

        case MotionState::REMOTE_OVERRIDE:
            // 遥控器接管期间可自由进入任意模式 (0x02/0x04 均非故障)。
            // 只记录, 不干预、不计异常、不消耗恢复预算。
            mode_mismatch_streak_ = 0;
            break;

        case MotionState::MODE_ERROR:
            // 锁存态: 只能靠节点重启 / 控制权重新交还 (0x100 处理切回 PREPARE_01) 解除。
            // 不接受单帧 0x104 自动解除 —— 那会让遥控器残留模式时反复跳锁。
            break;
        default:
            // PREPARE_01 / PREPARE_04 / PREPARE_RETURN_01 / WAIT_CONTROL:
            // 过渡态或静默态, 不做模式判定。
            break;
    }

    // ---- 连续 N 帧异常确认 → 停车并恢复 0x01 ----
    // 0x104 约 100Hz 上报, 切换刚结束的边缘可能出现 1~2 帧旧值;
    // 单帧异常就恢复会把恢复预算浪费在噪声上。
    // V2.18: 触发原因统一措辞 —— 不再为 0x04 写单独的提示语。
    if (mode_mismatch_streak_ >= kModeMismatchConfirmFrames) {
        scheduleRecoveryTo01("检测到非前后轮阿克曼模式", mode);
    }
}

// ============================================================
// [已移除] 所有原地自旋 (0x04) 实现 —— manda V2.17
// ------------------------------------------------------------
// 历史上本文件曾有两条自旋路径, 现全部删除:
//   1) V2.06 的 8 状态自旋机 (SpinState / requestSpin / cancelSpin /
//      onSpinModeFeedback / updateSpinStateMachine), 围绕 0x08 ↔ 0x04
//      手工切换: 停 403/404 → 静默 → 0x401#04 → 0x402 发 Vz → 停 → 0x401#08
//      完整旧实现见 src/manda_can_bridge.cpp.bak_v203_pre_spin。
//   2) V2.08~V2.16 的 MotionState 自旋状态
//      (PREPARE_SPIN_04 / WAIT_SPIN_04 / AUTO_SPIN_04 / EXIT_GRACE_04),
//      依赖 "VCU 会依据 Vx≈0 且 Vz≠0 自行进入 0x04" 这一假设。
//
// 删除原因 (实测证据, 2026-09-17 现场抓包):
//   · 底盘桥正确下发了 0x402(Vx=0, Vz≠0) 纯旋转指令
//   · 但 0x104 的 mode 字段 749 帧全部为 0x01, VCU 从未进入 0x04
//   · 0x01 阿克曼在 Vx=0 时物理上无法旋转 -> 车原地不动
//   · Nav2 侧表现为 "Failed to make progress" 反复出现 + 反复 BackUp
// 结论: 该假设不成立, 保留自旋路径只会让上游误以为"在转"而实际不动。
// 现在仅保留 0x01 一条运动路径, 约束由 min_moving_speed +
// native_min_turning_radius 完整描述。
// ============================================================

// ============================================================
// manda V2.17: 运动状态机主循环
// ------------------------------------------------------------
// 调用约定: 由 velocityLoop 在持有 velocity_mutex_ 时调用。
// 状态机自己负责在 ACTIVE_01 下发 0x402; 其余状态
// (静默期 / 切换中 / 锁存 / 人工接管) 一个速度字节都不发。
// ============================================================
void MandaCanBridge::updateMotionStateMachine() {
    const double since_enter_ms = steadyElapsedMs(state_enter_ts_);

    // manda V2.17: 纯前后轮阿克曼 —— 状态机只有一条运动路径 (0x01)。
    //   曾经在此解算的 "自旋意图 want_spin (Vx≈0 且 Vz≠0)" 及配套迟滞阈值
    //   已随 0x04 一并删除。当前状态下不存在任何需要判断"该不该自旋"的分支:
    //   所有速度指令都统一交给 sendVelocityCommand() → 0x402, 由该函数在
    //   CAN 出口处施加 min_moving_speed / R_min 约束。

    switch (motion_state_) {
        // --------------------------------------------------------
        case MotionState::WAIT_CONTROL: {
            // 上电后先等控制权确认, 完全不发任何运动帧。
            // 只有收到首帧 0x100 且 Byte[1]==0x02 (指令控制) 才推进。
            // 若 Byte[1]!=0x02 (遥控/待机), 0x100 处理会把状态切到 REMOTE_OVERRIDE,
            // 避免上电瞬间底盘仍在遥控器控制时抢先发送 0x401 争权。
            if (control_mode_known_.load() && control_mode_.load() == 0x02) {
                enterState(MotionState::PREPARE_01);
                // 把静默基准往前推一个静默期, 使 PREPARE_01 的第一次判定
                // 就满足 "静默已满" (构造函数后已过 250ms, 无需再等)。
                mode_cmd_sent_ts_ = std::chrono::steady_clock::now()
                    - std::chrono::milliseconds(static_cast<int64_t>(mode_switch_silence_ms_));
                RCLCPP_INFO(this->get_logger(),
                    "[MODE] 控制权确认(指令控制) -> PREPARE_01, 准备切 0x01");
            }
            break;
        }

        // --------------------------------------------------------
        case MotionState::PREPARE_01: {
            // 静默期: 一个字节都不发, 静默期满后发一次 0x401#01。
            // 为什么必须静默: 实测切换 0x401 时若总线上还有 0x402 在发,
            //   底盘会放弃模式切换, 0x104 保持旧模式直至超时。
            if (since_enter_ms < mode_switch_silence_ms_) {
                break;
            }
            if (sendAckermannModeSwitch()) {
                mode_cmd_sent_ts_ = std::chrono::steady_clock::now();
                enterState(MotionState::WAIT_01);
                RCLCPP_INFO(this->get_logger(),
                    "[MODE] 已发 0x401#01 (只发一次), 等 0x104 确认");
            } else if (!allowMotionTx()) {
                // 发送被门控拒绝 ≠ 发送失败, 两者必须分开处理:
                //   a) 已被人工接管 → REMOTE_OVERRIDE (等控制权交还)
                //   b) 控制权尚未确认 → 退回 WAIT_CONTROL (继续等 0x100)
                if (remote_override_.load()) {
                    enterState(MotionState::REMOTE_OVERRIDE);
                    RCLCPP_WARN(this->get_logger(),
                        "[MODE] 已被人工接管 -> REMOTE_OVERRIDE");
                } else {
                    enterState(MotionState::WAIT_CONTROL);
                    RCLCPP_WARN(this->get_logger(),
                        "[MODE] 控制权未确认 -> 退回 WAIT_CONTROL");
                }
            } else {
                // 控制权仍在 CAN 手里, 是 write() 本身失败 (驱动/socket 异常)
                enterState(MotionState::MODE_ERROR);
                RCLCPP_ERROR(this->get_logger(),
                    "[MODE] 控制权正常但 CAN 写失败 -> MODE_ERROR");
            }
            break;
        }

        // --------------------------------------------------------
        case MotionState::WAIT_01: {
            // 等 0x104=(01,00) + 静默期满 (onModeFeedback 负责确认)
            if (since_enter_ms >= mode_switch_timeout_ms_) {
                scheduleRecoveryTo01("等待 0x01 确认超时", state_.current_mode);
            }
            break;
        }

        // --------------------------------------------------------
        case MotionState::ACTIVE_01: {
            // 正常行驶 (唯一运动状态): 0x402 下发整车 Vx / Vz, Vy 恒 0。
            // 加速度斜坡会让 cmd_vx_ 在减速时经过极小值, 若此刻 cmd_vz_ 仍
            //   非零, sendVelocityCommand() 会在 CAN 出口把这一帧归零 ——
            //   详见该函数的 [ACKERMANN-STOP] 说明。
            const bool sent = sendVelocityCommand(cmd_vx_, 0.0f, cmd_vz_);
            RCLCPP_DEBUG(this->get_logger(),
                "[TX] 0x402 vx=%.3f vz=%.3f %s", cmd_vx_, cmd_vz_,
                sent ? "OK" : "FAIL");
            break;
        }

        // --------------------------------------------------------
        // --------------------------------------------------------
        // ★ 0x04 原地自旋接入流程 (2026-09-28) ★
        // --------------------------------------------------------
        case MotionState::PREPARE_04: {
            // 第一步: 先发一次零速, 等车停稳再切模式。
            // 为何必须停稳: 0x401 切换前若车仍在动, VCU 可能拒绝切换;
            //   且切换期间禁止发非零速度 (协议要求静默)。
            //
            // ★ 2026-10-26 修：旧实现是 `feedbackStopped() || since_enter >= 200ms`
            //   —— 把"等超时"当成"已停稳"，这是安全缺陷。
            //   现在超时一律走 STOP_TIMEOUT（保持零速、报故障、不锁存）。
            if (silenceWindowOpen()) {
                break;   // 静默窗口内一个字节都不发
            }
            if (!zero_frame_sent_) {
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
                zero_frame_sent_ = true;
                state_enter_ts_ = std::chrono::steady_clock::now();
                break;
            }
            // 停车确认窗口由 enterState() 在进入本状态时清零，
            // 之后由 updateStopConfirmation() 自行维护连续性。
            if (updateStopConfirmation(static_cast<double>(loop_ms_))) {
                if (sendModeSwitch(manda_mode::SPIN)) {
                    enterState(MotionState::WAIT_04);
                    RCLCPP_INFO(this->get_logger(),
                        "[MODE-SWITCH] 停稳已确认(%.0fms) -> 已发 0x401#04, 等确认",
                        stop_confirm_window_ms_);
                } else if (!allowMotionTx()) {
                    enterState(remote_override_.load()
                                   ? MotionState::REMOTE_OVERRIDE
                                   : MotionState::WAIT_CONTROL);
                } else {
                    enterState(MotionState::MODE_ERROR);
                    RCLCPP_ERROR(this->get_logger(),
                        "[MODE] 0x401#04 发送失败 -> MODE_ERROR");
                }
            } else if (stopConfirmTimedOut()) {
                fault_flags_.fetch_or(kFaultStopTimeout);
                setReason("切换 0x04 前停车确认超时");
                RCLCPP_ERROR(this->get_logger(),
                    "[MODE-FAIL] 切换 0x04 前 %.0fms 内未能确认停稳 "
                    "(Vx=%.3f Vy=%.3f Vz=%.3f, 轮速 %.3f/%.3f/%.3f/%.3f) "
                    "-> STOP_TIMEOUT, 保持零速",
                    stop_confirm_timeout_ms_,
                    state_.motion_vx, state_.motion_vy, state_.motion_vz,
                    state_.wheel_speed[0], state_.wheel_speed[1],
                    state_.wheel_speed[2], state_.wheel_speed[3]);
                enterState(MotionState::STOP_TIMEOUT);
            }
            break;
        }

        case MotionState::WAIT_04: {
            // 等 0x104=(04,00) (onModeFeedback 负责确认并转 ACTIVE_04)
            if (since_enter_ms >= mode_switch_timeout_ms_) {
                scheduleRecoveryTo01("等待 0x04 确认超时", state_.current_mode);
            }
            break;
        }

        case MotionState::ACTIVE_04: {
            // ============================================================
            // 0x04 自旋：唯一出口 0x402(0, 0, Vz)
            // ------------------------------------------------------------
            // ★ 2026-10-29 重做：这里统一做"继续保持 / 退出"的判定 ★
            //   退出原因会写进日志与 state.reason，便于和导航目标对账：
            //     YAW_REACHED / CANCEL / CMD_STALE / TF_STALE /
            //     SAFETY_TIMEOUT / FORWARD_CMD / ESTOP / VCU_LEFT_SPIN
            // ============================================================
            const double since_active_sec = since_enter_ms / 1000.0;
            const double since_intent_sec =
                (spin_sec_since_intent_ < 0.0) ? 1e9 : spin_sec_since_intent_;

            manda_motion::SpinHoldInput hi;
            hi.have_spin_intent = spin_sec_since_intent_ <= (loop_ms_ / 1000.0) * 1.5;
            hi.forward_intent = false;      // 前进命令在 cmdVelCallback 里判并直接退出
            hi.cancel = false;
            hi.estop = remote_override_.load() || hw_estop_active_.load() ||
                is_estopped_.load();
            // ★ 2026-11-24：tf_stale 原来写死 false，导致 decideSpinHold()
            //   里"定位链失效就退出"那条判据永远不会触发 —— 注释写着
            //   "继续旋转等于盲转"，实际却在盲转（实测 session=3 在
            //   0x04 里空转 40 s，期间 ERRCODE_MSOPTIMEOUT + 定位断流）。
            // ------------------------------------------------------------
            // 为什么用 0x104 反馈新鲜度作为判据：
            //   · 底盘桥不订阅 TF，拿不到 map→odom 的真实时间戳；
            //   · 但它能确知"底盘还在回报速度/模式"这件事（last_104_ms_）。
            //   0x104 断了 = 无法确认车是否按指令在转 = 等同于盲转，
            //   与 tf_stale 的语义一致，因此复用同一个退出原因。
            // 阈值取 spin_zero_hold_sec(1.5 s)：正常 0x104 是 20~50 ms 一帧，
            // 连断 1.5 s 说明 CAN 接收或底盘已经出事，必须停车退出。
            // ⚠ 只在反馈断裂时触发，不影响正常的大角度旋转（60 s 硬超时不变）。
            // ⚠ last_104_ms_ 初值为 0（从未收到过 0x104）。此时不能算"断流"，
            //   否则一进 ACTIVE_04 就立刻退出；与下方 state 发布处
            //   `if (last104 > 0)` 的约定保持一致。
            const int64_t last104_for_spin = last_104_ms_.load();
            const int64_t fb_age_ms =
                (last104_for_spin > 0) ? (steadyNowMs() - last104_for_spin) : 0;
            hi.tf_stale =
                fb_age_ms > static_cast<int64_t>(spin_hold_cfg_.zero_hold_sec *
                                                 1000.0);
            hi.vcu_left_spin = false;
            hi.since_last_spin_intent_sec = since_intent_sec;
            hi.since_active_sec = since_active_sec;

            auto ho = manda_motion::decideSpinHold(hi, spin_hold_cfg_);

            // 硬超时单列：有意图但车不转（打滑/被卡）也要退出，不能一直摆
            if (!ho.request_exit &&
                manda_motion::spinExceededMaxDuration(hi, spin_hold_cfg_))
            {
                ho.request_exit = true;
                ho.reason = manda_motion::SpinExitReason::SafetyTimeout;
                ho.why = "单次旋转超过硬超时";
                ho.allow_spin = false;
            }

            if (ho.request_exit) {
                pending_spin_wz_ = 0.0;
                last_spin_wz_ = 0.0;
                spin_exit_reason_ = ho.reason;
                sendVelocityCommand(0.0f, 0.0f, 0.0f);   // 先真正停车
                RCLCPP_INFO(this->get_logger(),
                    "[SPIN-EXIT] 退出 0x04 session=%u reason=%s (%s)，"
                    "已停车，开始回 0x01（只请求一次）",
                    spin_session_id_,
                    manda_motion::spinExitReasonName(ho.reason), ho.why.c_str());
                setReason(std::string("自旋结束: ") +
                    manda_motion::spinExitReasonName(ho.reason));
                enterState(MotionState::PREPARE_RETURN_01);
                break;
            }

            if (!ho.allow_spin) {
                // 零速保持中：立即停车，但**留在 0x04**
                //   这是本次修复的核心 —— 少于 spin_zero_hold_sec 的短暂零速
                //   不能当成"整次旋转结束"，否则会切进切出把时间全耗在
                //   模式切换上（实测一次导航目标进出 5 次、净转角≈0）。
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                    "[SPIN-HOLD] 零速保持中 session=%u：距上次旋转指令 %.0f ms，"
                    "保持窗口 %.0f ms，仍未退出 0x04",
                    spin_session_id_, since_intent_sec * 1000.0,
                    spin_hold_cfg_.zero_hold_sec * 1000.0);
                break;
            }

            // ★ 只在"指令仍然新鲜"时才下发 ★
            //   切 0x04 需要 0.65~1.2 s，期间缓存的 wz 可能早已过期；
            //   原样重放等于朝 1 秒前的方向转。过期就保持零速等新指令。
            const bool fresh = manda_motion::spinCommandStillValid(
                spin_sec_since_pending_, spin_hold_cfg_);
            if (!fresh) {
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                    "[SPIN] 缓存的旋转指令已过期（%.0f ms > %.0f ms），"
                    "确认 0x04 后不重放，保持零速等新指令",
                    spin_sec_since_pending_ * 1000.0,
                    spin_hold_cfg_.cmd_fresh_sec * 1000.0);
                break;
            }
            sendVelocityCommand(0.0f, 0.0f, pending_spin_wz_);
            break;
        }

        // --------------------------------------------------------
        // ★ 2026-10-26: 0x02 斜移/横移链路 ★
        // --------------------------------------------------------
        case MotionState::PREPARE_02: {
            // 与 0x04 完全相同的安全顺序：
            //   主动发零 → 用新鲜 0x104/0x101 确认停稳(超时=失败)
            //   → 静默期满 → 0x401#02 → WAIT_02
            //
            // ★ 静默窗口优先于一切发送 ★
            //   若刚发过 0x401（例如 RequestMotionMode 在切换中途被重复调用），
            //   此时发任何帧（包括零速帧）都会让底盘放弃模式切换。
            if (silenceWindowOpen()) {
                break;
            }
            if (!zero_frame_sent_) {
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
                zero_frame_sent_ = true;
                state_enter_ts_ = std::chrono::steady_clock::now();
                break;
            }
            if (updateStopConfirmation(static_cast<double>(loop_ms_))) {
                if (sendModeSwitch(manda_mode::CRAB)) {
                    enterState(MotionState::WAIT_02);
                    RCLCPP_INFO(this->get_logger(),
                        "[MODE-SWITCH] 停稳已确认(%.0fms) -> 已发 0x401#02, 等确认",
                        stop_confirm_window_ms_);
                } else if (!allowMotionTx()) {
                    enterState(remote_override_.load()
                                   ? MotionState::REMOTE_OVERRIDE
                                   : MotionState::WAIT_CONTROL);
                } else {
                    fault_flags_.fetch_or(kFaultModeTimeout);
                    setReason("0x401#02 发送失败");
                    enterState(MotionState::STOP_TIMEOUT);
                }
            } else if (stopConfirmTimedOut()) {
                fault_flags_.fetch_or(kFaultStopTimeout);
                setReason("切换 0x02 前停车确认超时");
                RCLCPP_ERROR(this->get_logger(),
                    "[MODE-FAIL] 切换 0x02 前 %.0fms 内未能确认停稳 "
                    "(Vx=%.3f Vy=%.3f Vz=%.3f) -> STOP_TIMEOUT, 保持零速",
                    stop_confirm_timeout_ms_,
                    state_.motion_vx, state_.motion_vy, state_.motion_vz);
                enterState(MotionState::STOP_TIMEOUT);
            }
            break;
        }

        case MotionState::WAIT_02: {
            // 等 0x104=(02,00) + 静默期满 (onModeFeedback 负责确认)
            if (since_enter_ms >= mode_switch_timeout_ms_) {
                fault_flags_.fetch_or(kFaultModeTimeout);
                setReason("等待 0x02 确认超时");
                RCLCPP_ERROR(this->get_logger(),
                    "[MODE-FAIL] 等待 0x104=(02,00) 超时 (%.0fms, 当前 0x%02X %s) "
                    "-> STOP_TIMEOUT, 保持零速, 不重试",
                    mode_switch_timeout_ms_, state_.current_mode,
                    modeName(state_.current_mode));
                clearOwner("mode_02_timeout");
                enterState(MotionState::STOP_TIMEOUT);
            }
            break;
        }

        case MotionState::ACTIVE_02: {
            // 0x02 唯一的运动出口：0x402(Vx, Vy, 0)
            //
            // 速度整形分三层（全部在入口与出口各校验一次）：
            //   1) cmdVelCrabCallback：限幅 + 负 Vx 策略门
            //   2) velocityLoop：CrabRamp 加速度/减速度/方向突变限制
            //   3) sendVelocityCommand：合速度最终限幅 + Vy/Vz 约束
            //
            // 轮角验证：
            //   require_wheel_ready=true 且 allow_unverified_start=false 时，
            //   未验证前【不下发非零速度】。由于零向量没有方向，VCU 无法据此
            //   摆轮 ⇒ 默认配置下 0x02 无法起步（这是有意的保守行为）。
            //   现场确认 VCU"先转向后驱动"后把 allow_unverified_start 置 true。
            const bool want_motion =
                manda_policy::combinedSpeed(target_vx_, target_vy_) >=
                crab_limits_.min_moving_speed;
            if (want_motion) {
                if (!updateCrabWheelReadiness(target_vx_, target_vy_)) {
                    const double waited_ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - crab_start_ts_).count();

                    // 2026-10-28: 等待轮角期间打印"期望 vs 实际"。
                    //   标定时必须能看出 VCU 到底有没有摆轮（0x102 是否变化），
                    //   否则"轮角未到位"无法区分是"VCU 不支持"还是"没收到命令"。
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 300,
                        "[CRAB-WHEEL] 等待轮角到位: 期望 %.1f° "
                        "实际 %.1f/%.1f/%.1f/%.1f° (容差 %.1f°, 已等 %.0fms, "
                        "cmd=%.4f/%.4f)",
                        crab_desired_steer_deg_,
                        state_.steer_angle[0], state_.steer_angle[1],
                        state_.steer_angle[2], state_.steer_angle[3],
                        crab_steer_tol_deg_, waited_ms,
                        static_cast<double>(crab_vel_.command().vx),
                        static_cast<double>(crab_vel_.command().vy));

                    if (!crab_allow_unverified_start_) {
                        // 保守模式：一直等轮角，超时则失败
                        if (waited_ms >= crab_steer_ready_timeout_ms_) {
                            abortCrabWithFault(
                                kFaultWheelNotReady,
                                "0x02 轮角未到位且未允许未验证起步："
                                "VCU 是否保证'先转向后驱动'尚未现场验证");
                        }
                    } else if (crab_abort_on_wheel_timeout_ &&
                               waited_ms >= crab_steer_ready_timeout_ms_)
                    {
                        // 允许未验证起步，但轮角仍未到位 → 说明 VCU 不是先转向，
                        // 继续走会造成轮胎侧滑，因此停车报错。
                        abortCrabWithFault(
                            kFaultWheelNotReady,
                            "0x02 下发后轮角未在超时内到位（VCU 未先转向）");
                    }
                }
            }
            // ============================================================
            // 2026-10-28 修复：是否允许下发非零速度
            // ------------------------------------------------------------
            // 【真机缺陷】旧代码只判断
            //     if (!crab_wheels_verified_ && crab_require_wheel_ready_)
            //         send(0,0,0);
            // 完全没看 crab_allow_unverified_start。
            // 后果（15:17:22 实测）：
            //   · 0x02 已确认 ACTIVE_02，入口 [CRAB-CMD] 已接受 (0.017,0.010)
            //   · 但出口一直发零速 ⇒ 零向量没有方向 ⇒ VCU 不会摆轮
            //   · 0x102 始终 0.0/0.0/0.0/0.0 ⇒ wheels_verified 永假
            //   · 1.5 s 后 [CRAB-ABORT] 轮角未到位 → STOP_TIMEOUT
            //   ⇒ 0x02 在默认配置下【永远起不了步】，连标定都做不了。
            //   而本文件上方注释明确写的是"把 allow_unverified_start 置 true 后，
            //   桥会边下发边用 0x102 记录轮角到位时序供留证" —— 实现与文档不符。
            //
            // 正确的三态：
            //   ① 轮角已验证            → 正常下发
            //   ② require_wheel_ready=false → 不要求验证，直接下发
            //   ③ allow_unverified_start=true → 允许"未验证起步"：
            //        边下发边观测 0x102；若在 crab_steer_ready_timeout_ms 内
            //        仍未到位（VCU 不是先转向后驱动），上面的分支会停车报错。
            //        这正是标定需要的行为，也是唯一能测出真实轮角的路径。
            //   三者都不满足 → 保持零速（默认配置，安全）
            // ============================================================
            const bool may_drive = manda_policy::crabMayDrive(
                crab_wheels_verified_, crab_require_wheel_ready_,
                crab_allow_unverified_start_);
            if (!may_drive) {
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
            } else {
                const auto cv = crab_vel_.command();
                double svx = cv.vx;
                double svy = cv.vy;
                const double sp_cmd = manda_policy::combinedSpeed(svx, svy);
                const bool moving =
                    sp_cmd >= crab_limits_.min_moving_speed;

                // ============================================================
                // 0x02 方向处理（2026-10-29 第二版：**绝不改变运动方向**）
                // ------------------------------------------------------------
                // 【第一版的错误，已删除】曾用
                //     crabClampToRepresentation(phi, 锁存表示, margin)
                // 把方向旋进"锁存表示"的半平面，例如 92.2° → 88.0°。
                // 合速度没变，但**运动方向被改了 4.2°**，Vx 甚至由负变正：
                //   · 车实际走的是 88°，不是残差要求的 92.2° ⇒ 走斜；
                //   · 到点后残差仍在，闭环会不断"纠正"，表现成蛇形/收不住；
                //   · 日志却写着"合速度不变"，掩盖了方向被改这件事。
                //
                // 【为什么桥没有能力做这件事】
                //   本车 0x402 只发 (Vx, Vy, Vz)，**桥没有任何下发轮角的
                //   命令**。轮角由 VCU 按 (Vx,Vy) 自行解算。改写 Vx/Vy
                //   并不能"锁住轮向"，只会让车真的朝另一个方向走。
                //   要减少物理摆轮，只能靠上游让残差本身别在 ±90° 抖，
                //   而不是靠改指令。
                //
                // 【现在的三条规则】
                //   ① 下发的向量 = 原始目标向量，只做**等比缩放**（缩放
                //      不改变方向）。正常减速、限速蠕行都只改大小。
                //   ② 轮向表示只用于观测：CrabDirLatch 只记账（选了什么、
                //      切换了几次），没有任何修改指令的出口。
                //   ③ 轮角是否"运动等价就位"用 matchCrabWheel 判 ——
                //      它**同时接受**正转(α=φ,轮速>0)与反转(α=φ∓180,
                //      轮速<0)两种表示，所以 VCU 选哪种都不影响判定；
                //      未就位时沿**原方向**限速蠕行等它摆过来，
                //      超时才零速报错。绝不用"改方向"换"看起来就位"。
                // ============================================================
                if (!moving) {
                    // 停车即复位：下一段重新观测（避免旧表示带到新指令）
                    crab_settle_active_ = false;
                    crab_dir_latch_.reset();
                } else {
                    const double phi_cmd = std::atan2(svy, svx) * 180.0 / M_PI;
                    const double alpha_des =
                        manda_motion::crabWheelAngleDeg(phi_cmd);

                    // ---- ① 观测所需表示（只记账，不改指令）----
                    const auto step = crab_dir_latch_.update(
                        svx, svy, crab_limits_.allow_reverse_vx,
                        crab_repr_hyst_mps_);
                    if (step.switched) {
                        // 这是 VCU 即将摆 180° 的**预兆**，记下来便于诊断。
                        // 注意：不因此修改方向，也不因此停车 ——
                        // 真正的判据是下面"轮角是否已运动等价就位"。
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                            "[CRAB-REPR] 所需轮向表示切换（%s，累计 %d 次）："
                            "φ=%+.1f° ⇒ α=%+.1f° 轮速%s。指令方向不变 "
                            "(vx=%.4f vy=%.4f)，等待 VCU 摆轮",
                            step.sign > 0 ? "正转" : "反转",
                            crab_dir_latch_.flipCount(),
                            phi_cmd, alpha_des,
                            step.sign > 0 ? ">0" : "<0", svx, svy);
                    }

                    // ---- ② 轮角是否已"运动等价"就位 ----
                    //   必须用 matchCrabWheel（角度 + 轮速符号联合、两表示都接受）。
                    //   绝不能写成 |actual - alpha_des| <= tol：
                    //   那样 VCU 选了反转表示（actual = alpha_des ∓ 180）时
                    //   会被判成"未到位"，从而永远等不到全速。
                    bool wheels_ready = true;
                    double worst_dev = 0.0;
                    for (int i = 0; i < 4; ++i) {
                        const auto m = manda_policy::matchCrabWheel(
                            static_cast<double>(state_.steer_angle[i]),
                            alpha_des,
                            static_cast<double>(state_.wheel_speed[i]),
                            crab_steer_tol_deg_);
                        const double dev = manda_policy::crabRealizedDirectionErrorDeg(
                            phi_cmd,
                            static_cast<double>(state_.steer_angle[i]),
                            static_cast<double>(state_.wheel_speed[i]));
                        worst_dev = std::max(worst_dev, dev);
                        if (!m.ok()) {
                            wheels_ready = false;
                        }
                    }

                    if (wheels_ready) {
                        if (crab_settle_active_) {
                            const double waited = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() -
                                crab_settle_stamp_).count();
                            RCLCPP_INFO(this->get_logger(),
                                "[CRAB-SETTLE] 轮角已运动等价就位 (实测方向误差 %.1f°≤%.1f°)，"
                                "耗时 %.0f ms，恢复 %.4f m/s（方向始终 %.1f°）",
                                worst_dev, crab_steer_tol_deg_, waited, sp_cmd, phi_cmd);
                            crab_settle_active_ = false;
                        }
                    } else {
                        // ---- ③ 未就位：沿【原方向】限速蠕行，等轮子摆过来 ----
                        //   为什么不是零速等：本车 VCU 是"先驱动后转向"，
                        //   零向量没有方向 ⇒ 轮子永远不会摆（实测 15:17 死锁）。
                        //   所以必须给方向，但只给 crab_resteer_speed_ 这么小。
                        //   方向仍然是 phi_cmd，**一个分量都不改**。
                        if (!crab_settle_active_) {
                            crab_settle_active_ = true;
                            crab_settle_stamp_ = std::chrono::steady_clock::now();
                        }
                        const double waited_ms =
                            std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() -
                                crab_settle_stamp_).count();
                        if (waited_ms > crab_resteer_timeout_ms_) {
                            // 明确拒绝：不假装到位、不改方向、保持零速
                            crab_settle_active_ = false;
                            crab_dir_latch_.reset();
                            sendVelocityCommand(0.0f, 0.0f, 0.0f);
                            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                "[CRAB-SETTLE] 轮角 %.0f ms 内未能运动等价就位："
                                "目标 φ=%+.1f° / α=%+.1f°，实测 %.1f/%.1f/%.1f/%.1f° "
                                "轮速 %.3f/%.3f/%.3f/%.3f（方向误差 %.1f°，容差 %.1f°）"
                                " ⇒ 保持零速交上层处理（不修改目标方向）",
                                waited_ms, phi_cmd, alpha_des,
                                state_.steer_angle[0], state_.steer_angle[1],
                                state_.steer_angle[2], state_.steer_angle[3],
                                state_.wheel_speed[0], state_.wheel_speed[1],
                                state_.wheel_speed[2], state_.wheel_speed[3],
                                worst_dev, crab_steer_tol_deg_);
                            break;
                        }
                        // 等比缩放：只改合速度大小，方向严格不变
                        const double k = std::min(
                            1.0, crab_resteer_speed_ / std::max(sp_cmd, 1e-9));
                        manda_policy::crabScaleSpeed(svx, svy, k, svx, svy);
                        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                            "[CRAB-SETTLE] 等轮角就位：目标 φ=%+.1f° / α=%+.1f°，"
                            "实测 %.1f/%.1f/%.1f/%.1f°（方向误差 %.1f°），"
                            "限速 %.4f m/s 但**方向不变**，已等 %.0f ms",
                            phi_cmd, alpha_des,
                            state_.steer_angle[0], state_.steer_angle[1],
                            state_.steer_angle[2], state_.steer_angle[3],
                            worst_dev, manda_policy::combinedSpeed(svx, svy),
                            waited_ms);
                    }
                }
                sendVelocityCommand(
                    static_cast<float>(svx), static_cast<float>(svy), 0.0f);
            }
            break;
        }

        case MotionState::STOP_TIMEOUT: {
            // 停车确认/模式切换失败：保持零速，报故障，不锁存。
            // 允许上层重新请求（RequestMotionMode），也允许遥控接管解除。
            sendZeroForConfirmedMode(state_.current_mode);
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[STOP-TIMEOUT] 停车/切换失败后保持零速, 原因: %s",
                getReason().c_str());
            break;
        }

        // --------------------------------------------------------
        case MotionState::PREPARE_RETURN_01: {
            // 回 0x01 也必须走"主动停车 → 确认停稳 → 静默 → 切换 → 确认"，
            // 不能依赖 "cmd_vel 断流后碰巧触发恢复"。
            if (silenceWindowOpen()) {
                break;
            }
            if (!zero_frame_sent_) {
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
                zero_frame_sent_ = true;
                state_enter_ts_ = std::chrono::steady_clock::now();
                break;
            }
            if (updateStopConfirmation(static_cast<double>(loop_ms_))) {
                resetStopConfirmation();
                if (sendAckermannModeSwitch()) {
                    mode_cmd_sent_ts_ = std::chrono::steady_clock::now();
                    enterState(MotionState::WAIT_RETURN_01);
                    RCLCPP_INFO(this->get_logger(),
                        "[MODE-REQUEST] 停稳已确认 -> 已发 0x401#01, 等确认");
                } else if (!allowMotionTx()) {
                    if (remote_override_.load()) {
                        enterState(MotionState::REMOTE_OVERRIDE);
                        RCLCPP_WARN(this->get_logger(),
                            "[MODE] 兜底恢复被人工接管打断 -> REMOTE_OVERRIDE");
                    } else {
                        enterState(MotionState::WAIT_CONTROL);
                        RCLCPP_WARN(this->get_logger(),
                            "[MODE] 兜底恢复时控制权未确认 -> 退回 WAIT_CONTROL");
                    }
                } else if (resync_retry_count_ >= kMaxAutoRecovery) {
                    enterState(MotionState::MODE_ERROR);
                    RCLCPP_ERROR(this->get_logger(),
                        "[MODE] 兜底恢复 0x401#01 发送失败且预算耗尽 -> MODE_ERROR");
                } else {
                    ++resync_retry_count_;
                    RCLCPP_WARN(this->get_logger(),
                        "[MODE] 兜底恢复 0x401#01 发送失败, 重试 (%d/%d)",
                        resync_retry_count_, kMaxAutoRecovery);
                }
            } else if (stopConfirmTimedOut()) {
                fault_flags_.fetch_or(kFaultStopTimeout);
                setReason("回 0x01 前停车确认超时");
                RCLCPP_ERROR(this->get_logger(),
                    "[MODE-FAIL] 回 0x01 前停车确认超时 (Vx=%.3f Vy=%.3f Vz=%.3f) "
                    "-> STOP_TIMEOUT, 保持零速",
                    state_.motion_vx, state_.motion_vy, state_.motion_vz);
                enterState(MotionState::STOP_TIMEOUT);
            }
            break;
        }

        case MotionState::WAIT_RETURN_01: {
            // 等 0x104=(01,00) (onModeFeedback 负责确认并转 ACTIVE_01)
            if (since_enter_ms >= mode_switch_timeout_ms_) {
                scheduleRecoveryTo01("等待回 0x01 确认超时", state_.current_mode);
            }
            break;
        }

        // --------------------------------------------------------
        case MotionState::REMOTE_OVERRIDE: {
            // 人工接管中 —— 完全静默。
            // 不发 401/402/403/404, 不做任何主动恢复 (不抢控制权)。
            // 仅由 0x100 处理在控制权交还时切回 PREPARE_01。
            // 这里只做节流告警, 让操作者知道软件已让出控制权。
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[SAFETY] REMOTE_OVERRIDE active: 人工接管中, 已停止所有运动指令输出");
            break;
        }

        // --------------------------------------------------------
        case MotionState::MODE_ERROR: {
            // 锁存态: 自动恢复预算已用尽, 保持静默, 不会再自动尝试切换。
            // 解除途径只有两条:
            //   1) 节点重启;
            //   2) 控制权重新交还 (0x100 Byte[1] 回 0x02), 0x100 处理会把
            //      状态置回 PREPARE_01 并清零预算。
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "[MODE] MODE_ERROR 已锁存 (自动恢复预算已用尽 %d/%d): 保持静默, "
                "需人工重启节点或交还控制权才能恢复",
                resync_retry_count_, kMaxAutoRecovery);
            break;
        }
    }
}

// ============================================================
// cmd_vel 回调 (带倒车安全门)
// ============================================================
void MandaCanBridge::cmdVelCallback(
    const geometry_msgs::msg::Twist::SharedPtr msg)
{
    // ★ 2026-12-02：锁存/未就绪时，任何速度入口一律丢弃并清零目标。
    //   不能只靠“导航栈被 PAUSE ⇒ 自然没指令”或看门狗超时。
    if (!guardMotionPermitted()) {
        std::lock_guard<std::mutex> lock(velocity_mutex_);
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_vz_ = 0.0f;
        cmd_vx_ = 0.0f;
        cmd_vy_ = 0.0f;
        cmd_vz_ = 0.0f;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
            "[GUARD] 丢弃 /cmd_vel：运动保护已锁存/未就绪");
        return;
    }
    // ============================================================
    // 2026-10-26: 唯一运动执行权仲裁
    // ------------------------------------------------------------
    // owner==CRAB 时 /cmd_vel 一律丢弃。
    //   为什么不能"后到覆盖前到"：Nav2 的 velocity_smoother 是 20Hz 连续
    //   发布的，crab 期间它仍会把取消前的尾速和 0 速混着发出来，
    //   与 /cmd_vel_crab 交错到达 ⇒ 车会一顿一顿。
    // owner==NONE 时保持改造前行为（直接放行），保证不启用多模式时零回归。
    //
    // ★ 2026-10-29 修正：取消"按数值放行自研 Spin"的做法 ★
    // ------------------------------------------------------------
    // 上一版曾在 owner==CRAB 时额外放行"纯旋转意图"，理由是自研 Spin 也走
    // /cmd_vel。这条路径有三个问题：
    //   ① Nav2 RotationShim 也发 (vx≈0, wz≠0)，数值上无法区分来源；
    //   ② velocity_smoother 的平滑零速也是 (0,0)，会被当成"旋转意图消失"；
    //   ③ 放行非零 wz 等于让 /cmd_vel 在 0x02/0x04 之间存在第二条运动通道。
    // 现在自研 Spin 有独立入口 /cmd_vel_spin（OWNER_SPIN 独占），
    // /cmd_vel 恢复为"只在 Nav2 通道被允许"，一行都不例外。
    // ============================================================
    if (!ownerAllows(OWNER_NAV2)) {
        const auto snap = ownerSnapshot();
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[OWNER] 丢弃 /cmd_vel (owner=%d, token=%u): 当前执行权不在 Nav2",
            snap.kind, snap.token);
        return;
    }
    last_cmd_time_ms_.store(steadyNowMs());
    last_cmd_time_ = std::chrono::steady_clock::now();   // 看门狗用 (不依赖 ROS 时间)

    std::lock_guard<std::mutex> lock(velocity_mutex_);

    // 0x02 只接受 /cmd_vel_crab：/cmd_vel 的 angular.z 在 0x02 下无效，
    // 若放行会被解释成"纯前进平移"，与调用者意图不符。
    if (motion_state_ == MotionState::ACTIVE_02) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[OWNER] 0x02 斜移中忽略 /cmd_vel (只接受 /cmd_vel_crab)");
        return;
    }

    // ---- 实时读参数 (支持 ros2 param set 立即生效) ----
    const bool allow_reverse = this->get_parameter("allow_reverse").as_bool();
    const float max_reverse_speed = static_cast<float>(
        std::max(0.0, this->get_parameter("max_reverse_speed").as_double()));
    const bool enable_spin = this->get_parameter("enable_spin_mode").as_bool();
    // ★【2026-09-28 修正】这两个阈值原先只在构造函数里读一次,
    //   导致 `ros2 param set spin_wz_enter 0.05` 只改了参数服务器、
    //   实际判定仍用旧值 -> 必须重启节点。现改为与 enable_spin_mode
    //   一致的【实时读取】, 调参无需重启。
    const double spin_vx_eps = this->get_parameter("spin_vx_epsilon").as_double();
    const double spin_wz_enter =
        std::max(1e-6, this->get_parameter("spin_wz_enter").as_double());
    spin_wz_enter_ = spin_wz_enter;   // 同步到成员变量, 供日志/其它分支使用

    const float raw_vx = static_cast<float>(msg->linear.x);
    const float raw_vz = static_cast<float>(msg->angular.z);

    // ============================================================
    // ★★★ 纯旋转意图识别 —— 必须在任何低速死区【之前】 ★★★
    // ------------------------------------------------------------
    // 【为何顺序关键】底层的 min_moving_speed_ 归零会把
    //     (vx=0, wz=0.12)  这种真自旋请求也一并抹成 (0,0),
    //   那样 0x04 切换就永远不会触发。因此先在这里分流。
    //
    // 三类输入 (阈值默认 spin_vx_epsilon=0.002, spin_wz_enter=0.05):
    //   spin_intent  : |vx|<=eps 且 |wz|>=enter  -> 申请 0x04
    //   tiny_residual: |vx|<=eps 且 |wz|< enter   -> 静默归零, 绝不切模式
    //   其它          : 正常阿克曼处理
    //
    // ⚠ spin_wz_enter 为何不能用很低的 0.005 (2026-09-28 实测):
    //   接 RotationShim 后测 /cmd_vel_nav 862 帧:
    //     微调残余 (|vx|≈0, 0.005<=|wz|<0.05) : 670 帧 中位 0.0154
    //     真旋转   (|vx|≈0, |wz|>=0.05)       :   0 帧
    //   低阈值会把 MPPI 的"到点微调残余"误判为旋转意图 -> 切 0x04 ->
    //   0x04 下 Vx 被丢弃 -> 车只能缓慢自旋, 位置永不收敛 -> 死锁 ABORTED。
    //   故取 0.05: 残余最大值 0.0281 < 0.05 < 0.12(Shim 真旋转)。
    // ============================================================
    const auto command_class = manda_policy::classifyNav2Command(
        raw_vx, raw_vz, spin_vx_eps, spin_wz_enter, enable_spin);
    const float abs_vx_raw = std::abs(raw_vx);
    const bool spin_intent = command_class.spin_intent;
    const bool tiny_residual = command_class.tiny_residual;

    // ---- 非运动状态 (接管/故障): 不接受任何运动命令 ----
    if (motion_state_ == MotionState::REMOTE_OVERRIDE ||
        motion_state_ == MotionState::MODE_ERROR)
    {
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_vz_ = 0.0f;
        return;
    }

    // ---- 切换中 (PREPARE_*/WAIT_*): 缓存意图但不立即执行 ----
    if (motion_state_ != MotionState::ACTIVE_01 &&
        motion_state_ != MotionState::ACTIVE_04)
    {
        // ★ 2026-10-29：切换期间**只缓存 + 记时刻**，绝不重置切换计时 ★
        //   旧实现每帧都写 pending_spin_wz_，而进入 ACTIVE_04 后原样重放，
        //   等于把 1 秒前（还在 0x01）的方向拿到 0x04 里去执行。
        //   现在记录"这条指令多新"，确认模式后由 ACTIVE_04 用
        //   spinCommandStillValid() 决定还能不能用。
        if (spin_intent) {
            pending_spin_wz_ = std::clamp(raw_vz,
                -static_cast<float>(max_spin_angular_vel_),
                 static_cast<float>(max_spin_angular_vel_));
            spin_sec_since_pending_ = 0.0;   // 本拍刚更新
            spin_sec_since_intent_ = 0.0;
        }
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_vz_ = 0.0f;
        return;
    }

    // ============================================================
    // ACTIVE_04: 已在自旋模式
    // ------------------------------------------------------------
    // ★ 2026-10-29 重做：停车与退出**分开处理** ★
    //   旧判据：连续 spin_exit_confirm_frames_(=2) 帧无意图 ⇒ 退出 0x04。
    //   20 Hz 下只有 100 ms，而一次模式切换要 0.65~1.2 s，于是
    //       切进去 → 指令抖一帧 → 切出来 → 又要切进去
    //   实测一次导航目标里进出 5 次，净转角≈0，5 s 位移<0.10 m
    //   ⇒ controller_server 判 "Failed to make progress" → ABORTED。
    //
    //   新语义（decideSpinHold）：
    //     · 零速      ⇒ 立即停车（allow_spin=false），但保持 0x04；
    //     · 前进命令  ⇒ 立即退出（Shim→MPPI 的正常切换）
    //     · 取消/急停/TF 失效/硬超时 ⇒ 立即停车 + 明确原因退出
    //     · 零速持续 > spin_zero_hold_sec ⇒ 才认定本次旋转结束
    // ============================================================
    if (motion_state_ == MotionState::ACTIVE_04) {
        if (spin_intent) {
            pending_spin_wz_ = std::clamp(raw_vz,
                -static_cast<float>(max_spin_angular_vel_),
                 static_cast<float>(max_spin_angular_vel_));
            spin_sec_since_pending_ = 0.0;
            spin_sec_since_intent_ = 0.0;
            last_spin_wz_ = pending_spin_wz_;
            target_vx_ = 0.0f;
            target_vz_ = pending_spin_wz_;
            return;
        }

        // ★ 收到明显前进命令 ⇒ 旋转阶段结束（Nav2 RotationShim→MPPI 的正常切换）★
        //   这条必须显式处理：否则 0x04 里的 vx 会被一直丢弃，
        //   Nav2 永远拿不到前进，最后照样 progress 超时。
        if (abs_vx_raw > static_cast<float>(spin_vx_epsilon_)) {
            pending_spin_wz_ = 0.0;
            last_spin_wz_ = 0.0;
            spin_exit_reason_ = manda_motion::SpinExitReason::ForwardCmd;
            sendVelocityCommand(0.0f, 0.0f, 0.0f);
            RCLCPP_INFO(this->get_logger(),
                "[SPIN-EXIT] 退出 0x04 session=%u reason=%s (vx=%.4f)，"
                "已停车，开始回 0x01（只请求一次）",
                spin_session_id_,
                manda_motion::spinExitReasonName(spin_exit_reason_), raw_vx);
            setReason("自旋结束: FORWARD_CMD");
            enterState(MotionState::PREPARE_RETURN_01);
            // 参照物: 本帧的前进指令等回到 ACTIVE_01 后由 Nav2 重发
            target_vx_ = 0.0f;
            target_vz_ = 0.0f;
            return;
        }

        // 零速或微小残余：立即停车，但**留在 0x04**
        //   是否真正退出由 velocityLoop 的保持窗口/硬超时决定
        target_vx_ = 0.0f;
        target_vz_ = 0.0f;
        return;
    }

    // ============================================================
    // ACTIVE_01: 正常阿克曼行驶
    // ============================================================
    if (spin_intent) {
        pending_spin_wz_ = std::clamp(raw_vz,
            -static_cast<float>(max_spin_angular_vel_),
             static_cast<float>(max_spin_angular_vel_));
        spin_sec_since_pending_ = 0.0;
        spin_sec_since_intent_ = 0.0;
        // 切换完成前必须停车
        target_vx_ = 0.0f;
        target_vz_ = 0.0f;
        // ★ 同一次旋转只发起一次进入请求（SpinEnterState::armed）★
        const auto ent = manda_motion::updateSpinEnter(
            spin_enter_state_, true, spin_enter_cfg_);
        if (ent.request_enter) {
            ++spin_session_id_;
            spin_exit_reason_ = manda_motion::SpinExitReason::None;
            RCLCPP_INFO(this->get_logger(),
                "[MODE-REQUEST] reason=SPIN_INTENT 0x01 -> 0x04 (wz=%.4f, session=%u)",
                pending_spin_wz_, spin_session_id_);
            enterState(MotionState::PREPARE_04);
        }
        return;
    }

    // 意图中断：只清计数，不清已缓存的 pending（切换中还要用）
    manda_motion::updateSpinEnter(spin_enter_state_, false, spin_enter_cfg_);

    if (tiny_residual) {
        // 微小残余: 静默归零, 不报警、不切模式
        target_vx_ = 0.0f;
        target_vz_ = 0.0f;
        return;
    }

    // ---- 下面才是原来的阿克曼处理 ----
    float requested_vx = raw_vx;
    float requested_vz = raw_vz;

    // ---- 第一层: 倒车安全门 ----
    // 允许倒车是"能退出死胡同"的必要条件: 原地自旋无法替代倒车,
    // 狭窄死胡同可能没有足够空间让 0.73m × 0.50m 车体旋转。
    if (!allow_reverse && requested_vx < 0.0f) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Reverse command blocked: vx=%.3f", requested_vx);
        requested_vx = 0.0f;
    }

    // ---- 第二层: 整车速度限幅 ----
    // 0x01 模式下四轮解算由 VCU 完成, 上位机只保证整车级安全边界。
    requested_vx = std::clamp(requested_vx,
                              -max_reverse_speed,
                              static_cast<float>(max_forward_speed_));

    // ---- 角速度限幅 ----
    // 只有阿克曼一种运动方式, 因此 Vz 只有一个上限 max_angular_vel_
    // (原 V2.08~V2.16 还曾按"自旋段"放宽到 max_spin_angular_vel_, 已删除)。
    requested_vz = std::clamp(requested_vz,
                              -static_cast<float>(max_angular_vel_),
                              static_cast<float>(max_angular_vel_));

    // ============================================================
    // 阿克曼运动约束 (入口层)
    // ------------------------------------------------------------
    // 唯一合法的速度组合:
    //   |Vx| >= min_moving_speed  →  |Vz| <= |Vx| / R_min  (沿圆弧行驶)
    //   |Vx| <  min_moving_speed  →  Vx = 0 且 Vz = 0      (停车)
    // 被禁止的只有 Vx=0 而 Vz≠0 —— 阿克曼几何下前轮必须靠车身前进
    //   才能产生横摆, 静止时打方向盘车也不会转。
    //
    // 注意: 绝不能用"Vx、Vz 同比例缩小"来限曲率 —— 分子分母同时缩小,
    //       转弯半径完全不变, 那只是整体降速, 不是曲率限制 (旧版错误)。
    // 本函数只是入口层的第一道整形; 真正不可绕过的强制点在
    //   sendVelocityCommand() (0x402 唯一出口), 因为加速度斜坡
    //   approach() 会在这里之后把 cmd_vx_ 衰减经过接近 0 的值。
    // ============================================================
    const float abs_vx = std::abs(requested_vx);

    if (abs_vx < static_cast<float>(min_moving_speed_)) {
        // 低速: 阿克曼几何下不允许"只转不走"。本分支覆盖三类输入:
        //   a) 极低速圆弧 (Vx 很小, Vz≠0) —— 几何上 R=Vx/Vz 可能合法,
        //      但整车速度低于底盘下限, 发下去车也走不动
        //   b) 纯停车指令 (Vx≈0, Vz≈0)   —— 归零, 避免残留极小值反复微动
        //   c) 纯旋转请求 (Vx≈0, Vz≠0)   —— 阿克曼下非法(前轮必须靠车身
        //      前进才能产生横摆), 只能归零
        //
        // 走到本分支说明: enable_spin_mode 为 false (真自旋请求已在
        //   cmdVelCallback 开头的 spin_intent 分流处被截走), 或开关为 true
        //   但 |Vz| 未达 spin_wz_enter —— 两种情况下都不该切 0x04。
        if (std::abs(requested_vz) > 1e-6f) {
            const double r = std::abs(requested_vz) > 1e-9f
                ? static_cast<double>(abs_vx / std::abs(requested_vz)) : 0.0;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[ACKERMANN-STOP] 低速命令归零: vx=%.4f wz=%.4f (R=%.3fm; "
                "速度低于下限 %.4f 无法阿克曼行驶; 如需原地旋转请设 "
                "enable_spin_mode:=true 走 0x04)",
                requested_vx, requested_vz, r, min_moving_speed_);
        }
        requested_vx = 0.0f;
        requested_vz = 0.0f;
    } else {
        // 正常行驶: 按 R >= R_min 限制 |Vz| (保留正常转弯能力)
        const float max_curve_wz = static_cast<float>(
            abs_vx / static_cast<double>(native_min_turning_radius_));
        const float wz_before = requested_vz;
        requested_vz = std::clamp(requested_vz, -max_curve_wz, max_curve_wz);
        if (std::abs(wz_before - requested_vz) > 1e-4f) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[CURV_LIMIT] wz %.3f -> %.3f (vx=%.3f, R_min=%.2fm)",
                wz_before, requested_vz, requested_vx, native_min_turning_radius_);
        }
    }

    target_vx_ = requested_vx;
    target_vy_ = 0.0f;   // 0x01 阿克曼下 Vy 必须为 0
    target_vz_ = requested_vz;

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "[CMD] allow_reverse=%d in(%.3f,%.3f) -> out(%.3f,%.3f)",
        static_cast<int>(allow_reverse),
        msg->linear.x, msg->angular.z,
        target_vx_, target_vz_);
}

// ============================================================
// 2026-10-28: 蟹形能力参数运行中刷新
// ------------------------------------------------------------
// 背景（真实缺陷）：crab_dir_verified_deg / crab_allow_unverified_start
// 原本只在构造函数读一次，于是：
//   · `ros2 param set` 只改了参数服务器，桥内部仍是旧值；
//   · 受限标定入口需要的"临时开放 0x02"无法生效；
//   · 而 verified=0 时 max_dir_deg=0 ⇒ crabDirAllowed() 恒 false
//     ⇒ 任何非零速度向量被整条拒绝 ⇒ 标定所需的那 0.15 m 也发不出去。
//
// 本函数只让参数**能生效**，不改变任何安全语义：
//   · 有效轮角仍由 effectiveCrabDirDeg() 统一计算；
//   · verified>0 时取 min(协议, 实测)，与三处一致性要求不变；
//   · 仍未标定时，只有显式 allow_unverified_start=true 才放开，
//     且会打 WARN 提醒这是"未验证"状态。
//
// 调用点：/cmd_vel_crab 入口（20 Hz，仅 0x02 期间）、
//         以及执行权/模式请求服务里 —— 都在下发速度之前。
// 开销：每次 4~6 次 get_parameter（map 查找 + 短锁），可忽略。
// ============================================================
void MandaCanBridge::refreshCrabCapability()
{
    const bool enabled = this->get_parameter("enable_crab_mode").as_bool();
    const double protocol = this->get_parameter("crab_max_dir_deg").as_double();
    const double verified = this->get_parameter("crab_dir_verified_deg").as_double();
    const bool unverified = this->get_parameter("crab_allow_unverified_start").as_bool();
    const bool reverse = this->get_parameter("crab_allow_reverse_vx").as_bool();
    const bool require_wheel = this->get_parameter("crab_require_wheel_ready").as_bool();

    manda_motion::CrabCapability cap;
    cap.protocol_deg = protocol;
    cap.verified_deg = verified;
    cap.allow_unverified = unverified;
    const double eff = manda_motion::effectiveCrabDirDeg(cap);

    // 只在**变化时**打日志：本函数按 20 Hz 调用，不能刷屏
    const bool changed =
        (std::abs(eff - crab_cap_last_eff_deg_) > 1e-9) ||
        (unverified != crab_cap_last_unverified_) ||
        (reverse != crab_cap_last_reverse_) ||
        (enabled != crab_cap_last_enabled_);

    crab_cap_last_eff_deg_ = eff;
    crab_cap_last_unverified_ = unverified;
    crab_cap_last_reverse_ = reverse;
    crab_cap_last_enabled_ = enabled;

    enable_crab_mode_ = enabled;
    crab_limits_.max_dir_deg = eff;
    crab_limits_.allow_reverse_vx = reverse;
    crab_limits_.dir_snap_tol_deg =
        this->get_parameter("crab_dir_snap_tol_deg").as_double();
    crab_allow_unverified_start_ = unverified;
    crab_require_wheel_ready_ = require_wheel;

    if (!changed) {
        return;
    }

    RCLCPP_INFO(this->get_logger(),
        "[CRAB-CAP] 运行参数已刷新: enable_crab=%d 协议=%.1f° 实测=%.1f° "
        "允许未验证起步=%d 允许反向=%d ⇒ 有效轮角上限=%.1f°",
        static_cast<int>(enabled), protocol, verified,
        static_cast<int>(unverified), static_cast<int>(reverse), eff);

    if (enabled && unverified && verified <= 0.0) {
        RCLCPP_WARN(this->get_logger(),
            "[CRAB-CAP] ⚠ 当前处于【未验证】状态：crab_allow_unverified_start=true "
            "且 crab_dir_verified_deg=0 ⇒ 按协议值 %.1f° 放行。"
            "仅用于受限标定：低速、短距、限时，现场必须有急停与人员看护。"
            "标定完成后必须把本参数恢复为 false，并把实测值写入 "
            "crab_dir_verified_deg（桥 / crab_to_pose / 协调器三处一致）。",
            eff);
    }
    if (eff <= 0.0) {
        RCLCPP_WARN(this->get_logger(),
            "[CRAB-CAP] 蟹形仍【完全未开放】（实测=0 且不允许未验证起步）"
            "⇒ 任何非零 0x02 速度向量都会被整条拒绝，车不会动。");
    }
}

// ============================================================
// ★ 2026-10-29：/cmd_vel_spin —— 自研 Spin 的独立速度入口 ★
// ------------------------------------------------------------
// 为什么必须独立（复核意见第 2 条）：
//   旧方案想在 /cmd_vel 上"按数值识别"自研 Spin（|vx|≈0 且 |wz|>=enter），
//   但这不是来源标识：
//     · Nav2 RotationShim 发的纯旋转数值完全一样；
//     · velocity_smoother 的平滑零速也是 (0,0)，会与持有者的停车帧混在一起，
//       无法区分"我要停"与"别人发了个零"。
//   现在改成：独立话题 + 独立执行权(OWNER_SPIN) + 纯函数判定
//   （manda_motion::spinChannelEntry，可离线单测）。
//
// 语义（三条硬规则）：
//   ① 只有 OWNER_SPIN 持有者能写。无执行权时**连零速也丢弃**，
//      避免别的来源用零速顶掉持有者的旋转意图；
//   ② 只接受纯旋转（|vx|,|vy| 在噪声级）。不允许借这个入口做平移；
//   ③ 持有者自己的零速**立即生效**：直接清零目标并开始回 0x01，
//      不经 spin_exit_confirm_frames 防抖，也不看 enable_spin_mode。
//
// 模式切换仍由桥负责：非零旋转进入 PREPARE_04（内部先停稳确认 + 静默 +
// 0x401#04），零速则进入 PREPARE_RETURN_01。
// ============================================================
void MandaCanBridge::cmdVelSpinCallback(
    const geometry_msgs::msg::Twist::SharedPtr msg)
{
    // ★ 2026-12-02：锁存后 /cmd_vel_spin 一律丢弃（含停车帧也无害，
    //   目标已在锁存的那一拍被清零）。
    if (!guardMotionPermitted()) {
        std::lock_guard<std::mutex> lock(velocity_mutex_);
        target_vx_ = 0.0f;
        target_vz_ = 0.0f;
        cmd_vx_ = 0.0f;
        cmd_vz_ = 0.0f;
        pending_spin_wz_ = 0.0;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
            "[GUARD] 丢弃 /cmd_vel_spin：运动保护已锁存/未就绪");
        return;
    }
    const double spin_vx_eps =
        this->get_parameter("spin_vx_epsilon").as_double();
    const double spin_wz_min = std::max(
        1e-6, this->get_parameter("spin_wz_enter").as_double());
    const bool spin_enabled = this->get_parameter("enable_spin_mode").as_bool();

    manda_motion::SpinEntryInput in;
    in.spin_enabled = spin_enabled;
    in.owner_ok = ownerAllows(OWNER_SPIN);
    in.remote_override = remote_override_.load();
    in.estop = hw_estop_active_.load() || is_estopped_.load();
    in.vx = msg->linear.x;
    in.vy = msg->linear.y;
    in.wz = msg->angular.z;
    in.vx_eps = spin_vx_eps;
    in.wz_min = spin_wz_min;

    const auto entry = manda_motion::spinChannelEntry(in);

    if (entry.state == manda_motion::SpinEntryState::Reject) {
        const auto snap = ownerSnapshot();
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[SPIN-CMD] 丢弃 /cmd_vel_spin in(%.3f,%.3f,%.3f) owner=%d: %s",
            in.vx, in.vy, in.wz, snap.kind, entry.reason.c_str());
        return;
    }

    last_cmd_time_ms_.store(steadyNowMs());
    last_cmd_time_ = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(velocity_mutex_);

    if (entry.state == manda_motion::SpinEntryState::AcceptStop) {
        // ---- 持有者自己的停车：立即生效 ----
        // 不清 pending、不等防抖：目标与待发值同一帧清零，
        // 随后由状态机按 PREPARE_RETURN_01 走"停稳 → 静默 → 0x401#01"。
        pending_spin_wz_ = 0.0;
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_vz_ = 0.0f;
        cmd_vx_ = 0.0f;
        cmd_vy_ = 0.0f;
        cmd_vz_ = 0.0f;
        manda_motion::rearmSpinEnter(spin_enter_state_);
        spin_sec_since_intent_ = -1.0;
        spin_sec_since_pending_ = -1.0;
        crab_ramp_.reset();
        crab_vel_.clear();
        if (motion_state_ == MotionState::ACTIVE_04 ||
            motion_state_ == MotionState::PREPARE_04 ||
            motion_state_ == MotionState::WAIT_04)
        {
            // 0x04 下必须按 0x04 的帧型发零速，再走回 0x01
            sendVelocityCommand(0.0f, 0.0f, 0.0f);
            enterState(MotionState::PREPARE_RETURN_01);
            RCLCPP_INFO(this->get_logger(),
                "[SPIN-CMD] 持有者请求停车 -> 已发零速并开始回 0x01");
        } else {
            // 还没进 0x04（例如 PREPARE_04 之前就撤单）：按当前模式发零速
            sendZeroForConfirmedMode(state_.current_mode);
            RCLCPP_INFO(this->get_logger(),
                "[SPIN-CMD] 停车请求（当前不在 0x04，state=%d）",
                static_cast<int>(motion_state_));
        }
        return;
    }

    // ---- 接受非零旋转意图 ----
    const double wz = std::clamp(
        entry.wz,
        -static_cast<double>(max_spin_angular_vel_),
        static_cast<double>(max_spin_angular_vel_));
    pending_spin_wz_ = static_cast<float>(wz);
    last_spin_wz_ = pending_spin_wz_;
    target_vx_ = 0.0f;
    target_vy_ = 0.0f;
    target_vz_ = pending_spin_wz_;
    crab_ramp_.reset();
    crab_vel_.clear();

    // ============================================================
    // ★ 2026-12-01：接受意图必须同时刷新"指令新鲜度"★
    // ------------------------------------------------------------
    // 【真机缺陷】本函数（/cmd_vel_spin 专用入口）原来只写 pending_spin_wz_，
    //   从不更新 spin_sec_since_pending_ / spin_sec_since_intent_。
    //   这两个值只在 ACTIVE_01 入口被置 -1.0（"本次会话还没收到过"），
    //   而 ACTIVE_04 的发送判据是
    //       fresh = spinCommandStillValid(spin_sec_since_pending_, ...)
    //   且 spinCommandStillValid(-1.0) == false ⇒ **永远判"缓存指令已过期"**。
    //   实测桥日志（2026-12-01 18:16:43）：
    //     [SPIN-CMD] 更新旋转意图 wz=0.100 (owner=SPIN)
    //     [SPIN] 缓存的旋转指令已过期（-1000 ms > 350 ms），确认 0x04 后不重放
    //   ⇒ 0x04 已确认却一直发零速 ⇒ MandaSafeRotate 2.5 s 判"底盘未执行"
    //   ⇒ 起步阶段连续 8 次恢复仍转不动，表现为"走 0.5 m 停一下、再走"。
    // 修法：只要接受了非零意图，就以"此刻"作为新鲜度基线。
    // ============================================================
    spin_sec_since_pending_ = 0.0;
    spin_sec_since_intent_ = 0.0;

    if (motion_state_ == MotionState::ACTIVE_04) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[SPIN-CMD] 更新旋转意图 wz=%.3f (owner=SPIN)", wz);
        return;
    }
    if (motion_state_ == MotionState::PREPARE_04 ||
        motion_state_ == MotionState::WAIT_04)
    {
        // 已在切换途中：只更新目标，不重复发 0x401
        return;
    }
    if (motion_state_ == MotionState::ACTIVE_01) {
        // 明确请求（不是"从数值推断"），无需防抖帧数；PREPARE_04 内部
        // 仍会先做停稳确认 + 静默窗口，安全时序一条不少。
        manda_motion::rearmSpinEnter(spin_enter_state_);
        ++spin_session_id_;
        spin_exit_reason_ = manda_motion::SpinExitReason::None;
        RCLCPP_INFO(this->get_logger(),
            "[MODE-REQUEST] reason=SPIN_CHANNEL 0x01 -> 0x04 (wz=%.3f)", wz);
        enterState(MotionState::PREPARE_04);
        return;
    }
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "[SPIN-CMD] 当前状态 %d 不能进入 0x04：意图已缓存，等状态就绪",
        static_cast<int>(motion_state_));
}

// ============================================================
// 2026-10-26: /cmd_vel_crab —— 0x02 横移/斜移的唯一速度来源
// ------------------------------------------------------------
// 入口整形（随后还有 velocityLoop 的 CrabRamp 与 0x402 出口限幅）：
//   · 合速度上限 crab_max_speed
//   · 单轴上限 crab_max_vx / crab_max_vy
//   · Vx<0 由 crab_allow_reverse_vx 独立决定（不与 allow_reverse 共用）
//   · 合速度低于 min_moving_speed 判停车，且【立即】清空斜坡状态
//     （首帧停止命令必须立刻生效，不能等第二帧或看门狗）
// ============================================================
void MandaCanBridge::cmdVelCrabCallback(
    const geometry_msgs::msg::Twist::SharedPtr msg)
{
    // ★ 2026-12-02：锁存后 /cmd_vel_crab 一律丢弃并清零横移目标。
    if (!guardMotionPermitted()) {
        std::lock_guard<std::mutex> lock(velocity_mutex_);
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        cmd_vx_ = 0.0f;
        cmd_vy_ = 0.0f;
        crab_ramp_.reset();
        crab_ramp_active_ = false;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
            "[GUARD] 丢弃 /cmd_vel_crab：运动保护已锁存/未就绪");
        return;
    }
    // 2026-10-28: 入口先刷新蟹形能力（支持受限标定入口用 param set 开放/恢复）。
    //   放在 enable_crab_mode_ 判断之前，保证标定开始时读到的是最新值。
    refreshCrabCapability();

    if (!enable_crab_mode_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
            "[CRAB] 收到 /cmd_vel_crab 但 enable_crab_mode=false, 已忽略");
        return;
    }
    if (!ownerAllows(OWNER_CRAB)) {
        const auto snap = ownerSnapshot();
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[OWNER] 丢弃 /cmd_vel_crab (owner=%d): 执行权不在 CrabToPose",
            snap.kind);
        return;
    }

    last_cmd_time_ms_.store(steadyNowMs());
    last_cmd_time_ = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(velocity_mutex_);

    const double in_vx = static_cast<double>(msg->linear.x);
    const double in_vy = static_cast<double>(msg->linear.y);

    // ============================================================
    // 2026-10-26: 入口决策统一走 manda_policy::crabEntry()
    // ------------------------------------------------------------
    // 该函数与 test/test_bridge_guard.cpp 中验证的是同一份实现，语义：
    //   clear_all     ：首帧零速 / 非法输入 / 模式未激活 → 立即清空
    //                   目标速度、斜坡状态与待发值（同一帧生效，
    //                   不等第二帧、不等看门狗、不等 VCU 的 1s 有效期）
    //   publish       ：本帧产生有效横移目标
    //   blocked_reverse：Vx<0 被 crab_allow_reverse_vx 拦下
    // 注意：判断"是否停车"必须用【合速度】，不能用 |Vx| ——
    //   纯横移时 Vx=0，用 |Vx| 会把它误判成停车。
    // ============================================================
    const bool state_active = (motion_state_ == MotionState::ACTIVE_02);
    const auto e = manda_policy::crabEntry(in_vx, in_vy, crab_limits_, state_active);

    if (e.blocked_reverse) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[CRAB] 拒绝负 Vx (crab_allow_reverse_vx=false): in(%.3f,%.3f)",
            in_vx, in_vy);
    }
    if (e.blocked_direction) {
        // 过去这里是静默零速，看不出为什么车不动；现在明确报出来
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[CRAB-DIR] 方向 %.1f° 超出能力锥（上限 %.1f°，吸附容差 %.1f°），整条拒绝: in(%.3f,%.3f)",
            manda_policy::crabDirection(in_vx, in_vy) * 180.0 / M_PI,
            crab_limits_.max_dir_deg, crab_limits_.dir_snap_tol_deg,
            in_vx, in_vy);
    }
    if (e.dir_snapped) {
        // 越界量很小（纯侧移的噪声分量），已旋到能力边界，仍在锥内
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[CRAB-DIR] 方向 %.1f° 越界 %.2f°，已吸附到 %.1f°（仍在能力锥内）",
            manda_policy::crabDirection(in_vx, in_vy) * 180.0 / M_PI,
            e.dir_snap_deg,
            manda_policy::crabDirection(e.vx, e.vy) * 180.0 / M_PI);
    }
    if (e.clear_all) {
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_vz_ = 0.0f;
        cmd_vx_ = 0.0f;
        cmd_vy_ = 0.0f;
        cmd_vz_ = 0.0f;
        crab_vel_.clear();
        crab_ramp_.reset();
        crab_ramp_active_ = false;
        return;
    }
    if (!e.publish) {
        // 理论上不会到这里（clear_all 已覆盖），保守清空
        crab_vel_.clear();
        return;
    }

    target_vx_ = static_cast<float>(e.vx);
    target_vy_ = static_cast<float>(e.vy);
    target_vz_ = 0.0f;   // 0x02 下 Vz 必须为 0
    // 同步到速度缓存：零目标时它会拒绝写回非零待发值
    crab_vel_.setTarget(
        manda_guard::VelocityCache::Value{static_cast<double>(target_vx_),
            static_cast<double>(target_vy_), 0.0});

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "[CRAB-CMD] in(%.3f,%.3f) -> out(%.3f,%.3f) dir=%.1f° |v|=%.4f",
        in_vx, in_vy, static_cast<double>(target_vx_), static_cast<double>(target_vy_),
        manda_policy::crabDirection(target_vx_, target_vy_) * 180.0 / M_PI,
        manda_policy::combinedSpeed(target_vx_, target_vy_));
}

// ============================================================
// 2026-10-26: 执行权服务
// ------------------------------------------------------------
// 服务是【非阻塞】的：只发起请求，调用方必须通过 /chassis/motion_state
// 的 mode_ready / owner / stage 字段确认结果。
// 之所以不做成阻塞服务：状态推进依赖 CAN 反馈线程与速度线程，
// 在服务回调里 sleep 会与定时器/回调组互相阻塞，且掩盖真实时序。
// ============================================================
void MandaCanBridge::guardSnapshot(manda_motion::GuardSnapshot & out) const
{
    std::lock_guard<std::mutex> lock(guard_mutex_);
    out.latched = guard_latch_.latched();
    out.status_seen = guard_status_seen_;
    // 只信状态串：/motion_guard/ready 与 status 是两个话题，
    // 用两个话题各自的值拼状态会引入竞态。
    out.ready = guard_status_seen_ &&
        manda_motion::classifyGuardStatusText(guard_status_text_).ready;
    if (guard_status_stamp_ms_ > 0) {
        out.status_age_sec =
            static_cast<double>(steadyNowMs() - guard_status_stamp_ms_) / 1000.0;
    }
}

bool MandaCanBridge::guardMotionPermitted(std::string * why) const
{
    if (!guard_enforce_.load()) {
        return true;
    }
    manda_motion::GuardSnapshot s;
    guardSnapshot(s);
    const auto p = manda_motion::decideGuardPermission(
        s, guard_status_max_age_sec_);
    if (p == manda_motion::GuardPermission::kAllow ||
        p == manda_motion::GuardPermission::kUnknown)
    {
        return true;
    }
    if (why != nullptr) {
        std::lock_guard<std::mutex> lock(guard_mutex_);
        *why = std::string(manda_motion::guardPermissionName(p)) +
            "（/motion_guard/status=" +
            (guard_status_seen_ ? guard_status_text_ : "从未收到") + "）";
    }
    return false;
}

void MandaCanBridge::onGuardReady(const std_msgs::msg::Bool::SharedPtr msg)
{
    // ready 只用于日志/兼容；许可判定以 status 状态机串为准。
    guard_ready_.store(msg->data);
}

void MandaCanBridge::onGuardStatus(const std_msgs::msg::String::SharedPtr msg)
{
    bool newly_latched = false;
    {
        std::lock_guard<std::mutex> lock(guard_mutex_);
        guard_status_seen_ = true;
        guard_status_text_ = msg->data;
        guard_status_stamp_ms_ = steadyNowMs();
        newly_latched = guard_latch_.observe(
            true, guard_status_text_, guard_ready_.load());
    }

    manda_motion::GuardSnapshot s;
    guardSnapshot(s);
    const auto p = manda_motion::decideGuardPermission(
        s, guard_status_max_age_sec_);
    const int prev = guard_permission_.exchange(static_cast<int>(p));
    if (prev != static_cast<int>(p)) {
        RCLCPP_WARN(this->get_logger(),
            "[GUARD] 运动许可变化: %s -> %s | status=%s",
            manda_motion::guardPermissionName(
                static_cast<manda_motion::GuardPermission>(prev)),
            manda_motion::guardPermissionName(p),
            msg->data.c_str());
    }

    if (newly_latched) {
        stopForGuardLatch(msg->data.c_str());
    }
}

void MandaCanBridge::stopForGuardLatch(const char * why)
{
    {
        std::lock_guard<std::mutex> lock(velocity_mutex_);
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_vz_ = 0.0f;
        cmd_vx_ = 0.0f;
        cmd_vy_ = 0.0f;
        cmd_vz_ = 0.0f;
        crab_ramp_.reset();
        crab_ramp_active_ = false;
        stop_check_.reset();
    }
    RCLCPP_ERROR(this->get_logger(),
        "[GUARD] 运动保护已锁存（%s）⇒ 立即清零全部速度目标并停车，"
        "不等 cmd_vel 断流超时；此后拒绝任何新的执行权申请，"
        "直到人工重启导航栈（manda nav start）", why);
}

void MandaCanBridge::handleAcquireOwner(
    const std::shared_ptr<manda_motion_interfaces::srv::AcquireMotionOwner::Request> req,
    std::shared_ptr<manda_motion_interfaces::srv::AcquireMotionOwner::Response> res)
{
    // ============================================================
    // ★ 2026-12-02：运动许可检查必须**先于**执行权仲裁
    // ------------------------------------------------------------
    // 放在 velocity_mutex_ 之前：guard 回调的加锁顺序是
    // guard_mutex_ → velocity_mutex_，若这里先持 velocity_mutex_ 再取
    // guard_mutex_ 就会形成反向嵌套。
    // ============================================================
    {
        std::string why;
        if (!guardMotionPermitted(&why)) {
            res->success = false;
            res->token = 0;
            res->message = "运动保护已锁存/未就绪，拒绝授予运动执行权：" + why;
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[GUARD] 拒绝执行权申请 (name=%s mode=0x%02X): %s",
                req->owner_name.c_str(), req->requested_mode, why.c_str());
            return;
        }
    }

    std::lock_guard<std::mutex> lock(velocity_mutex_);

    // 2026-10-28: 先刷新能力参数，避免用构造时的旧值判断能否开放 0x02
    refreshCrabCapability();

    // ============================================================
    // ★ 2026-10-29：执行权类型由【请求的模式】决定，不再只看名字 ★
    // ------------------------------------------------------------
    //   requested_mode = 0x02 ⇒ OWNER_CRAB（只能写 /cmd_vel_crab）
    //   requested_mode = 0x04 ⇒ OWNER_SPIN（只能写 /cmd_vel_spin）
    //   其它                   ⇒ OWNER_NAV2
    // 名字仍用于日志/冲突提示。区分 SPIN 与 CRAB 是必须的：
    // 两者速度入口不同，混成一个 kind 会出现
    // "拿到 0x04 却还能写 /cmd_vel_crab" 这类串道。
    // ============================================================
    int want = OWNER_NAV2;
    if (req->requested_mode == manda_mode::CRAB) {
        want = OWNER_CRAB;
    } else if (req->requested_mode == manda_mode::SPIN) {
        want = OWNER_SPIN;
    } else if (req->owner_name == "nav2" || req->owner_name == "navigate_to_pose") {
        want = OWNER_NAV2;
    }

    if (!remote_override_.load() && !allowMotionTx()) {
        res->success = false;
        res->token = 0;
        res->message = "控制权未确认或控制权不在 CAN（遥控器接管/待机）";
        return;
    }
    if (remote_override_.load()) {
        res->success = false;
        res->token = 0;
        res->message = "人工接管中，拒绝授予运动执行权";
        return;
    }

    const int cur = ownerSnapshot().kind;
    if (cur != OWNER_NONE && cur != want) {
        res->success = false;
        res->token = 0;
        res->message = "已有其它执行者持有执行权 (owner=" +
            std::to_string(cur) + ", name=" + ownerSnapshot().name + ")";
        return;
    }

    // 0x02 需要显式开关，未启用时直接拒绝，避免"以为在横移其实没动"
    if (req->requested_mode == manda_mode::CRAB && !enable_crab_mode_) {
        res->success = false;
        res->token = 0;
        res->message = "enable_crab_mode=false，0x02 横移未启用";
        return;
    }
    // ★ 0x04 同理：未启用时**拒绝授予执行权**，因此不会进入 PREPARE_04、
    //   不会发 0x401、不会切模式、也不会产生任何非零速度。
    //   判定在纯函数 spinOwnerGate() 里（可离线单测）。
    if (req->requested_mode == manda_mode::SPIN) {
        const bool enable_spin = this->get_parameter("enable_spin_mode").as_bool();
        const auto gate = manda_motion::spinOwnerGate(
            enable_spin, true /* 上面已查过控制权 */, false,
            hw_estop_active_.load() || is_estopped_.load());
        if (!gate.allow) {
            res->success = false;
            res->token = 0;
            res->message = gate.reason;
            RCLCPP_WARN(this->get_logger(),
                "[OWNER] 拒绝 0x04 执行权请求 (name=%s): %s",
                req->owner_name.c_str(), gate.reason.c_str());
            return;
        }
    }
    if (!manda_mode::isRequestedMode(req->requested_mode)) {
        res->success = false;
        res->token = 0;
        res->message = "非法模式请求";
        return;
    }

    const double lease = (req->lease_sec > 0.0) ? req->lease_sec : owner_default_lease_sec_;
    uint32_t token = 0;
    {
        std::lock_guard<std::mutex> owner_lock(owner_mutex_);
        const auto grant = owner_.acquire(want, req->owner_name, steadyNowMs(), lease);
        if (!grant.ok) {
            res->success = false;
            res->token = 0;
            res->message = grant.reason;
            return;
        }
        token = grant.token;
    }

    requested_mode_.store(req->requested_mode);

    res->success = true;
    res->token = token;
    res->message = "执行权已授予，正在请求模式 " + std::to_string(req->requested_mode);

    RCLCPP_INFO(this->get_logger(),
        "[OWNER] 授予执行权: name=%s token=%u mode=0x%02X lease=%.1fs",
        req->owner_name.c_str(), token, req->requested_mode, lease);

    // 发起模式切换（当前状态决定走哪条 prepare 分支）
    if (req->requested_mode == manda_mode::CRAB) {
        enterState(MotionState::PREPARE_02);
    } else if (req->requested_mode == manda_mode::SPIN) {
        enterState(MotionState::PREPARE_04);
    } else if (motion_state_ != MotionState::ACTIVE_01) {
        enterState(MotionState::PREPARE_RETURN_01);
    }
}

void MandaCanBridge::handleReleaseOwner(
    const std::shared_ptr<manda_motion_interfaces::srv::ReleaseMotionOwner::Request> req,
    std::shared_ptr<manda_motion_interfaces::srv::ReleaseMotionOwner::Response> res)
{
    std::lock_guard<std::mutex> lock(velocity_mutex_);

    // ============================================================
    // ★ 2026-10-29：释放请求必须【幂等】★
    // ------------------------------------------------------------
    // 现场缺陷（PID 79757，15:18）：执行器 8.1 s 内发了 81 次释放请求，
    // 而旧实现每次都 enterState(PREPARE_RETURN_01)，而 enterState() 会
    //   · stop_check_.reset()    ⇒ 400 ms 停稳确认窗口永远凑不满
    //   · zero_frame_sent_=false ⇒ 每拍重发零速帧
    // 结果桥一直停在 stage=7，执行器 8 s 预算耗尽 → code=8，
    // 把真正的"无进展"原因盖掉了。
    //
    // 现在由纯函数 decideReleaseRequest() 统一判定（可离线单测）：
    //   · 同令牌重复请求 ⇒ 只回报"正在释放"，绝不重入、绝不重置计时；
    //   · 令牌不匹配 ⇒ 拒绝，不影响当前持有者；
    //   · 无人持有 ⇒ 幂等接受，不做状态迁移；
    //   · 已在 ACTIVE_01 ⇒ 直接释放，不再走切换时序。
    // ============================================================
    const auto owner_snap = ownerSnapshot();
    const bool owner_none = (owner_snap.kind == OWNER_NONE);
    if (owner_none && release_token_ != 0) {
        // 执行权已经交还，清理释放态簿记（旧令牌不再影响下一位持有者）
        release_token_ = 0;
    }
    const bool already_releasing =
        (release_token_ != 0) && (release_token_ == req->token);
    const bool already_active_01 = (motion_state_ == MotionState::ACTIVE_01);

    const auto decision = manda_motion::decideReleaseRequest(
        req->token, owner_snap.token, owner_none, already_releasing,
        already_active_01, req->return_to_mode_01);

    if (!decision.accept) {
        res->success = false;
        res->message = decision.message;
        RCLCPP_WARN(this->get_logger(),
            "[OWNER] 拒绝释放请求 (token=%u): %s",
            req->token, decision.message.c_str());
        return;
    }

    if (decision.duplicate) {
        // ★ 关键：只回报，不动状态机、不重置停稳/静默计时 ★
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[OWNER] 重复释放请求 (token=%u) 已忽略：不重入模式切换、不重置停稳计时 "
            "(stage=%d owner=%d)",
            req->token, static_cast<int>(motion_state_), owner_snap.kind);
        res->success = true;
        res->message = decision.message;
        return;
    }

    // ---- 清空一切待发速度（一次性，重复请求不会走到这里）----
    target_vx_ = 0.0f;
    target_vy_ = 0.0f;
    target_vz_ = 0.0f;
    cmd_vx_ = 0.0f;
    cmd_vy_ = 0.0f;
    cmd_vz_ = 0.0f;
    pending_spin_wz_ = 0.0;
    crab_ramp_.reset();

    if (decision.clear_owner_now) {
        release_token_ = 0;
        resetStopConfirmation();
        clearOwner("release_service");
        res->success = true;
        res->message = decision.message;
        RCLCPP_INFO(this->get_logger(),
            "[OWNER] 释放请求已受理 (token=%u)：%s",
            req->token, decision.message.c_str());
        return;
    }

    // ---- 需要完整回切时序 ----
    release_token_ = req->token;
    requested_mode_.store(manda_mode::FRONT_REAR_ACKERMANN);
    resetStopConfirmation();
    enterState(MotionState::PREPARE_RETURN_01);
    res->success = true;
    res->message = decision.message;
    RCLCPP_INFO(this->get_logger(),
        "[OWNER] 释放请求已受理 (token=%u) -> 停车并切回 0x01", req->token);
}

void MandaCanBridge::handleRequestMode(
    const std::shared_ptr<manda_motion_interfaces::srv::RequestMotionMode::Request> req,
    std::shared_ptr<manda_motion_interfaces::srv::RequestMotionMode::Response> res)
{
    // ★ 2026-12-02：锁存/未就绪时不再允许任何模式切换（免费用户拿着旧 token
    //   在锁存后把车切进 0x02/0x04）。与执行权申请同一判定口径。
    {
        std::string why;
        if (!guardMotionPermitted(&why)) {
            res->success = false;
            res->message = "运动保护已锁存/未就绪，拒绝模式切换：" + why;
            res->confirmed_mode = state_.current_mode;
            res->stage = static_cast<uint8_t>(motionStateCode());
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[GUARD] 拒绝模式切换请求 (token=%u mode=0x%02X): %s",
                req->token, req->requested_mode, why.c_str());
            return;
        }
    }

    std::lock_guard<std::mutex> lock(velocity_mutex_);

    // 2026-10-28: 同上，保证 require_wheel_ready / 能力判断用最新运行值
    refreshCrabCapability();

    res->confirmed_mode = state_.current_mode;
    res->stage = static_cast<uint8_t>(motionStateCode());

    if (!ownerTokenValid(req->token)) {
        res->success = false;
        res->message = "token 不匹配";
        return;
    }
    if (!manda_mode::isRequestedMode(req->requested_mode)) {
        res->success = false;
        res->message = "非法模式（仅允许 0x01/0x02/0x04）";
        return;
    }
    const auto owner_snap = ownerSnapshot();
    const bool owner_matches = manda_motion::ownerMatchesRequestedMode(
        static_cast<unsigned>(owner_snap.kind), req->token, req->requested_mode);
    if (!owner_matches) {
        res->success = false;
        res->message = "执行权类型与请求模式不匹配";
        RCLCPP_WARN(this->get_logger(),
            "[MODE-REQUEST] 拒绝模式请求 0x%02X: owner=%d token=%u",
            req->requested_mode, owner_snap.kind, req->token);
        return;
    }
    if (req->requested_mode == manda_mode::SPIN &&
        !this->get_parameter("enable_spin_mode").as_bool()) {
        res->success = false;
        res->message = "enable_spin_mode=false，0x04 原地旋转未启用";
        return;
    }
    if (req->requested_mode == manda_mode::CRAB && !enable_crab_mode_) {
        res->success = false;
        res->message = "enable_crab_mode=false，0x02 横移未启用";
        return;
    }
    if (remote_override_.load()) {
        res->success = false;
        res->message = "人工接管中，拒绝模式请求";
        return;
    }

    // 轮角验证策略：仅 0x02 有意义
    if (req->requested_mode == manda_mode::CRAB) {
        crab_require_wheel_ready_ = req->require_wheel_ready;
    }

    // 幂等：同一模式的重复请求不能重启切换流程。
    // 重启会重新发零速帧，而零速帧一旦落在 0x401 之后的静默窗口内，
    // 底盘就会放弃模式切换（表现为"请求成功但模式一直不确认"）。
    const bool same_mode_pending =
        (req->requested_mode == requested_mode_.load()) &&
        (motion_state_ == MotionState::PREPARE_02 ||
         motion_state_ == MotionState::WAIT_02 ||
         motion_state_ == MotionState::ACTIVE_02 ||
         motion_state_ == MotionState::PREPARE_04 ||
         motion_state_ == MotionState::WAIT_04 ||
         motion_state_ == MotionState::ACTIVE_04 ||
         motion_state_ == MotionState::PREPARE_RETURN_01 ||
         motion_state_ == MotionState::WAIT_RETURN_01);
    if (same_mode_pending) {
        res->success = true;
        res->message = "该模式已在切换/已激活，未重复下发 0x401";
        return;
    }

    requested_mode_.store(req->requested_mode);
    switch (req->requested_mode) {
        case manda_mode::CRAB:
            enterState(MotionState::PREPARE_02);
            break;
        case manda_mode::SPIN:
            enterState(MotionState::PREPARE_04);
            break;
        default:
            enterState(MotionState::PREPARE_RETURN_01);
            break;
    }
    res->success = true;
    res->message = "已发起模式切换，请轮询 /chassis/motion_state";
    RCLCPP_INFO(this->get_logger(),
        "[MODE-REQUEST] 服务请求 0x%02X (token=%u, require_wheel_ready=%d)",
        req->requested_mode, req->token, static_cast<int>(req->require_wheel_ready));
}

// ============================================================
// HeartBeat 看门狗
// ============================================================
void MandaCanBridge::watchdogCheck() {
    static bool was_timeout = false;
    const double elapsed =
        static_cast<double>(steadyNowMs() - last_cmd_time_ms_.load()) / 1000.0;

    if (elapsed > watchdog_timeout_ &&
        !is_estopped_.load() &&
        !hw_estop_active_.load()) {
        if (!was_timeout) {
            RCLCPP_WARN(this->get_logger(),
                "WATCHDOG: No cmd_vel for %.2fs, stopping safely", elapsed);

            std::lock_guard<std::mutex> lock(velocity_mutex_);

            target_vx_ = 0.0f;
            target_vy_ = 0.0f;
            target_vz_ = 0.0f;
            cmd_vx_ = 0.0f;
            cmd_vy_ = 0.0f;
            cmd_vz_ = 0.0f;
            pending_spin_wz_ = 0.0f;   // ★ 自旋目标立即清零
            crab_ramp_.reset();

            // 按底盘当前实际模式发零速停车帧。
            // 不能直接切状态 —— 状态机 (updateMotionStateMachine) 负责时序。
            // 这里只保证: 立刻有一帧零速落到总线上 (1 秒速度有效期不会拖车)。
            if (motion_state_ == MotionState::ACTIVE_01 ||
                motion_state_ == MotionState::ACTIVE_02)
            {
                sendZeroForConfirmedMode(state_.current_mode);
            }
            if (motion_state_ == MotionState::ACTIVE_02) {
                // ★ 横移中指令断流：立刻停 + 主动走"回 0x01"完整时序。
                //   不能等 VCU 的 1 秒速度有效期，也不能让它继续按最后矢量平移。
                RCLCPP_WARN(this->get_logger(),
                    "[CRAB-SAFETY] 横移中 cmd_vel 超时 %.2fs -> 停止平移并切回 0x01",
                    elapsed);
                setReason("横移指令断流，已停车");
                clearOwner("crab_cmd_timeout");
                enterState(MotionState::PREPARE_RETURN_01);
            } else if (motion_state_ == MotionState::ACTIVE_04) {
                // ★ 安全关键 (2026-09-28): 自旋中命令中断必须立即停转,
                //   并主动开始"回到 0x01"的完整时序。
                //   否则小车会持续用最后一次 Vz 旋转 (VCU 速度有 1s 有效期)。
                // ★ 2026-10-29：走与其它退出点同一套原因记录 ★
                //   与 velocityLoop 的零速保持窗口不冲突：看门狗判的是
                //   "整条 cmd_vel 都没了"（>0.5 s），比保持窗口更严。
                sendVelocityCommand(0.0f, 0.0f, 0.0f);
                spin_exit_reason_ = manda_motion::SpinExitReason::CmdStale;
                RCLCPP_WARN(this->get_logger(),
                    "[SPIN-EXIT] 退出 0x04 session=%u reason=%s "
                    "(cmd_vel 中断 %.2fs) -> 停车并回 0x01",
                    spin_session_id_,
                    manda_motion::spinExitReasonName(spin_exit_reason_), elapsed);
                setReason("自旋结束: CMD_STALE(看门狗)");
                enterState(MotionState::PREPARE_RETURN_01);
            }

            was_timeout = true;
        }
    } else if (elapsed <= watchdog_timeout_) {
        was_timeout = false;
    }
}

// ============================================================
// 循环下发线程: 整车阿克曼速度下发 (0x402)
// ------------------------------------------------------------
// 每轮工作只有三件事:
//   1) 整车加速度斜坡 (max_linear_accel_ / max_angular_accel_)
//   2) 推进运动状态机 (处理 0x401 切换与静默时序)
//   3) 由状态机在 ACTIVE_01 下发 0x402(Vx, 0, Vz)
// 不解算 0x403/0x404 —— 四轮转角与轮速由 VCU 按前后轮阿克曼几何
// 自行分配。
// ============================================================
void MandaCanBridge::velocityLoop() {    while (rclcpp::ok() && velocity_running_) {
        // ============================================================
        // 急停处理 (按底盘当前实际模式选正确的帧型)
        // ------------------------------------------------------------
        // 置零目标速度并立即发一帧停车; 不可无条件发 0x402:
        //   若底盘此刻是 0x08 逐轮控制, 0x402 无效;
        //   若处于 250ms 静默窗口内, 发任何帧都会破坏 0x401 衔接。
        // 这两点由 sendZeroForConfirmedMode() 内部统一处理。
        // ============================================================
        if (hw_estop_active_ || is_estopped_) {
            {
                std::lock_guard<std::mutex> estop_lock(velocity_mutex_);
                target_vx_ = 0.0f;
                target_vy_ = 0.0f;
                target_vz_ = 0.0f;
                cmd_vx_ = 0.0f;
                cmd_vy_ = 0.0f;
                cmd_vz_ = 0.0f;
                crab_ramp_.reset();
                crab_vel_.clear();
                if (ownerSnapshot().kind != OWNER_NONE) {
                    setReason("急停/故障：已回收运动执行权");
                    clearOwner("estop");
                }
                sendZeroForConfirmedMode(state_.current_mode);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(loop_ms_));
            continue;
        }

        // ============================================================
        // ★ 2026-12-01：CAN 接收断流 → 主动停车 + 零速里程计（冻结位姿）★
        // ------------------------------------------------------------
        // 现场事故（18:17 真机）：PCAN-USB 被 USB hub 以 "EMI?" 重新枚举，
        //   桥重建 socket 后 TX 正常、总线 ERROR-ACTIVE，但底盘一帧不回。
        //   旧实现没有"反馈断流"分支 ⇒ /odom_wheel 停发 ⇒ EKF 把最后的
        //   vx 无限外推 ⇒ 真机不动而 RViz 车模一直跑、AMCL 被拖到残差
        //   316 mm、看门狗误报"AMCL 收敛到错误位姿"。
        // 这里的处置是唯一安全的顺序：
        //   ① 零目标 + 主动发零速帧（底盘可能只是不回帧、仍能收命令）；
        //   ② 以"位姿冻结、twist=0"发布 /odom_wheel，把 EKF 钉住；
        //   ③ 把 last_time_ 归到"现在"，恢复时不会把断流时长算进积分。
        // 不在此处 clearOwner()：断流期间切模式没有意义（确认也收不到），
        //   执行权租约超时逻辑会自己回收。
        // ============================================================
        if (canRxStale(steadyNowMs())) {
            {
                std::lock_guard<std::mutex> lock(velocity_mutex_);
                target_vx_ = 0.0f;
                target_vy_ = 0.0f;
                target_vz_ = 0.0f;
                cmd_vx_ = 0.0f;
                cmd_vy_ = 0.0f;
                cmd_vz_ = 0.0f;
                pending_spin_wz_ = 0.0f;
                last_spin_wz_ = 0.0f;
                crab_vel_.clear();
                crab_ramp_.reset();
                crab_ramp_active_ = false;
                sendZeroForConfirmedMode(state_.current_mode);
                publishZeroOdom();
                last_time_ = this->now();
                // ★ 2026-12-01：把"底盘链路故障"写进 MotionState（bit7）。
                //   只看 /odom_wheel 已经判断不出来流了 —— 本分支会持续
                //   发布零速里程计（这是为了让 EKF 停住）。上层必须靠
                //   fault_flags 才知道"底盘没回帧"，而不是"定位漂移"。
                fault_flags_.fetch_or(kFaultCanRxStale);
                setReason("CAN RX 断流：超过阈值未收到任何底盘反馈，"
                          "已主动零速并冻结位姿");
                // ★ 断流分支提前 continue，正常路径里的状态发布会跳过；
                //   必须在这里补发，否则上层看不到 bit7 与 fb_age。
                publishChassisMode();
                publishMotionState();
            }
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[CAN-RX] 已 %.0f ms 未收到任何底盘反馈：已主动发零速并发布"
                "零速里程计（位姿冻结，EKF 停止外推）。检查 PCAN/USB 与底盘供电",
                static_cast<double>(canRxAgeMs(steadyNowMs())));
            std::this_thread::sleep_for(std::chrono::milliseconds(loop_ms_));
            continue;
        }

        // ============================================================
        // 单控制链
        // ------------------------------------------------------------
        // 整车速度经加速度斜坡后, 一律由 0x402 下发, 模式恒为 0x01:
        //   VCU 解算四轮转角与轮速, 走圆弧完成所有转向。
        // 锁内完成"斜坡 + 状态机推进 + 发送", 锁外休眠 ——
        // 不可持锁休眠, 否则会阻塞 cmd_vel 更新 / 0x104 反馈 / 看门狗。
        // ============================================================
        {
            std::lock_guard<std::mutex> lock(velocity_mutex_);

            const double dt = static_cast<double>(loop_ms_) / 1000.0;

            // ★ 2026-10-29：推进"距上次旋转意图 / 距上次缓存指令"的计时 ★
            //   用循环周期累加而不是读时钟，避免与 cmdVelCallback 争用时序；
            //   负值表示"本次会话还没收到过"，保持负值不累加。
            if (spin_sec_since_intent_ >= 0.0) {
                spin_sec_since_intent_ += dt;
            }
            if (spin_sec_since_pending_ >= 0.0) {
                spin_sec_since_pending_ += dt;
            }

            // 2026-10-26: 执行权租约巡检（超时自动停车并交还）
            expireOwnerIfNeeded();

            // ============================================================
            // 2026-10-26: 0x02 ↔ 其它模式的速度通道完全不同，必须分开整形
            // ------------------------------------------------------------
            //   0x01/0x04：逐轴 approach() 斜坡（历史行为，保持不变）
            //   0x02     ：CrabRamp —— 按【合速度】限加速度/减速度，
            //               且方向突变必须先减速到 0
            //   为什么 0x02 不能复用逐轴 approach：
            //     单轴限幅会改变矢量方向（Vx=0.05,Vy=0.05 时只削 Vx
            //     就变成纯横移），横移方向一旦偏离，位置闭环会发散。
            // ============================================================
            if (motion_state_ == MotionState::ACTIVE_02 ||
                crab_ramp_active_)
            {
                const auto shaped = crab_ramp_.update(
                    target_vx_, target_vy_, dt, crab_limits_, crab_ramp_cfg_);
                cmd_vx_ = static_cast<float>(shaped.vx);
                cmd_vy_ = static_cast<float>(shaped.vy);
                cmd_vz_ = 0.0f;
                // 写入速度缓存：目标为零时它拒绝写回非零，杜绝"停车又动一下"
                crab_vel_.setCommand(
                    manda_guard::VelocityCache::Value{
                        static_cast<double>(cmd_vx_), static_cast<double>(cmd_vy_), 0.0});
                crab_ramp_active_ =
                    (motion_state_ == MotionState::ACTIVE_02) &&
                    (manda_policy::combinedSpeed(cmd_vx_, cmd_vy_) > 1e-6);
            } else {
                const bool same_direction =
                    (target_vx_ == 0.0f || cmd_vx_ == 0.0f ||
                     (target_vx_ > 0.0f) == (cmd_vx_ > 0.0f)) &&
                    (target_vz_ == 0.0f || cmd_vz_ == 0.0f ||
                     (target_vz_ > 0.0f) == (cmd_vz_ > 0.0f));

                const bool shrinking =
                    (std::abs(target_vx_) < std::abs(cmd_vx_)) ||
                    (std::abs(target_vz_) < std::abs(cmd_vz_));

                if (shrinking && same_direction) {
                    // 同向减速: 立即跟随, 保证及时停车
                    cmd_vx_ = target_vx_;
                    cmd_vz_ = target_vz_;
                } else {
                    cmd_vx_ = approach(cmd_vx_, target_vx_, max_linear_accel_ * dt);
                    cmd_vz_ = approach(cmd_vz_, target_vz_, max_angular_accel_ * dt);
                }
                cmd_vy_ = 0.0f;
            }

            // ---- 运动状态机推进 (内部负责模式切换与 0x402 下发) ----
            updateMotionStateMachine();

            // 2026-10-23: 10Hz 发布底盘运动模式状态（旧布局，保持兼容）
            publishChassisMode();
            // 2026-10-26: 可扩展状态（真实反馈时间/序号、执行权、轮角）
            publishMotionState();

            // ---- 诊断日志 (5s 节流) ----
            if (motion_state_ == MotionState::ACTIVE_01) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "[DRIVE] ACK01 | cmd(%.3f, %.3f) actual_mode=0x%02X fb(%.3f,%.3f) R=%.2fm",
                    cmd_vx_, cmd_vz_, state_.current_mode,
                    state_.motion_vx, state_.motion_vz,
                    (std::abs(cmd_vz_) < 1e-6
                         ? std::numeric_limits<double>::infinity()
                         : std::abs(static_cast<double>(cmd_vx_) / cmd_vz_)));
            } else if (motion_state_ == MotionState::ACTIVE_02) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "[DRIVE] CRAB02 | cmd(%.3f, %.3f) dir=%.1f° |v|=%.4f "
                    "fb(%.3f,%.3f) wheels_ok=%d steer=%.1f/%.1f/%.1f/%.1f°",
                    cmd_vx_, cmd_vy_,
                    manda_policy::crabDirection(cmd_vx_, cmd_vy_) * 180.0 / M_PI,
                    manda_policy::combinedSpeed(cmd_vx_, cmd_vy_),
                    state_.motion_vx, state_.motion_vy,
                    static_cast<int>(crab_wheels_verified_),
                    state_.steer_angle[0], state_.steer_angle[1],
                    state_.steer_angle[2], state_.steer_angle[3]);
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(loop_ms_));
    }
}

// ============================================================
// CAN 接收线程 & 反馈解析
// ============================================================
void MandaCanBridge::canReceiveLoop() {
    struct can_frame frame;
    last_time_ = this->now();
    last_joint_time_ = this->now();

    while (rclcpp::ok() && receive_running_) {
        int nbytes = read(can_socket_, &frame, sizeof(struct can_frame));
        if (nbytes <= 0) {
            if (!receive_running_ || !rclcpp::ok()) {
                break;
            }
            if (errno == EBADF || errno == EINVAL) {
                // socket 已被外部关闭 (正常析构会先置 receive_running_=false),
                // 这里直接退出, 避免在未知状态下重建
                break;
            }
            // manda V2.21: 超时 (EAGAIN) 或设备掉线 (ENETDOWN/ENODEV) 都巡检一次;
            // 内部 1s 节流, 正常时只做一次 if_nametoindex + IFF_UP 判断。
            tryRecoverCanLink();
            continue;
        }

    // ★ 2026-12-01：任意 CAN 帧到达都刷新接收心跳 ★
    //   （0x100/0x101/0x102/0x103/0x104 任一即可：底盘待机时也在持续广播）
    {
        const int64_t now_ms = steadyNowMs();
        const int64_t prev = last_rx_frame_ms_.exchange(now_ms);
        if (prev > 0 &&
            (now_ms - prev) > static_cast<int64_t>(can_rx_timeout_ms_)) {
            RCLCPP_WARN(this->get_logger(),
                "[CAN-RX] 已恢复：断开 %.0f ms 后重新收到底盘反馈（0x%03X）",
                static_cast<double>(now_ms - prev),
                static_cast<unsigned>(frame.can_id));
        }
        // ★ 2026-12-01：解除 bit7 故障位（只在确实置过时清并更新说明）
        if (fault_flags_.load() & kFaultCanRxStale) {
            fault_flags_.fetch_and(~kFaultCanRxStale);
            setReason("CAN RX 已恢复，等待底盘反馈重新建立里程计");
        }
    }

    switch (frame.can_id) {
        // 0x100: 系统状态 + 硬件急停检测
        case 0x100:
            if (frame.can_dlc >= 8) {
                    state_.battery_alarm   = frame.data[0];
                    state_.control_mode    = frame.data[1];
                    state_.peripheral_bits = frame.data[2];
                    state_.battery_soc     = frame.data[3];

                    // ============================================================
                    // manda V2.08 控制权管理 (协议 V1.24)
                    // 0x100 Byte[1]: 0x00=待机 / 0x01=遥控器控制 / 0x02=指令控制(CAN)
                    // ------------------------------------------------------------
                    // 注意: 0x100 Byte[1] 与 0x104 Byte[6] 都可能出现 0x02,
                    //       但含义完全不同 (控制权 vs 斜移运动模式), 不可混用。
                    //
                    // 锁存语义 (只告警 + 停止发送, 不抢回控制权):
                    //   检测到 Byte[1]!=0x02 → REMOTE_OVERRIDE, 完全静默;
                    //   交还 (回 0x02) 后不恢复旧速度, 而是回 PREPARE_01 走完整时序。
                    // 不做"周期重发 401 抢回": 人工接管是安全行为, 软件不应与操作者
                    //   争权; 且会破坏 250ms 静默窗口; 0x401 属运动模式切换而非控制权,
                    //   未必有效。
                    // ============================================================
                    const uint8_t ctrl = frame.data[1];

                    // 首次收到 0x100 → 记录控制权并放行发送门控
                    const bool first_time = !control_mode_known_.load();
                    control_mode_.store(ctrl);
                    control_mode_known_.store(true);

                    if (first_time) {
                        RCLCPP_INFO(this->get_logger(),
                            "[SAFETY] 已确认控制权 (0x100 Byte[1]=0x%02X): %s",
                            ctrl, ctrl == 0x02 ? "指令控制(CAN)" :
                                  ctrl == 0x01 ? "遥控器控制(人工接管)" : "待机");
                    }

                    if (ctrl != last_control_mode_) {
                        last_control_mode_ = ctrl;
                        if (ctrl != 0x02) {
                            // ---- 人工接管 / 待机: 停止所有输出 ----
                            // 此处不再尝试"补发停车帧": control_mode_ 已在上方更新为
                            // 非 0x02, allowMotionTx() 会立即拒绝任何运动帧 (包括零速),
                            // 补发必然失败。
                            //
                            // 语义: 人工接管后车辆由遥控器负责, 软件只负责"把本地状态
                            // 清干净并彻底闭嘴", 不再争抢。若接管瞬间恰在自旋, 底盘
                            // 固件自身有速度 1 秒有效期, 遥控器接管后即可即时覆盖。
                            remote_override_.store(true);
                            {
                                std::lock_guard<std::mutex> ov_lock(velocity_mutex_);
                                target_vx_ = 0.0f;
                                target_vz_ = 0.0f;
                                cmd_vx_ = 0.0f;
                                cmd_vz_ = 0.0f;
                                enterState(MotionState::REMOTE_OVERRIDE);
                            }
                            // 作废旧 cmd_vel 心跳, 避免交还后立即触发 watchdog 误判
                            last_cmd_time_ms_.store(0);
                            RCLCPP_WARN(this->get_logger(),
                                "[SAFETY] 人工接管 (0x100 Byte[1]=0x%02X) -> REMOTE_OVERRIDE: "
                                "已清空本地目标速度并停止所有运动帧输出, 车辆交由遥控器控制 "
                                "(不抢回控制权, 不补发停车帧)", ctrl);
                        } else {
                            // ---- 控制权交还给 CAN ----
                            if (remote_override_.load()) {
                                remote_override_.store(false);
                                {
                                    std::lock_guard<std::mutex> ov_lock(velocity_mutex_);
                                    // 丢弃旧 cmd_vel, 重新走完整时序: 静默 250ms → 0x401#01
                                    target_vx_ = 0.0f;
                                    target_vz_ = 0.0f;
                                    cmd_vx_ = 0.0f;
                                    cmd_vz_ = 0.0f;
                                    resync_retry_count_ = 0;
                                    mode_mismatch_streak_ = 0;   // 复位连续异常计数
                                    enterState(MotionState::PREPARE_01);
                                    // 静默基准重置, 使 PREPARE_01 先等满静默期再发 401
                                    mode_cmd_sent_ts_ = std::chrono::steady_clock::now();
                                }
                                last_cmd_time_ms_.store(steadyNowMs());
                                RCLCPP_WARN(this->get_logger(),
                                    "[SAFETY] 控制权已交还 CAN (0x100 Byte[1]=0x02) -> "
                                    "重新初始化到 0x01 完整时序, 只接受此后新的 cmd_vel");
                            }
                        }
                    }

                    hw_estop_active_ = (state_.peripheral_bits & 0x01) != 0;
                    if (hw_estop_active_) {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                            "HARDWARE ESTOP ACTIVE (0x100 data[2]=0x%02x)! Motors locked.", state_.peripheral_bits);
                    }

                    int16_t voltage_10mv = (static_cast<int16_t>(frame.data[4]) << 8) | frame.data[5];
                    int16_t current_10ma = (static_cast<int16_t>(frame.data[6]) << 8) | frame.data[7];
                    state_.battery_voltage_10mv = voltage_10mv;
                    state_.battery_current_10ma = current_10ma;

                    auto battery = sensor_msgs::msg::BatteryState();
                    battery.header.stamp = this->now();
                    battery.voltage = voltage_10mv * 0.01f;
                    battery.current = current_10ma * 0.01f;
                    battery.percentage = state_.battery_soc / 100.0f;
                    battery.power_supply_status = (state_.battery_alarm & 0x01)
                        ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING
                        : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
                    battery.power_supply_health = (state_.battery_alarm & 0x02)
                        ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_DEAD
                        : sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
                    battery.present = true;
                    battery_pub_->publish(battery);

                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "Battery: %.1fV %.1fA SOC=%d%% mode=%d estop=%d",
                        voltage_10mv * 0.01, current_10ma * 0.01,
                        state_.battery_soc, state_.control_mode,
                        // atomic_bool 不能直接传给 printf 变参 (无隐式转换, UB), 需显式取 int
                        static_cast<int>(hw_estop_active_.load()));
                }
                break;

            // 0x101: 四轮速度反馈 → joint_states
            case 0x101:
                if (frame.can_dlc >= 8) {
                    for (int i = 0; i < 4; i++)
                        state_.wheel_speed[i] = canBytesToSpeed(frame.data[i*2], frame.data[i*2+1]);
                    // 2026-10-26: 记录真实到达时刻，供停车确认判新鲜度
                    last_101_ms_.store(steadyNowMs());
                    publishJointStates();
                }
                break;

            // 0x102: 四轮转向角度反馈 → joint_states
            case 0x102:
                if (frame.can_dlc >= 8) {
                    for (int i = 0; i < 4; i++)
                        state_.steer_angle[i] = canBytesToAngle(frame.data[i*2], frame.data[i*2+1]);
                    publishJointStates();
                }
                break;

            // 0x103: 故障状态 → 安全急停
            case 0x103:
                if (frame.can_dlc >= 5) {
                    state_.system_fault         = frame.data[0];
                    state_.drv_fault_walk_bits  = frame.data[1];
                    state_.drv_fault_steer_bits = frame.data[2];
                    state_.drv_comm_lost_walk   = frame.data[3];
                    state_.drv_comm_lost_steer  = frame.data[4];

                    bool has_fault = (state_.system_fault != 0 ||
                                      state_.drv_fault_walk_bits != 0 ||
                                      state_.drv_fault_steer_bits != 0 ||
                                      state_.drv_comm_lost_walk != 0 ||
                                      state_.drv_comm_lost_steer != 0);

                    if (has_fault && !is_estopped_) {
                        is_estopped_ = true;
                        RCLCPP_ERROR(this->get_logger(),
                            "FAULT! sys=0x%02x walk=0x%02x steer=0x%02x lost_w=%d lost_s=%d",
                            state_.system_fault, state_.drv_fault_walk_bits,
                            state_.drv_fault_steer_bits, state_.drv_comm_lost_walk,
                            state_.drv_comm_lost_steer);
                        // manda V2.08: 此处不再直接发 403/404。
                        // 若当前处于 0x04 自旋或 250ms 静默窗口内, 发 403/404 会用错帧型
                        // 并破坏协议静默, 反而导致模式切换失败。
                        // 只置急停标志 + 清空目标速度, 由 velocityLoop() 按当前模式
                        // 选择正确的停车帧 (0x04/0x01 用 402 / 0x08 用 403+404 / 静默窗口内不发)。
                        {
                            std::lock_guard<std::mutex> estop_lock(velocity_mutex_);
                            target_vx_ = 0.0f;
                            target_vz_ = 0.0f;
                            cmd_vx_ = 0.0f;
                            cmd_vz_ = 0.0f;
                        }
                    } else if (!has_fault && is_estopped_) {
                        is_estopped_ = false;
                        RCLCPP_INFO(this->get_logger(), "FAULT CLEARED");
                    }
                }
                break;

            // 0x104: 运动反馈 → 里程计推算
            case 0x104: {
                // 先取出底盘上报的运动模式, 因为 vz 的标度系数是按模式选择的
                const uint8_t fb_mode = frame.data[6];

                float vx = canBytesToSpeed(frame.data[0], frame.data[1]);
                float vy = canBytesToSpeed(frame.data[2], frame.data[3]);
                // manda V2.08: vz 标度按底盘实际运动模式分别标定。
                // 旧的单一 vz_scale=1.84 来自 0x08 逐轮控制, 换成 0x01 官方
                // 运动学后不能沿用 —— 0x01/0x04 初始取 1.0, 待重新标定。
                float vz = canBytesToSpeed(frame.data[4], frame.data[5]) *
                           static_cast<float>(vzScaleForMode(fb_mode));
                state_.motion_vx = vx;
                state_.motion_vy = vy;
                state_.motion_vz = vz;
                state_.current_mode = fb_mode;
                state_.mode_switch_state = frame.data[7];
                // 2026-10-26: 真实 0x104 帧到达时刻 + 递增序号。
                //   严禁用"话题重发时间"代替：缓存重发会让消费者误以为
                //   反馈是新的，从而在底盘已失效时仍判定"模式已确认/已停稳"。
                last_104_ms_.store(steadyNowMs());
                fb_seq_.fetch_add(1);

                // 将 0x104 的模式/切换完成标志喂给运动状态机,
                // 用于确认 0x01 ↔ 0x04 切换是否真正完成, 并检测模式异常
                {
                    std::lock_guard<std::mutex> fb_lock(velocity_mutex_);
                    onModeFeedback(fb_mode, frame.data[7]);
                }

                rclcpp::Time current_time = this->now();
                double dt = (current_time - last_time_).seconds();
                if (dt <= 0.0) dt = 0.01;

                // ============================================================
                // ★ 2026-11-24：里程计积分的 dt 必须设上限 ★
                // ------------------------------------------------------------
                // 【缺陷】原实现对 dt 只挡了 <=0，没有上限。本车 6 核机器在
                //   导航全栈 + 手柄接管时 load average 实测 7.7~8.2，
                //   canReceiveLoop 可能被调度延迟；一次 1 s 的停顿就会让
                //   积分用"最新一帧的速度 × 整整 1 s"：
                //     0.2 m/s × 1 s = 0.2 m 位置跳变
                //     0.4 rad/s × 1 s = 0.4 rad ≈ 23° 航向跳变
                //   而这两者恰好是手柄快速移动时"定位突然偏移"的量级。
                // 【修法】超过 odom_max_dt 的间隔按 odom_max_dt 计。
                //   宁可少积一点（odom 略滞后，AMCL 会修正），
                //   也不能把一帧速度外推到整段停顿上去造成跳变。
                // 【取值】0.20 s = 正常 0x104 周期的 10 倍余量（实测反馈
                //   约 20~50 ms 一帧），只拦真正的停顿，不影响正常行驶。
                //   如需完全保持旧行为，把参数 odom_max_dt 设为 0 即可。
                if (odom_max_dt_ > 0.0 && dt > odom_max_dt_) {
                    dt_clamped_count_++;
                    if (dt_clamped_count_ % 20 == 1) {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(),
                            5000,
                            "[ODOM] 0x104 间隔 %.3f s 超过上限 %.3f s，"
                            "本次按上限积分（累计 %lu 次）。"
                            "排查 CPU 占用或 CAN 接收阻塞",
                            dt, odom_max_dt_,
                            static_cast<unsigned long>(dt_clamped_count_));
                    }
                    dt = odom_max_dt_;
                }

                double delta_x = (vx * std::cos(th_) - vy * std::sin(th_)) * dt;
                double delta_y = (vx * std::sin(th_) + vy * std::cos(th_)) * dt;
                double delta_th = vz * dt;

                x_ += delta_x;
                y_ += delta_y;
                th_ += delta_th;
                // manda 修复: 规范化 Yaw 到 [-π, π], 防止长时间运行精度下降
                th_ = std::remainder(th_, 2.0 * M_PI);
                last_time_ = current_time;

                auto odom = nav_msgs::msg::Odometry();
                odom.header.stamp = current_time;
                odom.header.frame_id = odom_frame_id_;
                odom.child_frame_id = base_frame_id_;
                odom.pose.pose.position.x = x_;
                odom.pose.pose.position.y = y_;
                odom.pose.pose.position.z = 0.0;
                tf2::Quaternion q;
                q.setRPY(0, 0, th_);
                odom.pose.pose.orientation.x = q.x();
                odom.pose.pose.orientation.y = q.y();
                odom.pose.pose.orientation.z = q.z();
                odom.pose.pose.orientation.w = q.w();
                odom.twist.twist.linear.x = vx;
                odom.twist.twist.linear.y = vy;
                odom.twist.twist.angular.z = vz;

                // ---- manda 修复: 填充 twist 协方差 ----
                // 底盘 0x104 反馈的 vx/vy/vz 有噪声/量化误差, 若协方差全 0,
                // robot_localization EKF 会把这些测量当"绝对准确"融合,
                // 导致对噪声极度敏感 → 航向/位置震荡 → 雷达点云乱窜。
                // 设置合理的协方差 (单位: m^2/s^2 与 rad^2/s^2), 让 EKF 平衡信任度。
                // 6x6 对角线: [vx, vy, vz, vroll, vpitch, vyaw]
                //
                // ★ 2026-10-26 修正（原注释说"vy 已在 EKF 中关闭融合"是错的）★
                //   ekf.yaml 的 odom0_config 第 8 项 (零基索引 7) = true，
                //   即 EKF **确实融合** /odom_wheel 的 y_vel。因此：
                //     · 0x01 阿克曼：Vy 应为 0，反馈噪声大 → 1e-1（保持原值）
                //     · 0x02 斜移/横移：Vy 是真实测量 → 1e-2，否则 EKF 会把
                //       真实横移当噪声压掉，表现为"车横着走了、定位跟不上"
                //   不能把 vy 协方差设成无穷大来"关掉"它：那等于放弃横移定位。
                const bool crab_now =
                    (state_.current_mode == manda_mode::CRAB) ||
                    (motion_state_ == MotionState::ACTIVE_02);
                const double vy_var = crab_now ? 1.0e-2 : 1.0e-1;
                const double odom_twist_cov[36] = {
                    1.0e-2, 0, 0, 0, 0, 0,
                    0, vy_var, 0, 0, 0, 0,
                    0, 0, 1.0e-6, 0, 0, 0,
                    0, 0, 0, 1.0e-6, 0, 0,
                    0, 0, 0, 0, 1.0e-6, 0,
                    0, 0, 0, 0, 0, 5.0e-3
                };
                std::copy(std::begin(odom_twist_cov), std::end(odom_twist_cov),
                          odom.twist.covariance.begin());

                odom_pub_->publish(odom);
                break;
            }

            default:
                break;
        }
    }
}

// ============================================================
// 发布 joint_states (0x101 轮速 + 0x102 转角 → 累计位置)
// ============================================================
void MandaCanBridge::publishJointStates() {
    auto js = sensor_msgs::msg::JointState();
    js.header.stamp = this->now();

    rclcpp::Time now = this->now();
    double dt = (now - last_joint_time_).seconds();
    if (dt <= 0.0) dt = 0.02;
    last_joint_time_ = now;

    // 关节名必须与 manda.urdf 中的关节名完全一致, 否则 robot_state_publisher
    // 无法匹配, rviz 中车轮/转向臂不显示, 模型会"变白块"。
    js.name = {
        "front_left_wheel_rotor_joint", "rear_left_wheel_rotor_joint",
        "front_right_wheel_rotor_joint", "rear_right_wheel_rotor_joint",
        "front_left_wheel_steer_joint", "rear_left_wheel_steer_joint",
        "front_right_wheel_steer_joint", "rear_right_wheel_steer_joint"
    };
    js.position.resize(8);
    js.velocity.resize(8);

    for (int i = 0; i < 4; i++) {
        const double wheel_angular_speed = state_.wheel_speed[i] / wheel_radius_;
        wheel_pos_[i] += wheel_angular_speed * dt;
        js.position[i] = wheel_pos_[i];
        js.velocity[i] = wheel_angular_speed;
        steer_pos_[i] = state_.steer_angle[i] * M_PI / 180.0;
        js.position[4 + i] = steer_pos_[i];
        js.velocity[4 + i] = 0.0;
    }
    joint_state_pub_->publish(js);
}

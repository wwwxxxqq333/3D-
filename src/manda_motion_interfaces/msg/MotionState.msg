# 底盘运动状态（只读广播）
#
# 设计原则（见《四驱四转向投喂机器人：三模式导航实施方案》第 6 节）：
#   * 只报告【真实 CAN 反馈】派生的状态，不把缓存话题重发伪装成新反馈；
#   * fb_seq / fb_age_sec 让消费者能判断"这条状态是不是新鲜的"；
#   * 旧话题 /chassis/motion_mode (Int32MultiArray) 保持 4 字段不变，
#     本消息是它的可扩展替代，不改变旧字段含义。

std_msgs/Header header

# ---- 模式字（与 CAN 协议 0x401 / 0x104 完全一致） ----
uint8 MODE_UNKNOWN   = 0
uint8 MODE_ACKERMANN = 1   # 0x01 前后轮反向转向阿克曼
uint8 MODE_CRAB      = 2   # 0x02 四轮同向斜移 / 横移
uint8 MODE_SPIN      = 4   # 0x04 原地旋转
uint8 MODE_INDIVIDUAL= 8   # 0x08 逐轮（本车不使用）
uint8 MODE_PARK      = 16  # 0x10 驻车

# ---- 状态机阶段（与 manda_can_bridge 的 MotionState 一一对应） ----
uint8 STAGE_WAIT_CONTROL      = 0
uint8 STAGE_PREPARE_01        = 1
uint8 STAGE_WAIT_01           = 2
uint8 STAGE_ACTIVE_01         = 3
uint8 STAGE_PREPARE_04        = 4
uint8 STAGE_WAIT_04           = 5
uint8 STAGE_ACTIVE_04         = 6
uint8 STAGE_PREPARE_RETURN_01 = 7
uint8 STAGE_WAIT_RETURN_01    = 8
uint8 STAGE_REMOTE_OVERRIDE   = 9
uint8 STAGE_MODE_ERROR        = 10
uint8 STAGE_PREPARE_02        = 11
uint8 STAGE_WAIT_02           = 12
uint8 STAGE_ACTIVE_02         = 13
uint8 STAGE_PREPARE_RETURN_FROM_02 = 14
uint8 STAGE_WAIT_RETURN_FROM_02    = 15

# ---- 运动执行权（唯一运动执行者） ----
uint8 OWNER_NONE = 0
uint8 OWNER_NAV2 = 1
uint8 OWNER_CRAB = 2
uint8 OWNER_MANUAL = 3
# 2026-10-29：0x04 原地旋转有独立速度入口（/cmd_vel_spin），
# 因此需要一个与 CRAB 区分开的持有者类型：
#   · CRAB 只能写 /cmd_vel_crab；
#   · SPIN 只能写 /cmd_vel_spin；
#   · 两者都不能写 /cmd_vel，Nav2 也不能写它们的话题。
uint8 OWNER_SPIN = 4

# 底盘实际运动模式（0x104 Byte[6]）
uint8 actual_mode
# 状态机期望模式（最近一次 0x401 目标 / 本次会话请求）
uint8 requested_mode
# 状态机阶段码
uint8 stage
# 0x104 Byte[7]：true = 切换中，false = 切换完成
bool switch_in_progress
# 期望模式是否已确认并处于 ACTIVE（可直接下发速度）
bool mode_ready
# estop（0x100 硬件急停 或 0x103 故障）
bool estop
# 遥控/人工接管中（软件已完全停止发送运动帧）
bool remote_override

# 当前唯一运动执行者
uint8 owner
uint32 owner_token
# 0x100 Byte[1]：0 待机 / 1 遥控 / 2 指令控制
uint8 control_mode

# ---- 反馈新鲜度 ----
# fb_seq 每收到一帧 0x104 递增；fb_age_sec 是本条状态相对该帧的年龄
uint32 fb_seq
float32 fb_age_sec
uint32 mode_switch_silence_ms

# ---- 实际反馈（0x104 车体坐标） ----
float32 vx
float32 vy
float32 vz

# ---- 0x101 四轮线速度 (m/s, FL/RL/FR/RR) ----
float32[4] wheel_speed
# ---- 0x102 四轮实际转角 (deg, FL/RL/FR/RR) ----
float32[4] steer_angle
# 0x02 下四轮是否已转到本次平移方向（依据 0x102 判定）
bool wheel_angle_verified
# 本次 0x02 请求是否允许在"轮角未验证"下起步（现场标定后才可为 true）
bool crab_start_verified

# 故障位：bit0 系统故障 / bit1 行走故障 / bit2 转向故障 /
#         bit3 行走通信丢失 / bit4 转向通信丢失 / bit5 模式超时 / bit6 停车超时
#         bit7 CAN 接收断流（TX 正常但底盘一帧不回；桥会主动零速并
#              发布"位姿冻结"的零速里程计，避免 EKF 按最后速度外推）
uint8 fault_flags

# 人类可读说明（最近一次拒绝/异常原因，空串表示正常）
string reason

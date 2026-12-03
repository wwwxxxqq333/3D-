export ROS_DOMAIN_ID=42

# ① 建图（Airy 3D 雷达 -> robot_base）
ros2 run manda_bringup manda map start
#   2D: slam_toolbox，/scan = /rslidar_points 切片（frame=laser_link）
#       切片带 z ∈ [-0.10, +0.90] m，距离下限 0.30 m（滤雷达安装件自回波）

#   等价入口：ros2 launch wheeltec_nav2 slam_mapping.launch.py
#   ★ 要开着车走一圈才有图；原地不动只能扫到身边一小块

# ② 存图（覆盖 WHEELTEC.*，同时备份到 runtime/maps/）
ros2 launch wheeltec_nav2 save_map.launch.py

# ③ 关闭建图，自动恢复后台定位（建议先在 ① 的终端 Ctrl+C）
ros2 run manda_bringup manda map stop
#   结束时会打印实际加载的地图，并校验与 manda.env 配置是否一致

# ④ 初始化坐标（换图后必做；同一张图 + 车没动过可跳过）
#   x/y/yaw 是 map -> base_footprint 位姿，yaw 单位弧度（0 = 地图 +x 方向）。
#   不能把地图 YAML 的 origin 当成建图起点，也不能默认建图起点就是 (0,0,0)；
ros2 launch manda_bringup reset_origin.launch.py x:=0.0 y:=0.0 yaw:=0.0
#   只有地图元数据明确记录了起始位姿时，才可用 from_map_start:=true。
#   否则填经实测/定位匹配确认的 map 坐标，例如：
# ros2 launch manda_bringup reset_origin.launch.py x:=<map_x> y:=<map_y> yaw:=<map_yaw>
#   若小车在已知位置但导航准入提示扫描与地图不匹配，先查当前位姿与地图拟合，
#   不要反复重置为零或降低准入阈值。
#   不给任何参数时：有可信位姿记忆就跳过，否则拒绝并列出可选做法
#
#   ★ 定位准入判据（2026-12-02 起：固定百分比不再是唯一强制条件）
#     ros2 launch manda_bringup reset_origin.launch.py x:=0.0 y:=0.0 yaw:=0.0
#     python3 tools/validate_pose_admission.py            # 离线回归判据本身
#
#     ● 逐帧硬门（不可绕过）：map 一致 / TF 在该帧时刻可达 / 扫描新鲜 /
#       有效射线 >= 30 / 与地图确有重叠（占据格射线 >= 12）/ 车体 4 角不在墙内
#     ● 多帧稳定性：静止采样 5 帧，位姿漂移 <= 0.10 m 且 <= 6°
#     ● 明显错误（任一即拒）：多帧中位残差 > 0.10 m，或贴合率 < 40%
#     ● 诊断指标（需 2 项同时不达标才拒）：
#         中位残差 > 0.06 m ｜ 贴合率(<=0.10m) < 80% ｜ 已知占据占比 < 50%
#       ⇒ 地图稀疏导致"占据占比偏低"、或偶发贴合率 78% 之类，不再一刀切拒绝
#     ● AMCL 静止更新：采样窗口内位姿完全不变时，自动请求一次
#       /request_nomotion_update 后补采一帧核对（保留正常运动更新机制）
#
#     同一套判定用于：导航准入 A 阶段（manda_3d_gate.check_prelaunch）、
#     motion_guard 的位姿质量段（tools/localization_watchdog.py）。
#     判定函数是纯函数（summarize_pose_frames / decide_pose_admission），
#     可用录制数据离线复算：
#       python3 tools/validate_pose_admission.py --record /tmp/case.json
#       python3 tools/validate_pose_admission.py --replay /tmp/case.json

# ⑤ 启动导航（Ctrl+C 只停导航，后台定位继续跑）
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py
#   等价：ros2 run manda_bringup manda nav start
#   传感器/定位断流时 motion_guard 会取消全部目标，并经
#   lifecycle_manager_navigation 整体关闭导航栈；故障消失后不会自动恢复，
#   必须现场确认后重新执行本命令（定位服务仍在后台运行）
#
#   ★ 2026-12-01 起：motion_guard 的失败原因可读，不再白等 90 秒
#     ros2 topic echo --qos-durability transient_local /motion_guard/status
#       → "OK"                 = 已武装，可发目标
#       → "FAIL: 底盘 CAN 接收" = 底盘一帧不回（查 PCAN/USB、底盘供电）
#     航点器等待期间会实时打印 "仍在等待: <未满足项>"；
#     遇到上面这类**硬故障会立即失败并带出原因**（参数
#     motion_guard_hard_fault_abort_sec，默认 0 = 不额外等待）。
#
#   ★ 启动/航点耗时定位（2026-12-01 新增）
#     启动阶段一个循环并发检查 4 项：导航服务器 / 导航栈 active /
#     运动保护 / 定位，总预算取各项最大值（不是相加），
#     每 5 秒打印 "[启动门 x/90 秒] 仍在等待: ..."。
#     每个航点结束打印一行：
#       [TIMING] 航点 1/4 (position_1) near=.. plan=.. goal_sent=..
#                goal_accept=.. first_cmd=.. first_motion=.. total=..
#     单位毫秒，相对该航点开始时刻 —— 哪一段慢，一眼就能看出来。
#
#   阿克曼跟丢后的自动恢复（2026-11-30 起）：
#     ① 起步对正（每个目标只做一次）：目标方位与车头差 > 60° 才转，
#        转过 10° 内交回阿克曼；扫掠或"旋转后能否规划"任一不通过就不转
#     ② 健康门通过 → 清两层代价图 → 等 2 s
#        → 恢复旋转：按 30° 步长（上限 150°）从最小角度试起，
#          每个角度先做旋转扫掠碰撞检查，再用 ComputePathToPose(start=假设位姿)
#          预验旋转后能否规划出阿克曼路径；两个都过才真正下发 wz
#        → 再清图 → 有限次重规划（外层最多 2 轮恢复）
#     ③ 终点核验：先等底盘停稳（/odom_wheel 连续 10 帧 |v|≤0.01、|wz|≤0.02，
#        且静稳 ≥0.8 s），再同时检查 XY ≤ 5 cm 且 yaw ≤ 3°；
#        只有"位置已达标、仅朝向超差"才原地纠偏一次，位置超差直接判失败
#     找不到安全角度 ⇒ 车不动、本任务结束，绝不盲转。
#     所有旋转都走同一条链：健康门 + 代价图新鲜 → 申请 OWNER_SPIN →
#     确认 actual_mode=0x04 → 只写 /cmd_vel_spin → 零速收尾 → 释放执行权。
#     执行权拿不到就判失败，**不会**降级去写 /cmd_vel（避免与 Nav2 混发）。
#     旋转超时按角度算：|Δ|/ω + 8 s，夹在 [6 s, 60 s]，2.5 s 无进展保护保留。
#   日志关键字：`[ROTATE:start]` / `[ROTATE:recovery]` / `[ROTATE:verify]`
#
#   起步/路径朝向对正：RotationShim 的 angular_dist_threshold=60°、
#   angular_disengage_threshold=10°（航向差 > 60° 才原地转，转到 10° 内交回阿克曼）
#   ⚠ 已知边界：RotationShim 自带的旋转碰撞预检只覆盖"从当前角差转回 60°"这一段；
#     角差 < 60° 时该预检直接跳过（Humble 1.1.6/1.1.20 同为
#     |δyaw| - angular_dist_threshold 的差值驱动）。所以本工程在
#     起步与终点都用 manda_collision_check 做完整扫掠，不依赖 Shim 的预检。

# ⑥ 采航点（先对齐域；新路线用 append_mode:=false 清空旧点）
export ROS_DOMAIN_ID=42
ros2 launch waypoint_action_publisher waypoint_recorder.launch.py
#   采点二选一，效果完全一样：
#     a) 在 recorder 终端按 r + 回车
#     b) 另开终端： ros2 service call /save_position std_srvs/srv/Trigger
#   清空旧点二选一：
#     a) 在 recorder 终端按 c + 回车
#     b) 启动时加 append_mode:=false（自动清空后重采，无需交互）
#   写入 src/waypoint_action_publisher/waypoints/current_position.json

# ⑦ 跑航点
ros2 launch waypoint_action_publisher waypoint_navigator.launch.py

# ⑧ RViz2 在你自己的电脑上跑（不要在机器人上），先对齐域，否则一片空白
#   export ROS_DOMAIN_ID=42
#
# ---- 方式 A：用现成配置（推荐，已调好 QoS 和视角）----
#   scp sunrise@192.168.1.102:/nvme/sunrise/manda_cpy/src/manda_bringup/rviz/manda_mapping.rviz ~/
#   scp sunrise@192.168.1.102:/nvme/sunrise/manda_cpy/src/manda_bringup/rviz/manda_nav.rviz ~/
#   rviz2 -d ~/manda_mapping.rviz     # ① 建图时看（Fixed Frame=odom_combined）
#   rviz2 -d ~/manda_nav.rviz         # ⑤ 导航时看（Fixed Frame=map）
#
# ---- 方式 B：RViz 里手工加显示项 ----
#   先设 Global Options -> Fixed Frame：建图期 odom_combined，导航期 map
#   （建图期填 map 会报错：AMCL 已停，map 还没人发）
#
#   Display       Topic                 必须改的 QoS / 参数
#   RobotModel    /robot_description    Durability = Transient Local
#   Map           /map                  Durability = Transient Local, Reliability = Reliable
#   LaserScan     /scan                 Reliability = Reliable, Size 0.03
#   PointCloud2   /rslidar_points       Reliability = Best Effort（费 Wi-Fi，默认关）
#   TF            -                      -
#
#   导航期再加：Global/Local Costmap（/global_costmap/costmap、
#   /local_costmap/costmap，Durability=Transient Local）、/plan、/amcl_pose；
#   工具条 2D Goal Pose 发目标，2D Pose Estimate 重新定位
#
#   机器人本机有屏幕时可直接 launch（自动对齐 manda.env 的域）：
#     ros2 launch manda_bringup view_mapping.launch.py
#     ros2 launch manda_bringup view_navigation.launch.py
#
# ---- 3D 建图视图：Fixed Frame = camera_init ----
#   scp sunrise@192.168.1.102:/nvme/sunrise/manda_cpy/tools/rviz_remote/lio_mapping.rviz ~/
#   rviz2 -d ~/lio_mapping.rviz
#   PointCloud2 /cloud_registered（Best Effort，Decay 30s，Size 3）+ Odometry /Odometry
#   camera_init 与 odom_combined 是两棵独立 TF 树 => 3D 视图里 RobotModel/LaserScan 永远不可见
#   /Laser_map 单条约 270 MB，跨 Wi-Fi 不要开
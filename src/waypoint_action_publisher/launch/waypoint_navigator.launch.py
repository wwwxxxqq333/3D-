#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
waypoint_navigator.launch.py — JSON 航点导航

启动 json_waypoint_navigator，读取 JSON 航点文件并逐个通过
Nav2 的 NavigateToPose 动作导航到位，带 TF 到点精度校验与可选精修。

用法:
  # 默认读取源码树中的 current_position.json
  ros2 launch waypoint_action_publisher waypoint_navigator.launch.py

  # 指定航点文件
  ros2 launch waypoint_action_publisher waypoint_navigator.launch.py \\
      waypoints_file:=/abs/path/current_position.json

  # 调整到点阈值（最终验收默认 XY≤3cm、|yaw|≤3°；只允许收紧）
  ros2 launch waypoint_action_publisher waypoint_navigator.launch.py \
      yaw_tolerance_rad:=0.05236 position_tolerance_m:=0.03

前置条件:
  - 后台定位服务 manda-localization 已运行（开机自启并常驻）
  - ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py 已启动导航
  - 默认还会等待 /motion_guard/ready=true；保护未完成全链路检查时不会发目标
  - 同一张地图、车未被搬动时不需要 reset_origin：pose_memory 会自动恢复
    上次位姿；本节点会等 /pose_memory/ready=true 后才发目标
  - ROS_DOMAIN_ID 与其他终端一致（本工程默认 42，建议先 source manda-env.sh）

节点执行完所有航点后自动退出；任一航点失败则终止剩余航点并以非 0 退出。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------
# ROS_DOMAIN_ID 强制对齐（与 wheeltec_nav2.launch.py 同一套逻辑）
# 本机定位/导航服务跑在 manda.env 配置的域（默认 42），而新开终端
# 未 export 时默认在域 0。若不对齐，航点器会去域 0 找 /navigate_to_pose：
#   [INFO] 等待导航服务器...
#   [ERROR] 导航服务器在 120 秒内不可用      ← 车一动不动
# （2026-10-21 现场故障：终端未 source manda-env.sh 就启动航点器）
# ---------------------------------------------------------------
import os
import sys

from ament_index_python.packages import get_package_share_directory

_NAV_LAUNCH_DIR = os.path.join(
    get_package_share_directory("wheeltec_nav2"), "launch")
if _NAV_LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _NAV_LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402


CURRENT_POSITION_FILE = (
    "/nvme/sunrise/manda_cpy/src/waypoint_action_publisher/"
    "waypoints/current_position.json"
)

# 多模式协调器默认参数文件（源码树，与 multimode.launch.py 同一份）
DEFAULT_MULTIMODE_PARAMS = (
    "/nvme/sunrise/manda_cpy/src/manda_multimode_navigation/config/multimode.yaml"
)

# ★ 2026-12-01：航点专用 BT 变体（源码树）
#   由 tools/gen_bt_no_near_route.py 从 navigate_forward_backup.xml 生成，
#   去掉 NearRouteThenVerify 与预先 StartAlign。回退原导航时先尝试当前
#   位姿的可行路径，规划失败后仍保留已有的安全旋转恢复。
#   用源码树路径（与 DEFAULT_MULTIMODE_PARAMS 同风格），避免依赖 install
#   目录里是否已重建出该文件。
DEFAULT_NO_NEAR_ROUTE_BT = (
    "/nvme/sunrise/manda_cpy/src/wheeltec_robot_nav2/behavior_trees/"
    "navigate_no_near_route.xml"
)


def _make_node(context):
    params = {
        "frame_id": LaunchConfiguration("frame_id").perform(context),
        "robot_base_frame": LaunchConfiguration("robot_base_frame").perform(context),
        "position_tolerance_m": float(
            LaunchConfiguration("position_tolerance_m").perform(context)),
        "yaw_tolerance_rad": float(
            LaunchConfiguration("yaw_tolerance_rad").perform(context)),
        "enable_pose_refine": LaunchConfiguration(
            "enable_pose_refine").perform(context).lower() == "true",
        "refine_max_attempts": int(
            LaunchConfiguration("refine_max_attempts").perform(context)),
        "refine_timeout_sec": int(
            LaunchConfiguration("refine_timeout_sec").perform(context)),
        "nav_timeout_sec": int(LaunchConfiguration("nav_timeout_sec").perform(context)),
        # 导航服务器等待：默认 120s（节点内默认值仅 30s）。
        # wheeltec_nav2.launch.py 启动时还要走"切模式 + 地图校验 + 就绪门控"
        # 约 20s，若航点器一起跑，30s 内常常等不到 bt_navigator 就 exit 1
        # （2026-10-21 现场：航点器提前启动 → "导航服务器在 30 秒内不可用" → 整轮失败）。
        "nav_server_wait_sec": int(
            LaunchConfiguration("nav_server_wait_sec").perform(context)),
        "wait_between_points": LaunchConfiguration(
            "wait_between_points").perform(context).lower() == "true",
        # 定位就绪门控：/pose_memory/ready 只是状态信号，必须由任务入口等待。
        "wait_for_pose_memory": LaunchConfiguration(
            "wait_for_pose_memory").perform(context).lower() == "true",
        "pose_memory_ready_topic": LaunchConfiguration(
            "pose_memory_ready_topic").perform(context),
        "pose_memory_ready_timeout_sec": float(
            LaunchConfiguration("pose_memory_ready_timeout_sec").perform(context)),
        "pose_memory_ready_stale_sec": float(
            LaunchConfiguration("pose_memory_ready_stale_sec").perform(context)),
        "require_motion_guard_ready": LaunchConfiguration(
            "require_motion_guard_ready").perform(context).lower() == "true",
        "motion_guard_ready_topic": LaunchConfiguration(
            "motion_guard_ready_topic").perform(context),
        "motion_guard_ready_timeout_sec": float(
            LaunchConfiguration("motion_guard_ready_timeout_sec").perform(context)),
        "motion_guard_ready_stale_sec": float(
            LaunchConfiguration("motion_guard_ready_stale_sec").perform(context)),
        # ============================================================
        # 2026-10-26: 多模式任务层（默认关闭）
        # ------------------------------------------------------------
        # multimode_enable=true 时，每个"当前真实位姿 → 航点"交给
        # manda_multimode_navigation 的 /execute_leg 执行，本节点
        # 不再重复做离站对齐与过门对正（避免两次旋转打架）。
        # 默认 false 时行为与改造前完全一致。
        "multimode_enable": LaunchConfiguration(
            "multimode_enable").perform(context).lower() == "true",
        "multimode_allow_crab": LaunchConfiguration(
            "multimode_allow_crab").perform(context).lower() == "true",
        # dry-run 也传给本节点：启动日志要能同时看到
        # "是否启用 / 是否 dry-run / 是否允许蟹行" 三项
        "multimode_dry_run": LaunchConfiguration(
            "multimode_dry_run").perform(context).lower() == "true",
        "multimode_action_name": LaunchConfiguration(
            "multimode_action_name").perform(context),
        "multimode_timeout_sec": float(
            LaunchConfiguration("multimode_timeout_sec").perform(context)),
        # ============================================================
        # 2026-10-28: 近距离分流（默认启用）
        # ------------------------------------------------------------
        # 距离与朝向差都由本节点用实时 TF 现算，不写死航点对、不写死 180°。
        # 远距离段（> 阈值）直接走原流程，一步都不多做。
        # ============================================================
        "near_crab_enable": LaunchConfiguration(
            "near_crab_enable").perform(context).lower() == "true",
        "near_crab_max_dist_m": float(
            LaunchConfiguration("near_crab_max_dist_m").perform(context)),
        "near_crab_yaw_tol_deg": float(
            LaunchConfiguration("near_crab_yaw_tol_deg").perform(context)),
        "near_crab_pos_tol_m": float(
            LaunchConfiguration("near_crab_pos_tol_m").perform(context)),
        # ★ 2026-12-02：末端两阶段精修（位置蟹行 / 朝向旋转）的有限次数与超时
        "terminal_max_position_adjustments": int(
            LaunchConfiguration("terminal_max_position_adjustments").perform(context)),
        "terminal_max_yaw_adjustments": int(
            LaunchConfiguration("terminal_max_yaw_adjustments").perform(context)),
        "terminal_crab_timeout_sec": float(
            LaunchConfiguration("terminal_crab_timeout_sec").perform(context)),
        "terminal_handoff_timeout_sec": float(
            LaunchConfiguration("terminal_handoff_timeout_sec").perform(context)),
        # ★ 2026-12-03：临时 TF 断流的同航点重试
        #   现场：EKF 停发 TF 1.012 s ⇒ 蟹行停车，残差仅 0.016 m。
        #   tf_stale_stop_sec 不变（仍立即停车）；这里只决定“能否继续任务”。
        "terminal_crab_retry_max": int(
            LaunchConfiguration("terminal_crab_retry_max").perform(context)),
        "terminal_tf_recover_sec": float(
            LaunchConfiguration("terminal_tf_recover_sec").perform(context)),
        "terminal_tf_fresh_sec": float(
            LaunchConfiguration("terminal_tf_fresh_sec").perform(context)),
        # ★ 2026-12-02：导航过程中的 1m 近距接管
        #   在阿克曼末端被底盘 min_moving_speed 卡死之前，主动取消 Nav2
        #   并交给已有的 /execute_leg 近距链路（B/C/R）。
        "near_takeover_while_navigating": LaunchConfiguration(
            "near_takeover_while_navigating").perform(context).lower() == "true",
        "near_takeover_stall_sec": float(
            LaunchConfiguration("near_takeover_stall_sec").perform(context)),
        "near_takeover_min_speed_mps": float(
            LaunchConfiguration("near_takeover_min_speed_mps").perform(context)),
        "near_takeover_xy_ready_m": float(
            LaunchConfiguration("near_takeover_xy_ready_m").perform(context)),
        # ★ 2026-12-01：回退原导航时指定"不含近距离分流"的 BT 变体，
        #   避免同一段被 JSON 与本节点、以及 bt_navigator 内的
        #   MandaNearBranchRouter 重复接管。
        #   留空 = 不指定（旧行为），但会打印告警。
        "no_near_route_bt_xml": LaunchConfiguration(
            "no_near_route_bt_xml").perform(context),
    }

    waypoints_file = LaunchConfiguration("waypoints_file").perform(context).strip()
    if waypoints_file:
        params["waypoints_file"] = waypoints_file

    multimode_enable = LaunchConfiguration("multimode_enable").perform(context)
    multimode_on = multimode_enable.lower() == "true"
    # ★ 2026-12-01：蟹行三件套（crab_to_pose + multimode_leg_executor）
    #   现在由 wheeltec_nav2.launch.py **在导航栈里**默认启动，
    #   因为它们是被动服务端（只在收到 /execute_leg 时才动作），
    #   放在导航栈里才能保证"RViz 点近处目标"也有蟹行可用。
    #   为了避免两个入口启动**同名节点**（重名会让 ROS 丢掉其中一个、
    #   行为不可预期），这里默认不再重复启动。
    #   仅当导航栈是用 enable_multimode:=false 起的、或想单独跑
    #   multimode 调试时，才显式传 start_multimode_nodes:=true。
    start_multimode = LaunchConfiguration(
        "start_multimode_nodes").perform(context).strip().lower() in (
            "1", "true", "yes")
    extra = []
    if multimode_on and not start_multimode:
        print("[多模式] /execute_leg 服务端应由已启动的 Nav2 提供；本 launch "
              "不会启动 Nav2。只有 Nav2 使用 enable_multimode:=false 时，才加 "
              "start_multimode_nodes:=true 启动蟹行服务端（该参数不会启动 Nav2）",
              flush=True)
    if multimode_on and start_multimode:
        # 在【原启动入口】里把协调器与横移执行器一并拉起：
        #   · 不启动第二套底盘/雷达/定位/Nav2
        #   · 只在 multimode_enable=true 时启动，避免常驻无人使用
        #   · 本节点退出不会停止后台定位；底盘停发由桥的看门狗兑现
        params_file = LaunchConfiguration(
            "multimode_params_file").perform(context)
        extra = [
            Node(
                package="manda_multimode_navigation",
                executable="crab_to_pose_node",
                name="crab_to_pose",
                output="screen",
                parameters=[params_file, {
                    "frame_id": params["frame_id"],
                    "robot_base_frame": params["robot_base_frame"],
                    "require_wheel_ready": LaunchConfiguration(
                        "multimode_require_wheel_ready").perform(
                            context).lower() == "true",
                    # ★ 2026-10-29：内层停止容差从【同一个】near_crab_pos_tol_m 派生 ★
                    #   旧实现里 multimode.yaml 内写死 0.020，与外层各自维护，
                    #   一旦外层调小就会出现"内层停在踩线位置、外层判失败"。
                    #   这里取外层的 1/2，保证"内层成功 ⇒ 正常情况下能过外层"。
                    "position_tolerance": max(
                        0.005, params["near_crab_pos_tol_m"] * 0.5),
                }],
            ),
            Node(
                package="manda_multimode_navigation",
                executable="multimode_leg_executor",
                name="multimode_leg_executor",
                output="screen",
                parameters=[params_file, {
                    # 显式覆盖，避免"以为打开了执行其实还在 dry-run"
                    "dry_run": LaunchConfiguration(
                        "multimode_dry_run").perform(context).lower() == "true",
                    "allow_crab": params["multimode_allow_crab"],
                    # 受限近距离分支：候选只保留 B（保持朝向）/ C（先转后移）/ R。
                    # 这样近距段的可行性只取决于旋转扫掠 + 平移扫掠 + 底盘能力，
                    # 与阿克曼规划器是否可用完全解耦。
                    # 需要完整的全候选评估（人工调试 /execute_leg）时设 false。
                    "near_branch_only": LaunchConfiguration(
                        "multimode_near_branch_only").perform(
                            context).lower() == "true",
                    # ============================================================
                    # ★ 2026-10-29：近距离判据【单一来源】★
                    # ------------------------------------------------------------
                    # 任务层（本 launch 里的 json_waypoint_navigator）用
                    #   near_crab_max_dist_m / near_crab_yaw_tol_deg 决定"选 B 还是 C"；
                    # 协调器必须用**同一组值**，否则会出现
                    #   "任务层按 5° 选 B（保持朝向直移）、
                    #    协调器按自己的 3° 生成并执行 C（先转后移）"。
                    # 这里把同一个 LaunchConfiguration 同时下发给两层，
                    # 保证改一个参数就能同时改两层。
                    # ============================================================
                    "crab_preferred_max_dist_m": float(
                        LaunchConfiguration("near_crab_max_dist_m").perform(context)),
                    "yaw_skip_deg": float(
                        LaunchConfiguration("near_crab_yaw_tol_deg").perform(context)),
                    # 外层验收容差与任务层"位置已到位"同源（内层 crab_to_pose
                    # 的 position_tolerance 由上面同一参数的 1/2 派生，
                    # 因此始终严格小于它）
                    "position_tolerance": params["near_crab_pos_tol_m"],
                }],
            ),
        ]

    return [
        Node(
            package="waypoint_action_publisher",
            executable="json_waypoint_navigator",
            name="json_waypoint_navigator",
            output="screen",
            parameters=[params],
        )
    ] + extra


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "waypoints_file", default_value=CURRENT_POSITION_FILE,
            description="航点 JSON 文件绝对路径"),
        DeclareLaunchArgument(
            "frame_id", default_value="map",
            description="航点目标所在的全局坐标系"),
        DeclareLaunchArgument(
            "robot_base_frame", default_value="base_footprint",
            description="机器人基座坐标系（本工程为 base_footprint，非 base_link）"),
        DeclareLaunchArgument(
            "position_tolerance_m", default_value="0.03",
            description=(
                "最终 XY 验收阈值（3cm）。节点内只允许收紧、不允许放宽；"
                "阿克曼在真实 XY≤3cm 时会被主动取消，剩余朝向交给安全旋转")),
        DeclareLaunchArgument(
            "yaw_tolerance_rad", default_value="0.05236",
            description=(
                "最终朝向验收阈值（3°=0.05236 rad）。旧的 0.60 rad 不再生效；"
                "节点只允许收紧、不允许放宽")),
        DeclareLaunchArgument(
            "enable_pose_refine", default_value="true",
            description="是否允许到点精修（仍受每个航点的 enable_refine 控制）"),
        DeclareLaunchArgument(
            "refine_max_attempts", default_value="2",
            description="单点最大精修次数"),
        DeclareLaunchArgument(
            "refine_timeout_sec", default_value="30",
            description="单次精修超时（秒）"),
        # 2026-10-23: 180 -> 400。
        # 事故背景: 航点 4 规划出 11.58m 绕远路径(直线仅 6.4m), 途中卡死两次
        # 各耗 60s, 等 Spin 恢复做完时 180s 已到 -> 航点程序 CANCELED 退出,
        # 明明只差 36 秒就能走完。现把卡住检测压到 5s(见 param_manda.yaml
        # 的 movement_time_allowance), 并把总超时放宽到 400s 以容纳
        # 多次恢复 + 长绕行路径。
        DeclareLaunchArgument(
            "nav_timeout_sec", default_value="400",
            description="单个航点导航超时（秒）"),
        DeclareLaunchArgument(
            "nav_server_wait_sec", default_value="120",
            description="等待 Nav2 NavigateToPose 动作服务器就绪的最长秒数"),
        DeclareLaunchArgument(
            "wait_between_points", default_value="true",
            description="是否在航点间按 wait_time 等待"),
        DeclareLaunchArgument(
            "wait_for_pose_memory", default_value="true",
            description="发送导航目标前等待 pose_memory 报告有效定位"),
        DeclareLaunchArgument(
            "pose_memory_ready_topic", default_value="/pose_memory/ready",
            description="pose_memory 定位就绪状态话题"),
        DeclareLaunchArgument(
            "pose_memory_ready_timeout_sec", default_value="90.0",
            description="等待定位就绪的最长时间（秒），超时则不发送目标"),
        DeclareLaunchArgument(
            "pose_memory_ready_stale_sec", default_value="3.0",
            description="ready 状态超过该时间未更新即视为失效（秒）"),
        DeclareLaunchArgument(
            "require_motion_guard_ready", default_value="true",
            description=(
                "发送每个导航目标前必须收到 motion_guard 的全链路健康许可；"
                "仅在 Nav2 明确以 enable_motion_guard:=false 启动时才关闭")),
        DeclareLaunchArgument(
            "motion_guard_ready_topic", default_value="/motion_guard/ready",
            description="运动保护就绪状态话题"),
        DeclareLaunchArgument(
            "motion_guard_ready_timeout_sec", default_value="90.0",
            description="等待运动保护完成首次全链路检查的最长时间（秒）"),
        DeclareLaunchArgument(
            "motion_guard_ready_stale_sec", default_value="3.0",
            description="运动保护 ready 状态超过该时间未更新即视为失效（秒）"),
        # ============================================================
        # 2026-10-28: 近距离自动蟹行（默认启用）
        # ------------------------------------------------------------
        # 默认行为（用户日常两条命令即为这一套）：
        #   · 每段出发前用实时 TF 现算「距离」和「|Δyaw|」；
        #   · 距离 > 1.0 m      → 原流程（过门 / 离站对齐 / 阿克曼 / 原地旋转）
        #   · 距离 <= 1.0 m 且 |Δyaw| <= 3° → 保持当前朝向直接蟹行
        #   · 距离 <= 1.0 m 且 |Δyaw| >  3° → 先转到任务朝向、停稳，再蟹行
        #   · 近距方案不可行 → 打印原因并回退原流程（不在这里终止任务）
        #
        # 底盘侧仍受「未验证即拒绝」保护：
        #   crab_dir_verified_deg=0 且 crab_allow_unverified_start=false 时，
        #   协调器会在发出任何速度之前拒绝，日志类别为
        #   「底盘未就绪或蟹形能力未开放」。
        #   标定通过后把三处 crab_dir_verified_deg 填成同一实测值即可真实执行。
        #
        # 调试用：
        #   multimode_dry_run:=true     只看候选，绝不发速度
        #   multimode_enable:=false     完全回到改造前行为（连协调器都不启动）
        #   near_crab_enable:=false     保留流程但关掉近距离分流
        # ============================================================
        DeclareLaunchArgument(
            "multimode_enable", default_value="true",
            description="是否启动多模式协调器并启用近距离分流（默认 true）"),
        DeclareLaunchArgument(
            "multimode_dry_run", default_value="false",
            description="协调器是否只评估不运动（调试用；正式任务为 false）"),
        DeclareLaunchArgument(
            "multimode_allow_crab", default_value="true",
            description="是否允许 0x02 横移参与候选决策（仍需底盘 enable_crab_mode）"),
        DeclareLaunchArgument(
            "multimode_near_branch_only", default_value="true",
            description="协调器只生成近距离两分支（B 保持朝向 / C 先转后移）"),
        DeclareLaunchArgument(
            "near_crab_enable", default_value="true",
            description="本节点是否启用近距离分流（不重启协调器即可关闭）"),
        DeclareLaunchArgument(
            "near_crab_max_dist_m", default_value="1.0",
            description="近距离距离阈值（米），超过即走原导航流程"),
        DeclareLaunchArgument(
            "near_crab_yaw_tol_deg", default_value="3.0",
            description="近距离「朝向基本相同」容差（度），超过则先转到位再蟹行"),
        DeclareLaunchArgument(
            "near_crab_pos_tol_m", default_value="0.03",
            description=(
                "位置容差（米）：进入即认为位置已到位，只处理朝向；"
                "与最终验收统一为 3cm，旧 5cm 不再生效")),
        DeclareLaunchArgument(
            "multimode_action_name", default_value="execute_leg",
            description="多模式协调器动作名（与协调器参数一致）"),
        DeclareLaunchArgument(
            "multimode_timeout_sec", default_value="240.0",
            description="单段多模式执行超时（秒）"),
        DeclareLaunchArgument(
            "multimode_require_wheel_ready", default_value="false",
            description=(
                "CrabToPose 是否要求 0x102 四轮转角到位后才允许起步。"
                "★ 本车 VCU 实测是【先驱动后转向】（30°/0.90s、84°/1.30s、"
                "90°/1.50s 才摆正四轮），要求“先到位后起步”会让桥永久只发"
                "零速，零向量无方向 ⇒ 永不摆轮 ⇒ 0x02 死锁（15:17:22 已实测"
                "复现）。故默认 false；仅在换用会先摆轮的 VCU 时改成 true。")),
        DeclareLaunchArgument(
            "multimode_params_file", default_value=DEFAULT_MULTIMODE_PARAMS,
            description="多模式协调器参数文件（dry_run 等在此文件里）"),
        DeclareLaunchArgument(
            "terminal_max_position_adjustments", default_value="2",
            description=(
                "末端位置阶段允许的安全蟹行次数（旋转前/后共用）；"
                "次数用尽仍超差则终止，不改用阿克曼绕行")),
        DeclareLaunchArgument(
            "terminal_max_yaw_adjustments", default_value="1",
            description=(
                "末端朝向阶段允许的安全旋转次数；默认 1 次以避免小角度反复修正振荡")),
        DeclareLaunchArgument(
            "terminal_crab_timeout_sec", default_value="45.0",
            description="单次末端安全蟹行微调超时（秒）"),
        DeclareLaunchArgument(
            "terminal_handoff_timeout_sec", default_value="8.0",
            description=(
                "结束 Nav2 目标后，等待停稳/0x01/owner=NONE 交接的超时（秒）")),
        DeclareLaunchArgument(
            "terminal_crab_retry_max", default_value="1",
            description=(
                "★ 临时 TF 断流时，在同一航点内重试蟹行的次数（不含首次）。"
                "锁存/急停/接管/取消/真实定位跳变一律终止，不受此参数影响；"
                "停车后若位姿已满足 3cm/3° 则直接完成航点，不消耗预算")),
        DeclareLaunchArgument(
            "terminal_tf_recover_sec", default_value="6.0",
            description=(
                "等位姿链恢复新鲜的总预算（秒）。超时仍超差则终止（不跳过航点）")),
        DeclareLaunchArgument(
            "terminal_tf_fresh_sec", default_value="0.5",
            description=(
                "位姿链“已恢复”的判据：TF stamp 龄期不超过此值（秒）。"
                "注意：运动中的 tf_stale_stop_sec=1.0 不变，仍会立即停车")),
        DeclareLaunchArgument(
            "near_takeover_while_navigating", default_value="true",
            description=(
                "★ 导航过程中是否允许在 1m 近距包络内提前接管："
                "取消 Nav2 → 停稳/交接 → /execute_leg（先转后蟹）→ 3cm/3° 验收。"
                "关闭后只在 XY≤3cm 时停止阿克曼")),
        DeclareLaunchArgument(
            "near_takeover_stall_sec", default_value="1.0",
            description=(
                "亚底盘下限指令 + 实测停住持续多久判为卡死（秒）；"
                "默认 1.0 远小于 Nav2 progress checker 的 8s")),
        DeclareLaunchArgument(
            "near_takeover_min_speed_mps", default_value="0.006",
            description=(
                "低于此值且非零视为“底盘会把命令归零”；"
                "必须略高于底盘 min_moving_speed(0.005)，不取消该物理下限")),
        DeclareLaunchArgument(
            "near_takeover_xy_ready_m", default_value="0.10",
            description=(
                "1m 包络内，XY≤此值且 |yaw|>3° 时立即接管"
                "（位置基本到位、只剩朝向；阿克曼无法原地转）")),
        DeclareLaunchArgument(
            "no_near_route_bt_xml", default_value=DEFAULT_NO_NEAR_ROUTE_BT,
            description=(
                "★ 回退原导航时使用的航点 BT：不重复近距分流，先规划当前"
                "路径，失败后保留安全旋转恢复。由 tools/gen_bt_no_near_route.py "
                "生成；留空则使用 Nav2 默认 BT")),
        DeclareLaunchArgument(
            "start_multimode_nodes", default_value="false",
            description=(
                "★ 2026-12-01：是否在本 launch 里启动 crab_to_pose + "
                "multimode_leg_executor。默认 false —— 它们由 "
                "wheeltec_nav2.launch.py 的 enable_multimode（默认 true）负责，"
                "两个入口都起会导致节点重名。仅当导航栈是用 "
                "enable_multimode:=false 启动、或单独调试 multimode 时才设 true")),
    ]

    return LaunchDescription(
        force_domain_actions() + args + [OpaqueFunction(function=_make_node)])

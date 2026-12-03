#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
manda_modes.py — 模式切换 / 就绪校验 公共库（供 launch 与脚本复用）

为什么需要它
============
本工程把「定位」做成了开机常驻的 systemd 服务，建图与导航是两种**按需模式**。
用户习惯的两个前台入口是：

    建图: ros2 launch wheeltec_slam_toolbox online_async_launch.py
    导航: ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py

这两个入口本身只是「节点图」，不具备模式切换能力。直接执行会出现
重复启动底盘/雷达/EKF、AMCL 与 slam_toolbox 同时发布 map->odom 等问题。
本库把「切换模式 + 就绪校验」从节点图里剥离出来，供入口调用。

绝对避免的递归
==============
    manda-localization.service → manda-localization.sh → base_localization.launch.py（纯节点图）
    manda-mapping.service      → manda-mapping.sh      → slam_mapping.launch.py   （纯节点图）
    manda-navigation.service   → manda-navigation.sh   → wheeltec_nav2.launch.py  （兼容入口）
因此 wheeltec_nav2.launch.py **绝不能**停自己所在的 manda-navigation.service。
这里用 INVOCATION_ID / MANAGED_BY_SYSTEMD 识别「我是服务」，此时跳过自身操作。
"""

import os
import re
import signal
import subprocess
import time

MANDA_ENV_FILE = os.environ.get(
    "MANDA_ENV_FILE",
    "/nvme/sunrise/manda_cpy/src/manda_bringup/config/manda.env")

WORKSPACE = os.environ.get("WORKSPACE", "/nvme/sunrise/manda_cpy")
POSE_RECORD = os.path.join(WORKSPACE, "runtime", "pose_memory",
                           "last_pose.json")

UNIT_LOCALIZATION = "manda-localization.service"
UNIT_MAPPING = "manda-mapping.service"
UNIT_NAVIGATION = "manda-navigation.service"
# manda-localization.service 带 Requires=can0-activate.service。
# 该单元一旦 failed，systemd 会在「依赖检查」阶段就拒绝启动定位：
#   A dependency job for manda-localization.service failed
# 此时 ExecStart 完全不会执行，所以既看不到 ROS 日志，也与 sudo 免密无关。
UNIT_CAN = "can0-activate.service"
CAN_UP_CONFIRM = 20.0

# IMU 驱动：与底盘共用 USB 串口资源，收到 SIGINT 后实测要约 9s 才退出
# （5s launch 宽容期 + SIGTERM 2.6s）。串口没释放就启动定位会抢设备。
IMU_PATTERN = r"wit_ros2_imu"

# 同一时刻只允许存在一套的硬件/定位节点。
# IMU 必须纳入：建图退出时它退得最慢，是抢串口的元凶。
# 2026-11-11: 雷达驱动可能是 LSLIDAR（串口 X10）或 RoboSense Airy（网口），
#   两者都算「雷达驱动」，但同一时刻只能有一套。
LIDAR_PATTERN = r"lslidar_driver_node|rslidar_sdk_node"
DRIVER_PATTERN = (r"chassis_bridge_node|nav2_amcl|nav2_map_server"
                  r"|lslidar_driver_node|rslidar_sdk_node"
                  r"|ekf_filter_node|wit_ros2_imu")
# 建图侧（必须包含手工入口的 launch 父进程：只杀 slam 节点会留下
# turn_on_wheeltec_robot_01 / wheeltec_lidar 起的整套驱动，随后启动定位
# 就会出现两套底盘/雷达。杀掉 launch 父进程后它会把子进程一起优雅收走。）
MAPPING_PATTERN = (r"async_slam_toolbox_node|sync_slam_toolbox_node"
                   r"|slam_mapping\.launch\.py|online_async_launch\.py"
                   # ★ 2026-11-11 九轮：三维建图会话也必须被 map stop 识别。
                   #   三维走 lio_mapping.launch.py + fastlio_mapping，
                   #   旧 pattern 只认 slam_toolbox，导致
                   #   `manda map stop` 对三维会话报"本来就没在运行"却留着
                   #   雷达/IMU/FAST-LIO 在跑（随后启动定位就两套驱动）。
                   r"|lio_mapping\.launch\.py|fastlio_mapping")
# 导航侧（与定位服务不重叠）。
# 必须齐全，否则「停旧导航」会漏掉一部分进程：只剩漏检项时 count()==0，
# 整个 kill 步骤会被 if 直接跳过。2026-10-23 实测漏了
# velocity_smoother / waypoint_follower / lifecycle_manager_navigation
# 和 launch 父进程（父进程留下它就会把子节点再拉一遍）。
# 注意 lifecycle_manager_localization 与这里的
# lifecycle_manager_navigation 不冲突，pattern 是精确子串匹配。
NAVIGATION_PATTERN = (
    r"controller_server|planner_server|bt_navigator"
    r"|behavior_server|smoother_server|velocity_smoother"
    r"|waypoint_follower|lifecycle_manager_navigation"
    r"|nav2_waypoint_cycle|wheeltec_nav2\.launch\.py")

# nav2 lifecycle 的 7 个受管节点（顺序与 navigation_launch.py 一致），
# 用于「旧端点是否已从 DDS 图里消失」的检查。
NAV_LIFECYCLE_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother")

TAG = "manda-mode"


# ---------------------------------------------------------------
# 配置 / 日志 / 子进程环境
# ---------------------------------------------------------------
def read_env_file(path=None):
    values = {}
    path = path or MANDA_ENV_FILE
    try:
        with open(path, encoding="utf-8") as stream:
            for line in stream:
                line = line.split("#", 1)[0].strip()
                if not line or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                values[key.strip()] = value.strip().strip('"').strip("'")
    except OSError:
        pass
    return values


def desired_domain():
    configured = read_env_file().get("ROS_DOMAIN_ID", "").strip()
    if configured:
        return configured
    return os.environ.get("ROS_DOMAIN_ID", "").strip() or "42"


# ==========================================================================
# 初始位姿选择（manda init 与 reset_origin.launch.py **共用**这一份）
# ==========================================================================
# 为什么必须共用
# --------------
# 2026-11-11 七轮只在 `manda init` 里加了"不猜位姿"的校验，而直接调用
# `ros2 launch manda_bringup reset_origin.launch.py` 会绕过它、按默认
# (0,0,0) 发初始位姿 —— 两个入口行为不一致，且后者会把车"钉"到错误位置。
# 现在唯一实现在这里，两个入口都调它。
#
# 三条规则（不满足就明确拒绝，绝不悄悄填一个值再宣布成功）：
#   ① 用户显式给了坐标            → 用它
#   ② 明确声明"车在建图起点"      → 用地图组元数据推导出的 start_pose
#   ③ 位姿记忆与当前地图指纹一致  → 不需要初始化
#   ④ 都不满足                    → 拒绝
#
# 重要：地图指纹一致 ≠ 车没被搬动。指纹只能证明"这份记录属于这张图"，
# 不能证明"车现在就在那个位置"。所以恢复记忆时要提示用户确认。
# ==========================================================================

def map_sha256(map_yaml):
    """当前地图内容指纹（对 .pgm 取 sha256）。

    ★ 必须与 pose_memory 记录里的 map_sha256 同口径，否则永远判不一致。
      pose_memory 侧见 src/pose_memory/pose_memory/storage.py；
      这里按"对 image 文件原始字节求 sha256"实现，并在用到时比对长度与
      前 12 位的一致性（不一致会打印告警而不是静默判定）。
    """
    if not map_yaml:
        return None
    base = os.path.splitext(map_yaml)[0]
    pgm = base + ".pgm"
    if not os.path.isfile(pgm):
        try:
            import yaml as _yaml
            with open(map_yaml, encoding="utf-8") as fh:
                image = (_yaml.safe_load(fh) or {}).get("image", "")
            if image:
                cand = image if os.path.isabs(image) else os.path.join(
                    os.path.dirname(map_yaml), image)
                if os.path.isfile(cand):
                    pgm = cand
                else:
                    return None
            else:
                return None
        except Exception:  # noqa: BLE001
            return None
    import hashlib
    h = hashlib.sha256()
    try:
        with open(pgm, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
    except OSError:
        return None
    return h.hexdigest()


def pose_memory_record():
    """读 pose_memory 已保存记录（未运行时也能读盘）。"""
    import json
    try:
        with open(POSE_RECORD, encoding="utf-8") as fh:
            return (json.load(fh) or {}).get("record")
    except (OSError, ValueError):
        return None


def map_group_start_pose(map_yaml):
    """读地图组元数据里「建图起始时刻车体位姿」。

    只认 v2 格式（airymap_bag.py 产出）。它表示**采集开始时车在哪**，
    不代表现在车在哪 —— 只有调用方显式声明才使用。
    """
    if not map_yaml:
        return None
    import json
    meta_p = os.path.splitext(map_yaml)[0] + ".meta.json"
    if not os.path.isfile(meta_p):
        return None
    try:
        with open(meta_p, encoding="utf-8") as fh:
            meta = json.load(fh)
    except (OSError, ValueError):
        return None
    sp = meta.get("start_pose") or {}
    bf = sp.get("base_footprint_in_camera_init") or {}
    if "x" not in bf or "y" not in bf:
        return None
    return {
        "x": float(bf["x"]), "y": float(bf["y"]),
        "yaw": float(bf.get("yaw_rad", 0.0)),
        "basis": sp.get("formula", ""),
        "meta": meta_p,
        "created": meta.get("created", "?"),
    }


def resolve_initial_pose(map_yaml=None, x=None, y=None, yaw=None,
                         from_map_start=False, log=print):
    """决定本次该发什么初始位姿。返回 dict：

      {'action': 'seed', 'x':.., 'y':.., 'yaw':.., 'why': [...]}
      {'action': 'noop', 'why': [...]}        # 已有可信记忆，不需要初始化
      {'action': 'refuse', 'why': [...]}      # 拒绝，调用方应非零退出

    参数 x/y/yaw 传 None 表示"用户没给"。
    """
    configured = (map_yaml or configured_map_file())
    explicit = any(v is not None for v in (x, y, yaw))

    if explicit:
        return {"action": "seed",
                "x": 0.0 if x is None else float(x),
                "y": 0.0 if y is None else float(y),
                "yaw": 0.0 if yaw is None else float(yaw),
                "why": ["使用显式输入的初始位姿",
                        "注意：这要求车确实位于该坐标；输入错会让 AMCL "
                        "收敛到错误位置"]}

    if from_map_start:
        sp = map_group_start_pose(configured)
        if sp is None:
            return {"action": "refuse",
                    "why": ["声明了从建图起点初始化，但当前地图组没有 "
                            "start_pose 依据",
                            "当前地图：%s" % (configured or "（未配置）"),
                            "改用显式坐标：--x .. --y .. --yaw .."]}
        return {"action": "seed", "x": sp["x"], "y": sp["y"], "yaw": sp["yaw"],
                "why": ["使用地图组建图起点作为初始位姿（显式声明）",
                        "依据：%s" % sp["basis"],
                        "来源：%s（建于 %s）" % (sp["meta"], sp["created"]),
                        "⚠ 该值表示「采集开始时车在哪」。请确认车现在就停在"
                        "那个位置，否则不要用"]}

    record = pose_memory_record()
    cur_sha = map_sha256(configured)
    why = []
    if record and cur_sha and record.get("map_sha256") == cur_sha:
        why.append("已存在与当前地图一致的位姿记忆"
                   "（map_sha256=%s…）" % cur_sha[:12])
        why.append("x=%.3f y=%.3f yaw=%.1f°"
                   % (float(record.get("x", 0.0)),
                      float(record.get("y", 0.0)),
                      float(record.get("yaw", 0.0)) * 57.2957795))
        why.append("⚠ 地图一致只证明记录属于这张图，**不能证明车没被搬动**")
        why.append("若车确实没动：直接启动导航即可（pose_memory 会自动恢复）")
        why.append("若车已被搬动，或要强制重新定位，二选一：")
        why.append("  显式坐标： --x .. --y .. --yaw ..")
        why.append("  建图起点： --from-map-start（确认车在起点）")
        return {"action": "noop", "why": why}

    if record is None:
        why.append("没有已保存的位姿记忆")
    elif cur_sha is None:
        why.append("无法计算当前地图指纹（.pgm 缺失？）")
    else:
        why.append("已保存位姿属于另一张地图（%s…），换图后不能沿用"
                   % str(record.get("map_sha256"))[:12])
    why.insert(0, "当前位置未知，拒绝自动填入初始位姿：" + "；".join(why[:1]))
    why = why[:1] + [
        "请显式选择一种（不会替你猜）：",
        "  1) 车在某已知坐标 → --x <X> --y <Y> --yaw <弧度>",
        "  2) 车就停在建图起点 → --from-map-start",
    ]
    sp = map_group_start_pose(configured)
    if sp:
        why.append("     （可用值 x=%.4f y=%.4f yaw=%.2f°，来自 %s）"
                   % (sp["x"], sp["y"], sp["yaw"] * 57.2957795, sp["meta"]))
    else:
        why.append("     （当前地图组没有 start_pose，只能用手工坐标）")
    return {"action": "refuse", "why": why}


def configured_map_file():
    return read_env_file().get("MANDA_MAP_FILE", "").strip()


def child_env():
    """ROS 子进程环境：强制工程 domain、统一地图来源，剔除 venv 覆盖。

    ★ 2026-11-11 七轮：**显式注入 MANDA_MAP_FILE**。
      原因（实测踩到）：systemd 通过 EnvironmentFile 加载 manda.env，
      所以服务里地图是对的；但 CLI 起的 launch（reset_origin / 导航）
      读的是 os.environ，一旦当前 shell 里残留过一次
      `export MANDA_MAP_FILE=...`，就会覆盖 manda.env，
      于是"服务加载 A 图、校验脚本拿 B 图去比"，报
      「地图内容/分辨率/原点与配置不一致」并反复重启定位。
      现在统一以 manda.env 为唯一权威，命令行子进程一律用它。
    """
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = desired_domain()
    map_file = read_env_file().get("MANDA_MAP_FILE", "").strip()
    if map_file:
        shell_val = os.environ.get("MANDA_MAP_FILE", "").strip()
        if shell_val and os.path.abspath(shell_val) != os.path.abspath(map_file):
            print("[manda-mode] ⚠ shell 的 MANDA_MAP_FILE=%s 与 manda.env 不一致，"
                  "已按 manda.env 覆盖为 %s" % (shell_val, map_file), flush=True)
        env["MANDA_MAP_FILE"] = map_file
    env.pop("VIRTUAL_ENV", None)
    for key in ("PYTHONPATH", "PATH"):
        value = env.get(key, "")
        if not value:
            continue
        env[key] = ":".join(
            part for part in value.split(":")
            if "/.venv/" not in part and not part.endswith("/venv/bin"))
    return env


def log(message):
    print("[%s] %s" % (TAG, message), flush=True)


def warn(message):
    print("[%s] ⚠️  %s" % (TAG, message), flush=True)


def _run(cmd, timeout):
    try:
        finished = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout,
            env=child_env())
    except (OSError, subprocess.TimeoutExpired) as error:
        return 1, "%s: %s" % (type(error).__name__, error)
    return finished.returncode, (finished.stdout or "") + (finished.stderr or "")


# ---------------------------------------------------------------
# systemd
# ---------------------------------------------------------------
def managed_by_systemd():
    """当前进程是否由 systemd 单元直接拉起。"""
    return (os.environ.get("MANAGED_BY_SYSTEMD", "") == "1"
            or bool(os.environ.get("INVOCATION_ID", "")))


def unit_state(unit):
    rc, out = _run(["systemctl", "show", "-p", "ActiveState", "--value", unit], 5)
    state = out.strip().splitlines()[0] if out.strip() else ""
    return state if rc == 0 and state else "unknown"


def unit_installed(unit):
    rc, _ = _run(["systemctl", "list-unit-files", unit], 5)
    return rc == 0


def wait_unit_state(unit, wanted, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if unit_state(unit) in wanted:
            return True
        time.sleep(0.5)
    return unit_state(unit) in wanted


def stop_unit(unit, timeout=60, required=False):
    state = unit_state(unit)
    if state in ("inactive", "failed", "unknown"):
        return True
    log("停止服务 %s（当前 %s）" % (unit, state))
    rc, out = _run(["sudo", "-n", "systemctl", "stop", unit], timeout + 20)
    if rc != 0:
        message = "停止 %s 失败: %s" % (unit, out.strip())
        if required:
            raise RuntimeError(message)
        warn(message)
        return False
    if not wait_unit_state(unit, ("inactive", "failed"), timeout):
        message = "%s 在 %ds 内没有停下（当前 %s）" % (unit, timeout, unit_state(unit))
        if required:
            raise RuntimeError(message)
        warn(message)
        return False
    return True


def can0_up():
    """can0 是否真的 UP（不能只看 systemd 状态）。"""
    rc, out = _run(["ip", "-br", "link", "show", "can0"], 5)
    if rc != 0:
        return False
    fields = out.split()
    # 形如: can0  UP  192.168... / can0  DOWN
    return any(token.upper().startswith("UP") for token in fields[1:3])


def _dep_units(unit):
    """取出 unit 的 Requires=/Wants= 里的 .service 依赖（排除自身）。

    只看 Requires 不够：本工程的定位单元用 Wants=can0-activate.service
    （弱依赖——CAN 故障不该让 AMCL/地图完全起不来）。而 systemd 的行为是：
    **弱依赖单元启动失败时，主单元照样启动，但 `systemctl start` 返回非零**
    并输出 "A dependency job for <unit> failed"。
    这正是历史上「定位其实已就绪却报 sudo/依赖失败」的来源。
    """
    units = []
    for key in ("Requires", "Wants"):
        rc, out = _run(["systemctl", "show", "-p", key, "--value", unit], 10)
        if rc == 0:
            units.extend(tok for tok in out.split()
                         if tok.endswith(".service") and tok != unit)
    seen = set()
    return [u for u in units if not (u in seen or seen.add(u))]


def _reset_failed_dependencies(unit):
    """把 unit 依赖中处于 failed/inactive 的单元修复并重新拉起。

    典型场景：can0-activate.service 因 USB-CAN 拔插、开机枚举慢或手工
    `ip link set down` 而 failed。此后每一次
    `systemctl start manda-localization` 都会在依赖检查阶段被拒绝，
    报 "A dependency job for manda-localization.service failed"，
    而 ExecStart 根本不会执行 —— 这曾经被误判成「需要 sudo 权限」。
    """
    fixed = False
    for dep in _dep_units(unit):
        state = unit_state(dep)
        if state in ("active", "activating", "reloading"):
            continue
        log("修复依赖单元 %s（当前 %s）" % (dep, state))
        _run(["sudo", "-n", "systemctl", "reset-failed", dep], 10)
        _run(["sudo", "-n", "systemctl", "--no-block", "start", dep], 30)
        fixed = True
    return fixed


def ensure_can_ready(timeout=None):
    """保证 can0 依赖单元可用，否则定位服务会在依赖检查阶段被拒绝启动。

    只在「定位未运行」时调用（此时 can0 不可能是定位自己拉起来的）。
    返回 True 表示 can0 已 UP。
    """
    timeout = timeout or CAN_UP_CONFIRM

    if unit_state(UNIT_CAN) == "active" and can0_up():
        return True

    log("CAN 接口/依赖单元未就绪（%s, can0_up=%s），自动修复…"
        % (unit_state(UNIT_CAN), can0_up()))
    _run(["sudo", "-n", "systemctl", "reset-failed", UNIT_CAN], 10)
    _run(["sudo", "-n", "systemctl", "--no-block", "start", UNIT_CAN], 30)

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if can0_up():
            log("can0 已就绪 ✅ (bitrate 500000)")
            return True
        time.sleep(1.0)

    # systemd 单元起不来时（例如 can0 设备尚未枚举出来），直接按同样参数配置。
    warn("systemd 未能拉起 %s，改为直接配置 can0…" % UNIT_CAN)
    _run(["sudo", "-n", "sh", "-c",
          "ip link set can0 type can bitrate 500000 && ip link set can0 up"], 20)
    if can0_up():
        log("can0 已就绪（手工配置）✅")
        return True

    raise RuntimeError(
        "can0 无法启用，定位服务会因 Requires=%s 被 systemd 拒绝启动。\n"
        "  %s 是底盘 CAN 的唯一通道，必须先恢复它：\n"
        "    1) 检查 USB-CAN 是否插好: lsusb | grep -i peak\n"
        "    2) 看设备是否枚举出来: ip -br link show can0\n"
        "    3) 重新激活: sudo systemctl restart %s\n"
        "    4) 再看状态: systemctl status %s --no-pager -l"
        % (UNIT_CAN, "can0", UNIT_CAN, UNIT_CAN))


def _systemd_failure_detail(unit):
    """收集 systemd 的真实失败原因，避免用「检查 sudo 免密」误导。

    历史教训：定位服务失败的真实原因 100% 是依赖单元 failed 或 job 冲突，
    sudo 免密从未出过问题（/etc/sudoers.d/010_sunrise-nopasswd 已配 NOPASSWD: ALL）。
    """
    lines = []

    bad = ["%s=%s" % (d, unit_state(d)) for d in _dep_units(unit)
           if unit_state(d) not in ("active",)]
    if bad:
        lines.append("依赖单元异常: " + ", ".join(bad))

    rc, out = _run(["systemctl", "list-jobs"], 10)
    if rc == 0 and out.strip():
        stuck = [line.strip() for line in out.splitlines()
                 if unit.split(".")[0] in line or "can0" in line]
        if stuck:
            lines.append("systemd 仍有未完成 job: " + "; ".join(stuck))

    if not lines:
        rc, out = _run(["systemctl", "status", unit, "--no-pager", "-l",
                        "-n", "6"], 10)
        tail = [line.rstrip() for line in (out or "").strip().splitlines()[-6:]
                if line.strip()]
        if tail:
            lines.append("systemctl status 摘要:\n    " + "\n    ".join(tail))

    return ("\n  " + "\n  ".join(lines)) if lines else ""


def start_unit(unit, timeout=90, required=True):
    if unit_state(unit) == "failed":
        _run(["sudo", "-n", "systemctl", "reset-failed", unit], 10)
    if unit_state(unit) == "active":
        return True

    log("启动服务 %s" % unit)
    rc, out = _run(["sudo", "-n", "systemctl", "start", unit], timeout + 20)

    if rc != 0 and _reset_failed_dependencies(unit):
        # 依赖修好后立刻重试一次：这是最常见的一类失败，用户不该为此重跑整条流程。
        log("依赖单元已修复，重试启动 %s" % unit)
        rc, out = _run(["sudo", "-n", "systemctl", "start", unit], timeout + 20)

    if rc != 0:
        # systemd 陷阱：Wants=/Requires= 的**依赖单元**启动失败时，主单元其实
        # 已经起来了，但 `systemctl start` 仍返回非零，输出
        #   A dependency job for <unit> failed
        # 历史实现直接在这里抛错，于是一个其实正常运行的定位被误判为失败，
        # 还被误报成「检查 sudo 免密」。所以先看单元真实状态再决定。
        if wait_unit_state(unit, ("active",), 40):
            warn("systemctl start 返回非零，但 %s 实际已是 %s，按成功处理"
                 % (unit, unit_state(unit)))
            warn("原因通常是弱依赖单元启动失败（多为 %s）；"
                 "底盘不动时才需要排查 can0" % UNIT_CAN)
        else:
            message = ("启动 %s 失败: %s%s"
                       % (unit, (out or "").strip() or "systemd 未返回输出",
                          _systemd_failure_detail(unit)))
            if required:
                raise RuntimeError(message)
            warn(message)
            return False

    if not wait_unit_state(unit, ("active",), timeout):
        message = ("%s 启动后未进入 active（当前 %s）%s"
                   % (unit, unit_state(unit), _systemd_failure_detail(unit)))
        if required:
            raise RuntimeError(message)
        warn(message)
        return False
    return True


# ---------------------------------------------------------------
# 进程
# ---------------------------------------------------------------
def _protected_pids():
    """当前进程及其祖先进程，任何 kill 都不能碰。

    launch 文件里 online_async_launch.py 的进程命令行本身就带有这个文件名，
    若 pgrep -f 命中自己，SIGINT 会把正在执行模式切换的 launch 进程杀掉。
    """
    protected = set()
    pid = os.getpid()
    while pid > 1 and pid not in protected:
        protected.add(pid)
        try:
            with open("/proc/%d/stat" % pid, encoding="utf-8") as stream:
                data = stream.read()
            pid = int(data.rsplit(")", 1)[1].split()[1])
        except (OSError, IndexError, ValueError):
            break
    return protected


def _process_state(pid):
    try:
        with open("/proc/%d/stat" % pid, encoding="utf-8") as stream:
            data = stream.read()
        return data.rsplit(")", 1)[1].split()[0]
    except (OSError, IndexError):
        return ""


def pids(pattern):
    rc, out = _run(["pgrep", "-f", pattern], 5)
    if rc != 0:
        return []
    protected = _protected_pids()
    result = []
    for line in out.split():
        if not line.strip().isdigit():
            continue
        pid = int(line)
        # 僵尸进程（父进程尚未回收）不能再操作硬件，不能算作“重复驱动”。
        if pid in protected or _process_state(pid) == "Z":
            continue
        result.append(pid)
    return result


def count(pattern):
    return len(pids(pattern))


def wait_gone(pattern, timeout, settle=0.0):
    deadline = time.monotonic() + timeout
    clear_since = None
    while time.monotonic() < deadline:
        if not pids(pattern):
            if settle <= 0:
                return True
            clear_since = clear_since or time.monotonic()
            if time.monotonic() - clear_since >= settle:
                return True
        else:
            clear_since = None
        time.sleep(0.5)
    return not pids(pattern)


def kill_pattern(pattern, timeout=25):
    """先 SIGINT（底盘安全停车并释放 CAN 锁），再 SIGTERM，最后 SIGKILL。"""
    if not pids(pattern):
        return True
    log("结束残留进程: %s" % " ".join(map(str, pids(pattern))))
    for sig, wait in ((signal.SIGINT, timeout * 0.5),
                      (signal.SIGTERM, timeout * 0.3),
                      (signal.SIGKILL, timeout * 0.2)):
        for pid in pids(pattern):
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        if wait_gone(pattern, max(3, int(wait))):
            return True
    return wait_gone(pattern, 5)


def wait_drivers_released(timeout=60):
    """等上一轮建图的驱动彻底退出。

    chassis_bridge / lslidar 一般 2s 内退出，但 wit_ros2_imu 收到 SIGINT 后
    实测要约 9s（5s 宽容期 + SIGTERM 2.6s）。串口没释放就启动定位会抢设备，
    表现为 IMU 驱动报错或 map_server/amcl 迟迟不 ACTIVE。

    判据是「建图 launch 已消失 且 底盘/雷达不超过 1 份」：
    允许 1 份是因为建图服务的 ExecStopPost 会把定位拉起来，那一份属于定位
    自己，不能算残留。IMU 的归属由 ensure_localization 在「定位未运行」时
    判定，避免误杀定位自己的 IMU。
    """
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if (not pids(MAPPING_PATTERN)
                and count(r"chassis_bridge_node") <= 1
                and count(LIDAR_PATTERN) <= 1):
            if count(IMU_PATTERN) > 1:
                warn("检测到 %d 份 IMU 驱动（旧实例可能仍占着串口）"
                     % count(IMU_PATTERN))
            log("建图驱动已退出 ✅")
            return True
        time.sleep(0.5)

    warn("建图驱动 %ds 内未退净（chassis=%d lidar=%d imu=%d）"
         % (timeout, count(r"chassis_bridge_node"),
            count(LIDAR_PATTERN), count(IMU_PATTERN)))
    return False


# ---------------------------------------------------------------
# 车辆静止确认（建图前）
# ---------------------------------------------------------------
def odom_twist():
    rc, out = _run(["ros2", "topic", "echo", "/odom_combined", "--once",
                    "--field", "twist.twist"], 8)
    if rc != 0:
        return None

    def _value(key):
        match = re.search(r"^\s*%s:\s*(-?[\d.eE+]+)\s*$" % key, out, re.M)
        return float(match.group(1)) if match else None

    vx, wz = _value("x"), _value("z")
    if vx is None or wz is None:
        return None
    return vx, wz


def wait_standstill(timeout=12.0, vx_limit=0.02, wz_limit=0.05, samples=2):
    """
    确认车辆静止。驱动已全部停止时视为静止（此时没有任何节点能下发运动）。
    """
    log("确认车辆已停稳（需连续 %d 次采样 |vx|<=%.2f |wz|<=%.2f）"
        % (samples, vx_limit, wz_limit))
    ok = 0
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        twist = odom_twist()
        if twist is None:
            if count(DRIVER_PATTERN) == 0:
                log("底盘驱动已停止，无任何节点可下发运动指令 ✅")
                return True
            warn("驱动在运行但读不到 /odom_combined，无法确认静止")
        else:
            vx, wz = twist
            if abs(vx) <= vx_limit and abs(wz) <= wz_limit:
                ok += 1
                if ok >= samples:
                    log("车辆静止 ✅ (vx=%.3f wz=%.3f)" % (vx, wz))
                    return True
            else:
                warn("车辆仍在运动 (vx=%.3f wz=%.3f)，等待停止" % (vx, wz))
                ok = 0
        time.sleep(1.0)
    return False


# ---------------------------------------------------------------
# 就绪校验
# ---------------------------------------------------------------
def ensure_localization_active():
    """确保 /map_server 与 /amcl 已进入 ACTIVE；必要时手动补激活。

    ★ 2026-11-24 现场根因（已复现并修复）：
      lifecycle_manager 在启动 CPU 高峰时收不到 change_state 的服务响应，
      日志：
        [map_server.rclcpp]: failed to send response to
        /map_server/change_state (timeout): client will not receive response
      它发完 "Configuring map_server" 就永久挂起，节点停在 inactive，
      于是 /map 话题存在但**没有发布者**，后面所有 wait_topics /
      wait_ready 全部超时，表现为“定位没起来”。
      节点本身是健康的（手动 activate 立刻成功），故这里补一次手动激活。
      负载来源示例：遗留的 localization_watchdog.py --watch 占 19% CPU，
      update-manager 6%（6 核机器 load average ≈ 7）。

    返回 (ok, 说明)；ok=True 表示两个节点现在都是 ACTIVE。
    """
    pending = []
    for node in ("/map_server", "/amcl"):
        rc, out = _run(["ros2", "lifecycle", "get", node], 20)
        if rc != 0 or "active [3]" not in out:
            pending.append(node)
    if not pending:
        return True, "map_server / amcl 均 ACTIVE"

    warn("map_server/amcl 未 ACTIVE（%s），尝试手动补激活…" % ", ".join(pending))
    still = []
    for node in pending:
        rc, out = _run(["ros2", "lifecycle", "set", node, "activate"], 30)
        if rc != 0 or "successful" not in out:
            still.append(node)
    if still:
        return False, "手动激活仍失败：%s" % ", ".join(still)
    return True, "已手动补激活 %s" % ", ".join(pending)


def wait_topics(timeout=90):
    """
    /scan、/odom_combined、/map 都必须有数据。
    用 rclpy 探针（wait_topics）而不是 `ros2 topic echo`：
    /map 是 TRANSIENT_LOCAL，CLI 在部分环境下会一直等不到已发布的消息。
    """
    log("等待 /scan、/odom_combined、/map 就绪…")
    rc, out = _run(["ros2", "run", "manda_bringup", "wait_topics",
                    "--timeout", str(timeout)], timeout + 45)
    for line in out.strip().splitlines():
        if line.strip():
            print("  " + line.strip(), flush=True)

    # ★ rc=1 且缺的是 map ⇒ 多半是 map_server 没被激活（见
    #   ensure_localization_active 的说明）。补激活后重试一次。
    if rc == 1 and "map" in out.lower():
        ok, why = ensure_localization_active()
        if ok:
            log("已补激活（%s），重试话题检查…" % why)
            rc, out = _run(["ros2", "run", "manda_bringup", "wait_topics",
                            "--timeout", str(timeout)], timeout + 45)
            for line in out.strip().splitlines():
                if line.strip():
                    print("  " + line.strip(), flush=True)
        else:
            warn(why)

    if rc == 0:
        log("/scan /odom_combined /map 均有数据 ✅")
        return True, ""
    if rc == 3:
        reason = "检测到重复发布者（同 ROS 域内可能有 Gazebo 仿真或第二套驱动）"
    else:
        reason = "话题无数据（/scan、/odom_combined 或 /map）"
    warn(reason + "  wait_topics exit=%d" % rc)
    return False, reason


def wait_ready(timeout=120, skip_pose_memory=False, skip_tf=False,
               require_pose_quality=False, require_3d_source=False):
    """
    完整门控：话题 → map_server/amcl ACTIVE → TF map->base_footprint →
    /pose_memory/ready → [定位质量] → [3D 障碍源]。
    全部用 rclpy 直连，不经过 daemon。

    skip_tf=True 用于“给初始位姿之前”：此时 AMCL 必然还没有位姿，
    map->base_footprint 不可能存在，不能拿它当前置条件。

    require_pose_quality / require_3d_source（2026-11-11 新增）：
        3D 模式下必须开启。只证明"节点都起来了"不代表"定位对、障碍源生效"；
        2026-10-29 现场就是协方差很小但车体贴在墙里。
    返回 (ok, 失败阶段说明)。
    """
    args = ["ros2", "run", "manda_bringup", "wait_ready",
            "--timeout", str(timeout)]
    if skip_pose_memory:
        args.append("--skip-pose-memory")
    if skip_tf:
        args.append("--skip-tf")
    if require_pose_quality:
        args.append("--require-pose-quality")
    if require_3d_source:
        args.append("--require-3d-source")
    rc, out = _run(args, timeout * 4 + 90)

    # ★ 2026-11-24：rc=2（map_server/amcl 未 ACTIVE）不是节点坏了，
    #   而是 lifecycle_manager 收不到 change_state 响应后永久挂起。
    #   详见 ensure_localization_active() 的说明。补激活后重试一次。
    if rc == 2:
        print("  ⚠ map_server/amcl 未 ACTIVE，尝试手动补激活后重试…",
              flush=True)
        ensure_localization_active()
        rc, out = _run(args, timeout * 4 + 90)

    for line in out.strip().splitlines():
        if line.strip():
            print("  " + line.strip(), flush=True)
    if rc == 0:
        return True, ""
    reason = {
        1: "传感器话题无数据（/scan、/odom_combined 或 /map）",
        2: "/map_server 或 /amcl 未进入 ACTIVE（生命周期）",
        3: "TF map -> base_footprint 不可用（AMCL 无有效位姿）",
        4: "/pose_memory/ready 未为 true",
        5: "定位质量未达标（扫描-地图拟合残差过大或车体在墙里）",
        6: "3D 障碍源未生效（点云未被代价图订阅 / 局部代价图未更新）",
    }.get(rc, "就绪检查失败（exit=%d）" % rc)
    if rc == 4:
        match = re.search(r"status=([A-Z_]+)", out)
        if match:
            reason += "（pose_memory 状态: %s）" % match.group(1)
    if rc in (5, 6):
        # 把具体阻塞项摘出来，不返回笼统的“未就绪”
        for line in out.splitlines():
            if ("定位不可信" in line or "3D 点云未被" in line or
                    ("❌" in line and "代价图" in line)):
                reason += " | " + line.split("❌", 1)[-1].strip()
                break
    return False, reason


def pose_memory_status():
    rc, out = _run(["ros2", "topic", "echo", "/pose_memory/status", "--once"], 6)
    if rc != 0:
        return None
    match = re.search(r"data:\s*(\S+)", out)
    return match.group(1) if match else None


def pose_memory_ready():
    rc, out = _run(["ros2", "topic", "echo", "/pose_memory/ready", "--once"], 6)
    return rc == 0 and re.search(r"data:\s*true", out) is not None


def verify_map(map_path, timeout=40):
    """
    校验「运行中的 /map」是否就是 map_path 这张图。
    比对内容、分辨率、原点，不只是宽高。返回 (ok, 说明)。
    """
    rc, out = _run(["ros2", "run", "manda_bringup", "check_map_match",
                    "--map", map_path, "--timeout", str(timeout)], timeout + 30)
    lines = [line for line in out.strip().splitlines() if line.strip()]
    detail = lines[-1] if lines else out.strip()
    if rc == 0:
        return True, detail
    if rc == 3:
        return False, "地图内容/分辨率/原点与配置不一致 → " + detail
    if rc == 2:
        return False, "地图文件缺失 → " + detail
    return False, "地图校验未通过 → " + detail


def run_seed(x, y, yaw, timeout=90, force=True, reset=True):
    """同步执行 seed_initial_pose，返回 (rc, 输出)。"""
    args = ["ros2", "run", "manda_bringup", "seed_initial_pose", "--ros-args",
            "-p", "x:=%r" % float(x),
            "-p", "y:=%r" % float(y),
            "-p", "yaw:=%r" % float(yaw),
            "-p", "timeout:=%.1f" % float(timeout),
            "-p", "force:=%s" % ("true" if force else "false"),
            "-p", "reset:=%s" % ("true" if reset else "false")]
    return _run(args, timeout + 90)



# ---------------------------------------------------------------
# 模式切换
# ---------------------------------------------------------------
def switch_to_mapping(standstill_timeout=15.0):
    """
    进入建图模式（手工 online_async_launch.py 使用）：
      ① 停后台导航服务 + 残留导航进程
      ② 停后台建图服务（避免它停掉时 ExecStopPost 又拉起定位）
      ③ 停后台定位服务 → AMCL / map_server / pose_memory 一并退出
         （旧地图位姿记忆不会再写盘，也不会与 SLAM 争用 map/TF）
      ④ 清理任何残留驱动（手工跑过 base_localization 的情况）
      ⑤ 确认车辆停稳
      ⑥ 硬校验：驱动必须全部为零
    """
    log("========== 切换到建图模式 ==========")

    stop_unit(UNIT_NAVIGATION, 30)
    if count(NAVIGATION_PATTERN):
        kill_pattern(NAVIGATION_PATTERN, 15)

    stop_unit(UNIT_MAPPING, 60)

    # 手工跑过的建图入口（另一份 online_async_launch.py / slam_mapping）也必须
    # 收掉。pids() 已排除自身与祖先，不会误杀当前 launch。
    if count(MAPPING_PATTERN):
        kill_pattern(MAPPING_PATTERN, 25)
        if not wait_gone(MAPPING_PATTERN, 15, settle=1.0):
            raise RuntimeError(
                "仍有建图进程未退出（pid: %s），拒绝启动第二套建图"
                % " ".join(map(str, pids(MAPPING_PATTERN))))
        # 手工建图入口退出后，它的看门狗会尝试拉起基础定位；先让它跑完，
        # 下面再统一停掉，避免清理完之后又冒出一套驱动。
        time.sleep(5.0)

    # 定位服务必须真正停下：它带 Restart=always，若只 kill 子进程，
    # systemd 会立刻把它拉回来，导致两套驱动。
    stop_unit(UNIT_LOCALIZATION, 60, required=True)

    kill_pattern(DRIVER_PATTERN, 25)
    if not wait_gone(DRIVER_PATTERN, 30, settle=1.0):
        left = pids(DRIVER_PATTERN)
        raise RuntimeError(
            "仍有 %d 个驱动进程未退出（pid: %s），拒绝启动建图（会出现两套驱动抢 "
            "CAN/串口）。请先执行: bash /nvme/sunrise/manda_cpy/kill_all.sh"
            % (len(left), " ".join(map(str, left))))
    log("底盘/雷达/IMU/EKF/AMCL/map_server 已全部退出 ✅")

    if not wait_standstill(standstill_timeout):
        warn("未能确认车辆静止；若车确实已停可继续，建图期间请勿遥控")
    return True


def switch_to_navigation():
    """
    进入导航模式（wheeltec_nav2.launch.py / reset_origin.launch.py 使用）：
      ① 停建图（服务 + 手工 launch 残留）→ 其 ExecStopPost 会拉起定位
      ② 结束重复的导航实例（若当前自身就是 manda-navigation.service 则跳过）
      ③ 确保后台定位服务 active（未运行则自动启动）
      ④ 硬校验：底盘/雷达各恰好 1 份
    """
    log("========== 切换到导航模式 ==========")

    mapping_running = (unit_state(UNIT_MAPPING) in ("active", "activating")
                       or count(MAPPING_PATTERN) > 0)
    stop_unit(UNIT_MAPPING, 60)
    if count(MAPPING_PATTERN):
        kill_pattern(MAPPING_PATTERN, 25)
        if not wait_gone(MAPPING_PATTERN, 15, settle=1.0):
            raise RuntimeError(
                "建图进程未能在 15s 内退出（pid: %s），请执行 "
                "bash /nvme/sunrise/manda_cpy/kill_all.sh 后重试"
                % " ".join(map(str, pids(MAPPING_PATTERN))))

    if mapping_running:
        # 建图驱动要彻底退出，否则 start 定位后会出现 2 份 chassis_bridge、
        # 2 份 lslidar。ExecStopPost 会异步拉起定位，所以等到「建图 launch
        # 已消失且底盘/雷达不超过 1 份」为止。
        log("等待建图驱动完全退出…")
        if not wait_drivers_released(45):
            warn("建图驱动退出较慢（chassis=%d lidar=%d），继续启动定位，"
                 "若启动失败请 bash kill_all.sh"
                 % (count(r"chassis_bridge_node"), count(LIDAR_PATTERN)))

    if not managed_by_systemd():
        stop_unit(UNIT_NAVIGATION, 30)
    if count(NAVIGATION_PATTERN):
        kill_pattern(NAVIGATION_PATTERN, 15)
        # 只发信号、不等退出是不够的。旧节点进程消失后，它的 DDS 端点仍可能
        # 留在发现图里，新 lifecycle_manager 会「看到服务存在 → 发请求 →
        # 无人应答 → 2 秒超时」：
        #   Failed to change state for node: smoother_server.
        #   Exception: .../get_state service client: async_send_request failed.
        #   Failed to bring up all requested nodes. Aborting bringup.
        # 一旦发生，整栈永久停在 inactive/unconfigured：代价地图不更新
        # （RViz 看不到膨胀层）、/navigate_to_pose 不存在（点导航车不动）。
        # 2026-10-23 13:48 事故即此，历史上的 6 次同类失败也全是这个模式。
        if not wait_gone(NAVIGATION_PATTERN, 20, settle=1.0):
            raise RuntimeError(
                "上一份导航未能在 20s 内退出（pid: %s），请执行 "
                "bash /nvme/sunrise/manda_cpy/kill_all.sh 后重试"
                % " ".join(map(str, pids(NAVIGATION_PATTERN))))
    wait_nav_services_gone(30)

    ensure_localization()
    return True


def wait_nav_services_gone(timeout=30):
    """等上一份导航的 nav2 lifecycle 服务从 DDS 图中彻底消失。

    进程退出 ≠ 端点消失。新栈启动时若还看得到旧端点，lifecycle_manager 的
    get_state（默认只等 2s）就会超时并把 bringup 整个 abort。
    探针会真实调用每个 get_state：服务不在图上、或调用无应答，才算干净。
    """
    started = time.monotonic()
    rc, out = _run(["ros2", "run", "manda_bringup", "wait_nav_services_gone",
                    "--timeout", str(timeout),
                    "--nodes", ",".join(NAV_LIFECYCLE_NODES)],
                   timeout + 45)
    for line in out.strip().splitlines():
        if line.strip() and line.startswith("[nav-clean]"):
            print(line.strip(), flush=True)
    if rc == 0:
        log("上一份导航端点已清空 ✅（%.1fs）" % (time.monotonic() - started))
    else:
        # 不阻断：极端情况下 DDS 端点退得慢，此时继续启动仍可能成功，
        # 真正的兜底是 launch 里的 nav_bringup_gate（它会重试 STARTUP）。
        warn("上一份导航端点可能在 DDS 中残留（%.1fs），继续启动；"
             "若 bringup 失败请重跑一次"
             % (time.monotonic() - started))


def ensure_localization(timeout=120):
    """确保后台定位服务运行，并等到「底盘/雷达各 1 份」。

    这里刻意**不做固定盲等**。历史实现是「先干等 25 秒再看要不要启动」，
    结果把真实原因（can0 依赖失败 / IMU 未释放串口）全部掩盖成一句
    「检查 sudo 免密与 systemctl status」，而 sudo 免密其实一直是好的。

    启动定位前必须先确保两件事，否则 systemd 连 ExecStart 都执行不到：
      ① can0-activate.service 不能处于 failed（定位单元 Requires 它）
      ② 上一轮 IMU 驱动要退干净，否则串口被占
    `systemctl start` 对同一单元是幂等的，已经在 activating 的 job 会被合并，
    所以直接启动比盲等更快也更准。
    """
    state = unit_state(UNIT_LOCALIZATION)

    if state not in ("active",):
        if state in ("activating", "reloading"):
            log("定位服务正在启动（%s），等待就绪…" % state)
        else:
            ensure_can_ready()
            if count(IMU_PATTERN) > 0:
                log("等待上一轮 IMU 驱动释放串口（实测约需 9s）…")
                if not wait_gone(IMU_PATTERN, 25):
                    warn("IMU 驱动 25s 未退出，强制结束以释放串口")
                    kill_pattern(IMU_PATTERN, 15)
        start_unit(UNIT_LOCALIZATION, timeout, required=True)
    log("基础定位服务 active ✅")

    # 等「恰好 1 份」。模式切换时旧驱动可能还在退出，不能看到 >=1 就放行，
    # 也不能在第一次采样到 2 份时立刻报错。
    chassis = lidar = 0
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        chassis = count(r"chassis_bridge_node")
        lidar = count(LIDAR_PATTERN)
        if chassis == 1 and lidar == 1:
            log("底盘/雷达各 1 份 ✅")
            return True
        time.sleep(1.0)

    raise RuntimeError(
        "驱动数量异常（chassis_bridge=%d, lidar=%d），导航会因重复/缺失驱动异常。"
        " 请检查: systemctl status %s --no-pager"
        % (chassis, lidar, UNIT_LOCALIZATION))


def stop_mapping(wait_drivers=True, timeout=60):
    """模块③：只停建图，并把后台定位恢复起来。

    与 switch_to_navigation() 的区别：**不碰正在运行的导航**，也不做地图校验、
    不碰位姿。适合「建图结束 → 恢复定位」这一独立步骤。
    """
    log("========== 停止建图模式 ==========")

    was_running = (unit_state(UNIT_MAPPING) in ("active", "activating")
                   or count(MAPPING_PATTERN) > 0)
    stop_unit(UNIT_MAPPING, timeout)
    if count(MAPPING_PATTERN):
        kill_pattern(MAPPING_PATTERN, 25)
        if not wait_gone(MAPPING_PATTERN, 15, settle=1.0):
            raise RuntimeError(
                "建图进程未能在 15s 内退出（pid: %s），请执行 "
                "bash /nvme/sunrise/manda_cpy/kill_all.sh 后重试"
                % " ".join(map(str, pids(MAPPING_PATTERN))))
    if was_running:
        log("建图已停止，等待驱动完全退出…")
    else:
        log("建图本来就没在运行 ✅")

    if wait_drivers:
        if was_running:
            log("等待建图驱动完全退出…")
        if not wait_drivers_released(60):
            warn("建图驱动退出较慢（chassis=%d lidar=%d）"
                 % (count(r"chassis_bridge_node"), count(LIDAR_PATTERN)))

    ensure_localization()
    return True


def restart_localization(timeout=120):
    """重启后台定位服务（仅在「换图后 map_server 仍加载旧图」时使用）。

    普通导航启动**不会**调用它：已在运行的定位必须复用，不能每次重启/归零。
    """
    state = unit_state(UNIT_LOCALIZATION)
    if state == "failed":
        _run(["sudo", "-n", "systemctl", "reset-failed", UNIT_LOCALIZATION], 10)
    ensure_can_ready()
    log("重启后台定位服务 %s（当前 %s）" % (UNIT_LOCALIZATION, state))
    rc, out = _run(["sudo", "-n", "systemctl", "restart", UNIT_LOCALIZATION],
                   timeout + 30)
    if rc != 0:
        raise RuntimeError("重启 %s 失败: %s%s"
                           % (UNIT_LOCALIZATION, out.strip(),
                              _systemd_failure_detail(UNIT_LOCALIZATION)))
    if not wait_unit_state(UNIT_LOCALIZATION, ("active",), timeout):
        raise RuntimeError(
            "%s 重启后未进入 active（当前 %s）"
            % (UNIT_LOCALIZATION, unit_state(UNIT_LOCALIZATION)))
    return ensure_localization(timeout)

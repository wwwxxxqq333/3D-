#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
manda.py — 模块化入口（每个步骤一个独立模块，可单独运行、可单独重跑）

设计原则
========
1. **一个模块只做一件事**：不把「建图→存图→初始化→导航→航点」串成一条龙。
   每一步都能单独执行、单独验证、单独重试，失败也只影响这一步。
2. **模块之间只通过「状态」耦合**，不通过「调用链」耦合：
   模块启动前检查自己需要的前置状态，不满足就明确告诉你该跑哪个模块，
   而不是偷偷替别的模块干活。
3. **可重跑**：幂等。已经在目标状态的模块再跑一次不会破坏现场。

模块清单
========
    模块①  manda map start      启动建图（slam_toolbox）
    模块②  manda map save       保存地图 + 自动备份
    模块③  manda map stop       关闭建图 → 恢复后台定位
    模块④  manda init           初始化一次坐标（写位姿记忆）
    模块⑤  manda nav start      启动导航
    模块⑥  manda wp start       启动航点任务

辅助：
    manda loc start|stop|restart|status    单独操作后台定位
    manda status                           看当前处于哪个模块 + 下一步该跑什么

首次建图 / 换图：① → ② → ③ → ④ → ⑤ → ⑥
日常使用（同图、车没动）：⑤ → ⑥

耗时说明（不需要手动 sleep）
==========================
    map start   约 15~40s（要等旧定位和驱动完全退出）
    map save    约 1~5s（含自动备份）
    map stop    约 5~20s（等建图驱动退出、定位起来）
    init        约 20~60s（等 AMCL 用激光收敛并落盘）
    nav start   约 20~30s（先校验再起导航节点）
    wp start    取决于航点数量
"""

import argparse
import os
import shutil
import subprocess
import sys
import time

WORKSPACE = os.environ.get("WORKSPACE", "/nvme/sunrise/manda_cpy")
POSE_DIR = os.path.join(WORKSPACE, "runtime", "pose_memory")
MAP_BACKUP_DIR = os.path.join(WORKSPACE, "runtime", "maps")

RET_OK = 0
RET_FAIL = 1


# ---------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------
def log(message):
    print("[manda] %s" % message, flush=True)


def head(title):
    print("\n" + "=" * 60, flush=True)
    print(" %s" % title, flush=True)
    print("=" * 60, flush=True)


def fail(message, hint=None):
    print("\n❌ %s" % message, flush=True)
    if hint:
        for line in hint.strip().splitlines():
            print("   %s" % line, flush=True)
    return RET_FAIL


def next_step(module_name, command):
    print("\n👉 下一步：%s" % module_name, flush=True)
    print("   %s" % command, flush=True)


def _load_modes():
    from ament_index_python.packages import get_package_share_directory
    python_dir = os.path.join(get_package_share_directory("manda_bringup"),
                              "python")
    if python_dir not in sys.path:
        sys.path.insert(0, python_dir)
    import manda_modes
    return manda_modes


def _launch(command, args):
    """用与 setenv 无关的干净环境前台启动 ROS 命令（Ctrl+C 直接生效）。"""
    modes = _load_modes()
    env = modes.child_env()
    argv = [shutil.which("ros2") or "ros2"] + list(args)
    log("执行：%s" % " ".join(argv))
    os.execvpe(argv[0], argv, env)


def _pkg_share(name):
    """取包 share 目录（失败时抛 RuntimeError，便于上层给出可读提示）。"""
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(name)


def _run_capture(command, args, timeout=None):
    """执行并捕获输出，返回 (rc, 合并后的 stdout+stderr)。

    与 _run 的区别：_run 只返回退出码（用于不需要看输出的场景）。
    调用外部工具（ros2 service call / python 脚本）需要看输出判断成败时用本函数。
    注意：rc 来自子进程真实退出码，不是管道的。
    """
    modes = _load_modes()
    argv = list(args)
    # 与 _run 一致：默认按 ros2 子命令解释；显式以 python3/python 开头时原样执行
    if not (argv and os.path.basename(argv[0]) in ("python3", "python")):
        argv = [shutil.which("ros2") or "ros2"] + argv
    try:
        proc = subprocess.run(argv, env=modes.child_env(),
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              timeout=timeout)
        return proc.returncode, proc.stdout.decode("utf-8", "replace")
    except subprocess.TimeoutExpired as error:
        out = (error.output or b"").decode("utf-8", "replace")
        return 124, out + "\n[超时 %s s]" % timeout
    except OSError as error:
        return 127, "执行失败：%s" % error


def _run(command, args, timeout=None):
    modes = _load_modes()
    try:
        return subprocess.call(
            [shutil.which("ros2") or "ros2"] + list(args),
            env=modes.child_env(), timeout=timeout)
    except subprocess.TimeoutExpired:
        return 124
    except OSError as error:
        log("执行失败：%s" % error)
        return 127


def _file_snapshot(*paths):
    result = {}
    for path in paths:
        try:
            result[path] = os.path.getmtime(path)
        except OSError:
            result[path] = None
    return result


def map_prefix():
    """返回 map_saver 写入的前缀（解析符号链接，落在源码目录）。"""
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory("wheeltec_nav2")
    yaml_path = os.path.join(share, "map", "WHEELTEC.yaml")
    if os.path.islink(yaml_path):
        base = os.path.dirname(os.path.realpath(yaml_path))
    else:
        base = os.path.dirname(yaml_path)
    return os.path.join(base, "WHEELTEC")


def saved_pose():
    """读取位姿记忆，返回 (record, mtime) 或 (None, 0)。"""
    import json
    path = os.path.join(POSE_DIR, "last_pose.json")
    try:
        mtime = os.path.getmtime(path)
        with open(path, encoding="utf-8") as stream:
            record = json.load(stream)["record"]
        return record, mtime
    except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError):
        return None, 0.0


def newest_map_backup():
    try:
        names = [name for name in os.listdir(MAP_BACKUP_DIR)
                 if name.endswith(".yaml")]
    except OSError:
        return None
    if not names:
        return None
    path = max((os.path.join(MAP_BACKUP_DIR, name) for name in names),
               key=os.path.getmtime)
    return path


def _param_get(node_name, param, timeout=4.0):
    """读一个运行中节点的参数；失败返回 None（不抛异常，status 不该因它崩）。"""
    try:
        out = subprocess.run(
            ["ros2", "param", "get", node_name, param],
            capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return None
    if out.returncode != 0:
        return None
    return out.stdout.strip().split(":")[-1].strip()


def _stvl_readiness(nav_procs):
    """立体避障是否真的就绪 —— 与"雷达在线"是两件事，必须分开报。"""
    if nav_procs == 0:
        return "立体避障(STVL)    : 未就绪（导航未启动）"
    plugins = _param_get("/local_costmap/local_costmap", "plugins")
    if plugins is None:
        return "立体避障(STVL)    : 未知（读不到 local_costmap 参数）"
    if "stvl_layer" not in plugins:
        return ("立体避障(STVL)    : 未就绪（local_costmap.plugins=%s，"
                "没有 stvl_layer）" % plugins)
    # 注意：STVL 的每源参数（model_type / hFOV / vFOV）在 rclpy 侧
    # 只对插件内部可见，`ros2 param get stvl_layer.cloud.model_type`
    # 会返回 "Parameter not set"，因此这里不拿它当判据，
    # 只以插件是否挂载 + 话题是否在发布为准。
    return ("立体避障(STVL)    : 就绪（local_costmap 已挂 stvl_layer，"
            "点云源见 param_manda.yaml）")


def _running_map_size(timeout=8):
    """读运行中 /map 的规模，用于核对"实际加载的是不是选中的那张"。"""
    rc, out = _run_capture(None, ["topic", "echo", "/map", "--once",
                                  "--field", "info"], timeout)
    if rc != 0:
        return None
    import re
    w = re.search(r"width:\s*(\d+)", out)
    h = re.search(r"height:\s*(\d+)", out)
    r = re.search(r"resolution:\s*([\d\.]+)", out)
    ox = re.search(r"^\s*x:\s*(-?[\d\.]+)", out, re.M)
    oy = re.search(r"^\s*y:\s*(-?[\d\.]+)", out, re.M)
    if not (w and h and r):
        return None
    return ("%sx%s @%s origin=(%s,%s)"
            % (w.group(1), h.group(1), r.group(1),
               ox.group(1) if ox else "?", oy.group(1) if oy else "?"))


def _describe_map_group(map_yaml):
    """把地图组信息译成 status 里几行，区分普通 2D 图与三维地图组。

    只看同目录的 `<base>.meta.json`（airymap_group.py 产出）。
    没有 meta 就如实说"普通 2D 地图"，不猜。
    """
    if not map_yaml:
        return ["地图性质           : 未知（未配置地图）"]
    base = os.path.splitext(os.path.basename(map_yaml))[0]
    meta_path = os.path.join(os.path.dirname(map_yaml), base + ".meta.json")
    if not os.path.isfile(meta_path):
        return ["地图性质           : 普通 2D 地图（无三维地图组元数据）"]
    import json
    try:
        with open(meta_path, encoding="utf-8") as fh:
            meta = json.load(fh)
    except (OSError, ValueError):
        return ["地图性质           : 三维地图组（元数据损坏，无法读取）"]

    out = []
    nav2 = meta.get("nav2_map", {})
    proj = meta.get("projection", {})
    src = meta.get("source", {})
    created = meta.get("created", "?")
    out.append("地图性质           : 三维地图组（PCD + 2D 图 + 元数据），建于 %s"
               % created)
    if nav2.get("width"):
        out.append("地图规模           : %sx%s @%.3f m  占据 %s 格(%.2f%%)"
                   % (nav2.get("width"), nav2.get("height"),
                      nav2.get("resolution") or 0.0,
                      proj.get("occupied_cells", "?"),
                      100.0 * (proj.get("occupied_ratio") or 0.0)))
    zband = proj.get("z_band_m")
    if zband:
        out.append("三维投影高度带     : %s ~ %s m（格内 >=%s 点记占据）"
                   % (zband[0], zband[1],
                      proj.get("min_points_per_cell", "?")))
    ext = src.get("extrinsic_status", "")
    tl = src.get("extrinsic_T", "")
    out.append("雷达->IMU 外参     : %s（%s）%s"
               % (ext or "未知", tl or "?",
                  "  ⚠️ 未实测，地图含系统性偏移" if ext != "verified" else ""))
    # 静止测试图判定：元数据里车没动过（FAST-LIO 单次静止建图）
    if "airytest" in base.lower() or "static_test" in str(meta).lower():
        out.append("地图性质提醒       : ⚠️ 静止测试地图 —— 只覆盖车不动时"
                   "可见范围，禁止用于全场导航")
    return out


# ---------------------------------------------------------------
# 模块① 启动建图
# ---------------------------------------------------------------
def cmd_map_start(args):
    modes = _load_modes()
    three_d = getattr(args, "three_d", False)
    head("模块 ① / 6：启动建图%s" % ("（三维 FAST-LIO2）" if three_d else "（二维 slam_toolbox）"))
    log("地图文件：%s" % (modes.configured_map_file() or "（未配置）"))

    if not three_d:
        log("模式切换（停导航/停定位/清残留驱动）由 launch 内部完成，只在需要时执行")
        print(flush=True)
        _launch("map start", ["launch", "wheeltec_slam_toolbox",
                              "online_async_launch.py"] + args.extra)

    # ---- 三维建图：FAST-LIO2 ----
    # 与 2D 的区别：真正的三维点云地图（PCD），不是二维栅格。
    # 复用同一个 robot_base 硬件底座，不会重复启动驱动。
    #
    # ★ 2026-11-11 五轮：建图准入与导航准入分开。
    #   - 建图准入只查：雷达/原独立 IMU 有效、时间与逐点时间、外参有依据、
    #     采集条件（无导航、/cmd_vel 无发布者、车体停稳）。
    #   - **不查**定位质量与 3D 障碍层：旧地图 AMCL 对不上，是"该采新图"的
    #     理由，不是"不许采"的理由。
    #   检查在停定位之前做 ⇒ 此时雷达/IMU 由 manda-localization 供着，
    #   准入失败也不会把现场设备停掉。
    if not getattr(args, "skip_admission", False):
        log("建图准入检查（传感器 / 时间 / 外参 / 采集条件）…")
        cfg = os.path.join(
            _pkg_share("manda_3d_perception"), "config", "fastlio_airy.yaml")
        rc, out = _run_capture(
            "map admission",
            ["run", "manda_bringup", "wait_ready", "--mapping-admission",
             "--fastlio-config", cfg],
            timeout=120)
        print(out.rstrip(), flush=True)
        if rc != 0:
            return fail(
                "建图准入未通过（退出码 %d）。" % rc,
                "此时**没有**停掉任何服务，定位链路完好。\n"
                "处理完上面的问题后重跑：manda map start --3d\n"
                "确认是现场条件不满足时可加 --skip-admission 跳过"
                "（不建议，跳过将采出不可用地图）")
        log("建图准入通过 ✅")

    pcd = getattr(args, "pcd", None)
    if not pcd:
        stamp = __import__("datetime").datetime.now().strftime("%Y%m%d-%H%M%S")
        pcd = "/nvme/sunrise/manda_cpy/runtime/airy_maps/lio_%s.pcd" % stamp
        os.makedirs(os.path.dirname(pcd), exist_ok=True)
    log("PCD 输出：%s" % pcd)
    log("建图坐标：FAST-LIO camera_init"
        "（原点 = 建图起始时刻的 lio_body；与 EKF 的 odom_combined 是两棵独立树）")
    log("⚠ 外参未实测时该 PCD 不得当合格地图用于导航")
    print(flush=True)
    _launch("map start --3d", [
        "launch", "manda_3d_perception", "lio_mapping.launch.py",
        "pcd_path:=%s" % pcd,
    ] + args.extra)


# ---------------------------------------------------------------
# 模块② 保存地图
# ---------------------------------------------------------------
def cmd_map_save(args):
    modes = _load_modes()
    three_d = getattr(args, "three_d", False)

    if three_d:
        return _map_save_3d(args, modes)

    head("模块 ② / 6：保存地图")

    # 前置：确实在跑 SLAM。不在的话存出来的必然是空图/旧图。
    if not modes.pids(modes.MAPPING_PATTERN):
        return fail(
            "没有检测到正在运行的建图进程（slam_toolbox）。",
            "本模块只负责存图，不会替你启动建图。\n"
            "先执行：manda map start")

    prefix = map_prefix()
    log("保存目标：%s.yaml / .pgm" % prefix)
    if os.path.islink(os.path.join(
            os.path.dirname(prefix), "WHEELTEC.yaml")):  # pragma: no cover
        log("⚠️  警告：地图路径仍是符号链接，写入可能不生效")

    before = _file_snapshot(prefix + ".yaml", prefix + ".pgm")
    backup_before = newest_map_backup()
    backup_before_mtime = (os.path.getmtime(backup_before)
                           if backup_before else 0.0)
    print(flush=True)

    rc = _run("map save", ["launch", "wheeltec_nav2", "save_map.launch.py"],
              timeout=180)
    after = _file_snapshot(prefix + ".yaml", prefix + ".pgm")

    print(flush=True)
    head("保存结果")
    ok = True
    for path in (prefix + ".yaml", prefix + ".pgm"):
        name = os.path.basename(path)
        if after.get(path) is None:
            ok = False
            print("  ❌ 未生成 %s" % name, flush=True)
            continue
        size = os.path.getsize(path)
        if size <= 0:
            ok = False
            print("  ❌ %s 是空文件" % name, flush=True)
            continue
        changed = after[path] != before.get(path)
        print("  %s %s  %d 字节  修改时间 %s%s"
              % ("✅" if changed else "⚠️ ", name, size,
                 time.strftime("%F %T", time.localtime(after[path])),
                 "" if changed else "（本次未更新）"), flush=True)
        if not changed:
            ok = False

    backup_after = newest_map_backup()
    backup_mtime = os.path.getmtime(backup_after) if backup_after else 0.0
    if backup_after and backup_mtime > backup_before_mtime:
        print("  ✅ 已备份：%s" % backup_after, flush=True)
    else:
        print("  ⚠️  未发现新的备份文件（runtime/maps），请检查 backup_map.sh",
              flush=True)

    if rc != 0:
        return fail("map_saver 退出码 %d，地图可能未保存成功。" % rc,
                    "检查：ros2 launch wheeltec_nav2 save_map.launch.py")
    if not ok:
        return fail("地图文件没有按预期更新。",
                    "确认建图确实在跑、/map 有数据：manda status")

    print("\n✅ 地图已保存并备份", flush=True)
    next_step("模块③：关闭建图，恢复后台定位",
              "manda map stop")
    print("   （不要在存图前 Ctrl+C，否则可能只写了一半）", flush=True)
    return RET_OK


# ---------------------------------------------------------------
# 模块②（三维分支）保存统一地图组
# ---------------------------------------------------------------
def _bag_of_pcd(pcd_path):
    """由 PCD 路径推出建图时的 bag 目录（launch 里按 <pcd>_bag 命名）。"""
    if not pcd_path:
        return None
    cand = os.path.splitext(pcd_path)[0] + "_bag"
    return cand if os.path.isdir(cand) else None


def _bag_is_being_written(bag_dir):
    """bag 目录是否仍被 ros2 bag record 写着（此时不能读，可能只有半截数据）。"""
    try:
        out = subprocess.run(["pgrep", "-af", "bag record"],
                             capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.SubprocessError):
        return False
    for line in out.stdout.splitlines():
        if bag_dir in line:
            return True
    return False


def _map_save_3d(args, modes):
    """保存三维地图组。

    ★ 2026-11-11 六轮：主路径改为「逐帧 3D 占据」，不再用
      "融合 PCD + 单一 sensor_origin" 的空闲区算法（移动采集时会算错射线原点）。

    数据来源优先级：
      ① 建图时录的 bag（/cloud_registered + /Odometry 逐帧配对）
         → 每帧用 pos + R·T_L_I 算**雷达光心**做 3D 体素更新 → 按碰撞高度带出 2D
      ② 没有 bag 时退回融合 PCD（旧的单原点投影），并在元数据里标 method，
         明确它不是移动采集的合法结果
    """
    head("模块 ② / 6：保存三维地图组")

    # ---- 先确定要用哪份数据 ----
    bag = getattr(args, "bag", None)
    pcd = getattr(args, "pcd", None)

    # 从建图会话里找 bag（<pcd>_bag）
    if bag is None:
        import glob
        if pcd:
            bag = _bag_of_pcd(pcd)
        else:
            cands = sorted(glob.glob(
                "/nvme/sunrise/manda_cpy/runtime/**/*_bag", recursive=True),
                key=os.path.getmtime, reverse=True)
            for c in cands:
                if (os.path.isfile(os.path.join(c, "session.json"))
                        or os.path.isfile(c.rstrip("/") + ".session.json")
                        or os.path.isfile(os.path.join(c, "metadata.yaml"))):
                    bag = c
                    break
    if bag and _bag_is_being_written(bag):
        return fail(
            "bag 还在录制中：%s" % bag,
            "活着的 sqlite bag 只能读到半截数据，不能用来建图。\n"
            "正确顺序：\n"
            "  1) 先结束建图（在跑建的图终端按 Ctrl+C，或 manda map stop）\n"
            "  2) 再执行 manda map save --3d")
    if bag and not os.path.isdir(bag):
        bag = None

    stamp = __import__("datetime").datetime.now().strftime("%Y%m%d-%H%M%S")
    name = args.name or ("airy_" + stamp)
    root = "/nvme/sunrise/manda_cpy/runtime/airy_maps"
    out_dir = os.path.join(root, name)
    os.makedirs(out_dir, exist_ok=True)

    if bag:
        script = "/nvme/sunrise/manda_cpy/src/manda_3d_perception/scripts/airymap_bag.py"
        log("数据来源：bag（逐帧）%s" % bag)
        log("算法：每帧 3D 体素占据 → 按碰撞高度带投影（射线原点 = 雷达光心）")
        log("碰撞高度带（相对车体）：%.2f ~ %.2f m  ★ 需按实测整车最高点收敛"
            % (args.z_min, args.z_max))
        print(flush=True)
        rc, out = _run_capture(None, [
            "python3", script, "save",
            "--bag", bag,
            "--out-dir", out_dir,
            "--name", name,
            "--z-min", str(args.z_min),
            "--z-max", str(args.z_max),
            "--force",
        ], 1800)
        for line in out.strip().splitlines():
            print("  " + line, flush=True)
        if rc != 0:
            return fail("逐帧建图失败（exit=%d）。" % rc,
                        "上面的 ❌ 行是具体原因。\n"
                        "  常见：高度带相对 camera_init 算错、bag 帧数太少、"
                        "点云 frame 不是 camera_init。\n"
                        "  可先看：python3 %s info --bag %s" % (script, bag))
        print(flush=True)
        log("✅ 地图组已保存：%s" % out_dir)
        log("   二维：%s.yaml / .pgm（Nav2 可直接加载）" % name)
        log("   三维：%s.voxels.npz（体素占据，%.2f m）" % (name, 0.10))
        log("   元数据：%s.meta.json（含 start_pose 推导链）" % name)
        print(flush=True)
        log("下一步：")
        log("  查看：manda map list")
        log("  起始位姿的依据已写进 meta.json 的 start_pose 段；")
        log("  执行 manda init 时用其中的 base_footprint_in_camera_init。")
        return 0

    # ---------- 退回：融合 PCD（仅静态/无 bag 场景） ----------
    log("⚠ 没有找到建图 bag，退回融合 PCD 投影（单原点）")
    log("⚠ 该结果只适用于静止采集；移动采集的空闲区会算错，不得当正式图验收")

    if not modes.pids(r"fastlio_mapping"):
        return fail(
            "既没有 bag，FAST-LIO 也没在运行，无法取得点云。",
            "先执行 manda map start --3d（默认会录 bag），"
            "走完区域后再 manda map save --3d")
    log("调用 /map_save 服务，让 FAST-LIO 写出 PCD …")
    print(flush=True)
    rc, out = _run_capture(None, ["service", "call", "/map_save",
                                  "std_srvs/srv/Trigger"], 60)
    for line in out.strip().splitlines():
        print("  " + line.strip(), flush=True)
    if rc != 0:
        return fail("调用 /map_save 失败（exit=%d）。" % rc,
                    "排查：ros2 param get /laser_mapping publish.map_en")

    if pcd is None:
        import glob
        cands = sorted(glob.glob("/nvme/sunrise/manda_cpy/runtime/**/lio*.pcd",
                                 recursive=True),
                       key=os.path.getmtime, reverse=True)
        if not cands:
            return fail("没有找到 FAST-LIO 写出的 .pcd。",
                        "确认 pcd_save_en=true")
        pcd = cands[0]
        log("自动选用最新 PCD：%s" % pcd)
    if not os.path.isfile(pcd) or os.path.getsize(pcd) < 1024:
        return fail("PCD 不存在或为空：%s" % pcd)

    script = "/nvme/sunrise/manda_cpy/src/manda_bringup/scripts/airymap_group.py"
    log("生成二维导航图 + 元数据（融合 PCD，高度带 [%.2f, %.2f] m）…"
        % (args.z_min, args.z_max))
    print(flush=True)
    rc, out = _run_capture(None, [
        "python3", script, "save",
        "--pcd", pcd,
        "--out-dir", out_dir,
        "--name", name,
        "--z-min", str(args.z_min),
        "--z-max", str(args.z_max),
        "--force",
    ], 600)
    for line in out.strip().splitlines():
        print("  " + line.strip(), flush=True)
    if rc != 0:
        return fail("地图组生成失败（exit=%d）。" % rc,
                    "上面的 ❌ 行就是具体原因")
    print(flush=True)
    log("✅ 地图组已保存（method=PCD_PROJECT_LEGACY）：%s" % out_dir)
    log("⚠ 这是单原点投影，不满足移动采集要求；正式图请用 bag 路径")
    return 0


# ---------------------------------------------------------------
# 列出三维地图组
# ---------------------------------------------------------------
def cmd_map_list(args):
    head("三维地图组")
    script = "/nvme/sunrise/manda_cpy/src/manda_bringup/scripts/airymap_group.py"
    rc, out = _run_capture(None, ["python3", script, "list",
                                  "--root", "/nvme/sunrise/manda_cpy/runtime/airy_maps"], 60)
    for line in out.strip().splitlines():
        print("  " + line, flush=True)
    return rc


# ---------------------------------------------------------------
# 模块③ 关闭建图 → 恢复定位
# ---------------------------------------------------------------
def cmd_map_stop(args):
    modes = _load_modes()
    head("模块 ③ / 6：关闭建图，恢复后台定位")

    try:
        modes.stop_mapping()
    except Exception as error:
        return fail("停止建图失败：%s" % error,
                    "强制清理：bash %s/kill_all.sh" % WORKSPACE)

    state = modes.unit_state(modes.UNIT_LOCALIZATION)
    if state != "active":
        return fail("后台定位没有恢复（当前 %s）" % state,
                    "手动启动：manda loc start")

    # ★ 2026-11-11 九轮：打印**实际加载**的地图，避免"存了 A 图但定位加载 B 图"。
    #   configure 的地图（manda.env）与 /map 实际内容必须一致才对得上。
    cfg_map = modes.configured_map_file() or "（未配置）"
    running = _running_map_size()
    print("", flush=True)
    log("配置地图（manda.env）: %s" % os.path.basename(cfg_map))
    if running:
        log("运行中 /map       : %s" % running)
        ok_match, why_match = modes.verify_map(cfg_map, timeout=40)
        if ok_match:
            log("✅ 实际加载 = 配置地图")
        else:
            log("⚠️ 实际加载与配置不一致：%s" % why_match)
            log("   处理：sudo systemctl restart manda-localization")
    else:
        log("⚠️ 读不到运行中的 /map，无法核对加载的是哪张图")

    ok, reason = modes.wait_topics(90)
    if not ok:
        return fail("定位已启动，但传感器话题没有数据：%s" % reason,
                    "排查：manda status")

    # 位姿是否立即可用，取决于新图是否变化。
    # 换图后 pose_memory 会拒绝套用旧位姿（SAVED_MAP_OR_FRAME_MISMATCH），
    # 这是正确的保护，此时应当去跑模块④，而不是算本模块失败。
    ok, reason = modes.wait_ready(45)
    if ok:
        print("\n✅ 建图已关闭，后台定位已恢复，位姿有效（沿用上次记忆）",
              flush=True)
        next_step("模块⑤：启动导航", "manda nav start")
        print("   （同一张图、车没动过 → 不需要模块④）", flush=True)
        return RET_OK

    status = modes.pose_memory_status() or "未知"
    print("\n✅ 建图已关闭，后台定位已在运行", flush=True)
    print("   位姿待初始化（pose_memory 状态：%s）" % status, flush=True)
    if status in ("SAVED_MAP_OR_FRAME_MISMATCH", "WAIT_MAP",
                  "FIRST_USE_WAIT_MANUAL_INITIAL_POSE"):
        print("   原因：换图/首次使用 → 旧位姿不再适用，这是有意的保护。",
              flush=True)
    next_step("模块④：把车放回标记起点并对齐车头，然后初始化坐标",
              "manda init")
    return RET_OK


# ---------------------------------------------------------------
# 模块④ 初始化坐标
# ---------------------------------------------------------------
def cmd_init(args):
    """模块④：初始化坐标。

    ★ 2026-11-11 九轮：位姿来源的校验**不再写在这里**，而是统一由
      `manda_modes.resolve_initial_pose()` 提供，
      `reset_origin.launch.py` 也调用同一份 —— 两个入口行为一致。
      本函数只做两件事：
        ① 先问一次"要不要初始化"（用共用的 resolve），决定是否值得起 launch
        ② 把 map / x / y / yaw / from_map_start 原样传给原入口
    """
    modes = _load_modes()
    head("模块 ④ / 6：初始化坐标")

    map_yaml = modes.configured_map_file()
    raw = (args.x, args.y, args.yaw)
    choice = modes.resolve_initial_pose(
        map_yaml=map_yaml,
        x=(args.x if args.x is not None else None),
        y=(args.y if args.y is not None else None),
        yaw=(args.yaw if args.yaw is not None else None),
        from_map_start=bool(getattr(args, "from_map_start", False)))

    if choice["action"] == "noop":
        head("不需要重新初始化")
        for line in choice["why"]:
            print("  %s" % line, flush=True)
        print("", flush=True)
        next_step("模块⑤：启动导航", "manda nav start")
        return RET_OK
    if choice["action"] == "refuse":
        return fail(choice["why"][0],
                    "\n".join("  " + w for w in choice["why"][1:]))

    for line in choice["why"]:
        log(line)

    command = ["launch", "manda_bringup", "reset_origin.launch.py"]
    if map_yaml:
        command.append("map:=%s" % map_yaml)
    command.append("x:=%s" % choice["x"])
    command.append("y:=%s" % choice["y"])
    command.append("yaw:=%s" % choice["yaw"])
    print(flush=True)
    _launch("init", command)


# ---------------------------------------------------------------
# 模块⑤ 启动导航
# ---------------------------------------------------------------
def cmd_nav_start(args):
    modes = _load_modes()
    head("模块 ⑤ / 6：启动导航")

    state = modes.unit_state(modes.UNIT_LOCALIZATION)
    if state not in ("active",):
        log("后台定位未运行（%s），启动它（只启动，不初始化位姿）" % state)
        try:
            modes.ensure_localization()
        except Exception as error:
            return fail("后台定位启动失败：%s" % error,
                        "排查：manda loc status")

    if modes.pose_memory_ready():
        log("位姿记忆 READY ✅ 直接复用，不重置坐标")
    else:
        status = modes.pose_memory_status() or "未知"
        log("位姿记忆当前为 %s，导航会在就绪门控处停下并提示你初始化" % status)
        log("若因此失败，执行模块④：manda init")

    print(flush=True)
    _launch("nav start", ["launch", "wheeltec_nav2",
                          "wheeltec_nav2.launch.py"] + args.extra)


# ---------------------------------------------------------------
# 模块⑥ 启动航点
# ---------------------------------------------------------------
def cmd_wp_start(args):
    head("模块 ⑥ / 6：启动航点任务")
    command = ["launch", "waypoint_action_publisher",
               "waypoint_navigator.launch.py"]
    if args.file:
        command.append("waypoints_file:=%s" % args.file)
    print("前置：模块⑤ 已在另一个终端运行并处于 active", flush=True)
    print("本模块只发导航目标，不会启动或重启任何定位/导航节点。", flush=True)
    print("", flush=True)
    _launch("wp start", command)


# ---------------------------------------------------------------
# 一条命令：导航 + 航点
# ---------------------------------------------------------------
def cmd_run(args):
    """等价于 ⑤ ⑥ 两个终端，但启动顺序与就绪门控由 launch 内部保证。"""
    modes = _load_modes()
    head("一条命令：导航 + 就绪门控 + 航点任务")

    state = modes.unit_state(modes.UNIT_LOCALIZATION)
    if state not in ("active",):
        log("后台定位未运行（%s），launch 内部会自动启动它" % state)
    if modes.pose_memory_ready():
        log("位姿记忆 READY ✅ 沿用上次位姿")
    else:
        status = modes.pose_memory_status() or "未知"
        log("位姿记忆当前为 %s" % status)
        log("同图且车未移动时会自动恢复；否则导航会在就绪门控处停下并提示")
        log("需要重新定位时先执行：manda init")

    command = ["launch", "manda_bringup", "full_task.launch.py"]
    if args.file:
        command.append("waypoints_file:=%s" % args.file)
    if args.nav_only:
        command.append("start_waypoints:=false")
    print(flush=True)
    _launch("run", command + args.extra)


# ---------------------------------------------------------------
# 定位模块（独立操作）
# ---------------------------------------------------------------
def cmd_loc(args):
    modes = _load_modes()
    head("后台定位：%s" % args.action)

    if args.action == "status":
        state = modes.unit_state(modes.UNIT_LOCALIZATION)
        print("  manda-localization : %s" % state, flush=True)
        print("  chassis_bridge     : %d" % modes.count(r"chassis_bridge_node"),
              flush=True)
        print("  lidar              : %d" % modes.count(modes.LIDAR_PATTERN),
              flush=True)
        print("  pose_memory/status : %s"
              % (modes.pose_memory_status() or "未收到"), flush=True)
        return RET_OK

    if args.action == "start":
        try:
            modes.ensure_localization()
        except Exception as error:
            return fail("启动定位失败：%s" % error)
        ok, reason = modes.wait_topics(90)
        if not ok:
            return fail("定位已启动，但话题无数据：%s" % reason)
        print("\n✅ 后台定位已在运行（位姿由记忆自动恢复，不重置）", flush=True)
        return RET_OK

    if args.action == "stop":
        if not modes.stop_unit(modes.UNIT_LOCALIZATION, 60):
            return fail("停止定位失败")
        print("\n✅ 后台定位已停止", flush=True)
        print("   注意：建图/导航都无法在定位停止时正常工作", flush=True)
        return RET_OK

    try:
        modes.restart_localization()
    except Exception as error:
        return fail("重启定位失败：%s" % error)
    ok, reason = modes.wait_topics(90)
    if not ok:
        return fail("定位已重启，但话题无数据：%s" % reason)
    print("\n✅ 后台定位已重启并重新加载地图", flush=True)
    print("   位姿会自动从记忆恢复；换图后请执行：manda init", flush=True)
    return RET_OK


# ---------------------------------------------------------------
# 状态总览
# ---------------------------------------------------------------
def cmd_status(args):
    modes = _load_modes()
    head("manda 模块状态")

    domain = modes.desired_domain()
    env_domain = os.environ.get("ROS_DOMAIN_ID", "").strip()
    print("  ROS_DOMAIN_ID      : %s%s"
          % (domain,
             "" if not env_domain or env_domain == domain
             else "  ⚠️ 终端=%s（会被强制对齐）" % env_domain), flush=True)
    # 地图来源：明确 shell 环境变量与 manda.env 的优先关系
    env_map = os.environ.get("MANDA_MAP_FILE", "").strip()
    cfg_map = modes.configured_map_file()
    print("  地图文件           : %s" % (cfg_map or "（未配置）"), flush=True)
    if env_map and cfg_map and os.path.abspath(env_map) != os.path.abspath(cfg_map):
        print("  ⚠ shell 覆盖        : %s" % env_map, flush=True)
        print("                        （子进程已按 manda.env 强制为上面那个；"
              "请 unset MANDA_MAP_FILE 消除歧义）", flush=True)
    print("  地图来源           : %s"
          % ("manda.env（唯一权威）" if cfg_map else "未配置"), flush=True)
    running = _running_map_size()
    if running:
        print("  运行中 /map        : %s" % running, flush=True)
    # 地图性质：区分"带三维源的地图组"与普通 2D 图，避免把静止测试图
    # 当成全场导航图。依据是同目录 `<base>.meta.json`（airymap_group.py 生成）。
    map_desc = _describe_map_group(modes.configured_map_file())
    for line in map_desc:
        print("  %s" % line, flush=True)

    loc = modes.unit_state(modes.UNIT_LOCALIZATION)
    mapping = modes.unit_state(modes.UNIT_MAPPING)
    navigation = modes.unit_state(modes.UNIT_NAVIGATION)

    print("", flush=True)
    print("  manda-localization : %s" % loc, flush=True)
    print("  manda-mapping      : %s%s"
          % (mapping, "（服务）" if mapping == "active" else ""), flush=True)
    print("  manda-navigation   : %s" % navigation, flush=True)

    manual_mapping = modes.count(modes.MAPPING_PATTERN)
    nav_procs = modes.count(modes.NAVIGATION_PATTERN)
    chassis = modes.count(r"chassis_bridge_node")
    lidar = modes.count(modes.LIDAR_PATTERN)
    slam = modes.count(r"async_slam_toolbox_node|sync_slam_toolbox_node")

    print("", flush=True)
    print("  底盘驱动           : %d%s"
          % (chassis, "  ⚠️ 重复" if chassis > 1 else ""), flush=True)
    print("  雷达驱动           : %d%s"
          % (lidar, "  ⚠️ 重复" if lidar > 1 else ""), flush=True)
    print("  slam_toolbox       : %d" % slam, flush=True)
    print("  导航节点           : %d" % nav_procs, flush=True)
    if manual_mapping and mapping != "active":
        print("  ⚠️  检测到手工建图进程（未走服务）", flush=True)

    # ---- 立体避障就绪度（与"传感器在线"分开报）----
    print("  %s" % _stvl_readiness(nav_procs), flush=True)

    status = modes.pose_memory_status()
    ready = modes.pose_memory_ready()
    record, mtime = saved_pose()
    print("", flush=True)
    print("  pose_memory/status : %s" % (status or "未收到"), flush=True)
    print("  pose_memory/ready  : %s" % (ready, ), flush=True)
    if record:
        print("  已保存位姿         : x=%.3f y=%.3f yaw=%.1f°  (%s)"
              % (record["x"], record["y"], record["yaw"] * 57.2957795,
                 time.strftime("%F %T", time.localtime(mtime))), flush=True)
    else:
        print("  已保存位姿         : 无（需要初始化）", flush=True)

    backup = newest_map_backup()
    if backup:
        print("  最新地图备份       : %s (%s)"
              % (os.path.basename(backup),
                 time.strftime("%F %T", time.localtime(
                     os.path.getmtime(backup)))), flush=True)

    # ---- 当前处于哪个模块 / 下一步 ----
    print()
    if slam or mapping == "active":
        print("📍 当前：模块① 建图进行中", flush=True)
        next_step("建完图后：模块② 保存地图", "manda map save")
    elif nav_procs or navigation == "active":
        print("📍 当前：模块⑤ 导航运行中", flush=True)
        if ready:
            next_step("需要跑航点时：模块⑥", "manda wp start")
        else:
            next_step("位姿未就绪，先初始化：模块④", "manda init")
    elif loc == "active" and ready:
        print("📍 当前：定位常驻 + 位姿有效（没有导航在跑）", flush=True)
        next_step("模块⑤：启动导航", "manda nav start")
    elif loc == "active":
        print("📍 当前：定位常驻，位姿待初始化", flush=True)
        next_step("模块④：把车放回标记起点并对齐车头，然后初始化", "manda init")
    else:
        print("📍 当前：定位未运行", flush=True)
        next_step("模块① 建图，或模块 loc start 只启动定位",
                  "manda map start   /   manda loc start")
    return RET_OK


# ---------------------------------------------------------------
# 入口
# ---------------------------------------------------------------
def build_parser():
    parser = argparse.ArgumentParser(
        prog="manda",
        description="manda 模块化入口：每个步骤一个独立模块",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""模块顺序（首次建图 / 换图）：
  ① manda map start    启动建图
  ② manda map save     保存地图 + 备份
  ③ manda map stop     关闭建图、恢复后台定位
  ④ manda init         初始化坐标（默认 0,0,0）
  ⑤ manda nav start    启动导航
  ⑥ manda wp start     启动航点

日常使用（同一张图、车没动过）：
  一个终端：manda run          ← 导航 + 就绪门控 + 航点，一条命令
  或分两个终端：⑤ → ⑥

一条命令的附加用法：
  manda run --file /abs/x.json     指定航点文件
  manda run --nav-only             只起导航，不跑航点
  manda run multimode_dry_run:=true  只看多模式候选，不发速度
  （冒号等号形式的参数会原样透传给 full_task.launch.py）

辅助：
  manda status                     当前状态 + 下一步该跑什么
  manda loc start|stop|restart    单独操作后台定位
""")
    sub = parser.add_subparsers(dest="command")

    map_parser = sub.add_parser("map", help="建图三模块：start / save / stop")
    map_sub = map_parser.add_subparsers(dest="action", required=True)
    p = map_sub.add_parser("start", help="模块① 启动建图")
    p.add_argument("extra", nargs="*", help="透传给 slam 的启动参数")
    p.add_argument("--3d", dest="three_d", action="store_true",
                   help="三维建图（FAST-LIO2）代替 2D slam_toolbox")
    p.add_argument("--pcd", default=None,
                   help="--3d 时的 PCD 输出路径（默认 runtime/airy_maps/lio_<时间>.pcd）")
    p.add_argument("--skip-admission", dest="skip_admission",
                   action="store_true",
                   help="跳过 --3d 的建图准入检查（不建议：会采出不可用地图）")
    p.set_defaults(func=cmd_map_start)
    p = map_sub.add_parser("save", help="模块② 保存地图")
    p.add_argument("--3d", dest="three_d", action="store_true",
                   help="保存统一地图组（三维 PCD + 导航二维图 + 元数据）")
    p.add_argument("--name", default=None, help="地图组名（默认 airy_<时间>）")
    p.add_argument("--z-min", type=float, default=0.05,
                   help="碰撞高度下界（米，相对车体 base_footprint）")
    p.add_argument("--z-max", type=float, default=0.50,
                   help="碰撞高度上界（米，相对车体）★ 需按实测整车最高点收敛")
    p.add_argument("--bag", default=None,
                   help="建图时录的 bag 目录（默认由 PCD 路径推出 <pcd>_bag）")
    p.add_argument("--pcd", default=None, help="无 bag 时用于退回的 PCD 路径")
    p.set_defaults(func=cmd_map_save)
    p = map_sub.add_parser("stop", help="模块③ 关闭建图并恢复定位")
    p.set_defaults(func=cmd_map_stop)
    p = map_sub.add_parser("list", help="列出已保存的三维地图组")
    p.set_defaults(func=cmd_map_list)

    init_parser = sub.add_parser("init", help="模块④ 初始化坐标")
    init_parser.add_argument("--x", default=None)
    init_parser.add_argument("--y", default=None)
    init_parser.add_argument("--yaw", default=None, help="弧度，0=地图 +x")
    init_parser.add_argument("--from-map-start", dest="from_map_start",
                             action="store_true",
                             help="用地图组元数据记录的建图起始位姿初始化。"
                                  "★ 它表示「采集开始时车在哪」，只有当确认车"
                                  "就停在建图起点时才可用")
    init_parser.set_defaults(func=cmd_init)

    nav_parser = sub.add_parser("nav", help="模块⑤ 启动导航")
    nav_sub = nav_parser.add_subparsers(dest="action", required=True)
    p = nav_sub.add_parser("start", help="启动导航")
    p.add_argument("extra", nargs="*", help="透传给导航的启动参数")
    p.set_defaults(func=cmd_nav_start)

    wp_parser = sub.add_parser("wp", help="模块⑥ 启动航点")
    wp_sub = wp_parser.add_subparsers(dest="action", required=True)
    p = wp_sub.add_parser("start", help="启动航点任务")
    p.add_argument("--file", default=None, help="航点 JSON 绝对路径")
    p.set_defaults(func=cmd_wp_start)

    run_parser = sub.add_parser(
        "run", help="一条命令：导航 + 航点（等价 ⑤+⑥ 两个终端）")
    run_parser.add_argument("--file", default=None, help="航点 JSON 绝对路径")
    run_parser.add_argument("--nav-only", dest="nav_only", action="store_true",
                            help="只起导航，不启动航点任务")
    run_parser.add_argument("extra", nargs="*",
                            help="透传给 full_task.launch.py 的参数")
    run_parser.set_defaults(func=cmd_run)

    loc_parser = sub.add_parser("loc", help="单独操作后台定位")
    loc_parser.add_argument("action",
                            choices=("start", "stop", "restart", "status"))
    loc_parser.set_defaults(func=cmd_loc)

    status_parser = sub.add_parser("status", help="状态总览 + 下一步提示")
    status_parser.set_defaults(func=cmd_status)

    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not getattr(args, "func", None):
        parser.print_help()
        return RET_OK
    try:
        return args.func(args)
    except KeyboardInterrupt:
        print("\n[manda] 已中断（后台定位不受影响）", flush=True)
        return RET_FAIL
    except Exception as error:  # noqa: BLE001
        return fail("%s: %s" % (type(error).__name__, error),
                    "排查：manda status")


if __name__ == "__main__":
    sys.exit(main())

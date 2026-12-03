#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_group_save.py — 保存**当前**三维建图会话的地图组。

为什么单独一个脚本
==================
`save_map.launch.py mapping_mode:=3d` 要在**不关闭整个建图会话**的前提下：
  1. 有序结束 rosbag2 录制（等 metadata.yaml 落盘，否则读不到 bag）
  2. 用 airymap_bag.py 逐帧生成 完整三维 + 导航二维图 + 元数据
  3. 校验产物，只有全过才报告成功
这几步需要"等待 + 判断 + 非零退出"，用 launch 的 action 拼不出来（launch 的
ExecuteProcess 只能看退出码，做不了"等 metadata 出现再决定"）。

它**只做保存**：
  · 不碰定位服务（不停、不恢复）—— 那是模块③ `manda map stop` 的职责
  · 不启动/重启任何传感器或 LIO 节点
  · 失败不留下冒充完整地图的产物

退出码: 0 成功；2 会话/参数问题；3 录制收尾失败；4 生成失败；5 校验失败
"""
import glob
import json
import os
import signal
import subprocess
import sys
import time

WORKSPACE = "/nvme/sunrise/manda_cpy"
AIRYMAP_BAG = os.path.join(
    WORKSPACE, "src/manda_3d_perception/scripts/airymap_bag.py")
AIRYMAP_GROUP = os.path.join(
    WORKSPACE, "src/manda_3d_perception/scripts/airymap_group.py")
MAP_GROUP_ROOT = os.path.join(WORKSPACE, "runtime", "airy_maps")


def log(msg):
    print("[save-3d] %s" % msg, flush=True)


def fail(code, msg, hint=None):
    print("[save-3d] ❌ %s" % msg, file=sys.stderr, flush=True)
    if hint:
        for line in hint.splitlines():
            print("   " + line, file=sys.stderr, flush=True)
    return code


# --------------------------------------------------------------------------
# 当前会话
# --------------------------------------------------------------------------
def find_pointer(bag_dir=None):
    """定位"当前会话"。

    优先用建图会话启动时写下的 .current_session.json（唯一真相）；
    找不到才退回按目录搜索，但会**明确警告**这是猜测。
    """
    if bag_dir:
        cand = os.path.join(os.path.dirname(os.path.abspath(bag_dir)),
                            ".current_session.json")
        if os.path.isfile(cand):
            return cand, None
        return None, "指定的 bag 目录旁边没有 .current_session.json"

    cands = sorted(glob.glob(
        os.path.join(MAP_GROUP_ROOT, "**", ".current_session.json"),
        recursive=True), key=os.path.getmtime, reverse=True)
    if cands:
        return cands[0], None
    return None, "没有找到任何建图会话指针"


def recorder_pids(bag_dir):
    """找正在写这个 bag 目录的 ros2 bag record 进程。"""
    try:
        out = subprocess.run(["pgrep", "-af", "bag record"],
                             capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.SubprocessError):
        return []
    pids = []
    for line in out.stdout.splitlines():
        parts = line.split(None, 1)
        if len(parts) != 2 or bag_dir not in parts[1]:
            continue
        try:
            pids.append(int(parts[0]))
        except ValueError:
            continue
    return pids


def stop_recorder(bag_dir, timeout=30.0):
    """有序结束录制：SIGINT → 等 metadata.yaml → 必要时 SIGTERM。

    返回 (ok, message)。**只结束录制进程**，不动 LIO / 传感器 / 定位。
    """
    pids = recorder_pids(bag_dir)
    if not pids:
        if os.path.isfile(os.path.join(bag_dir, "metadata.yaml")):
            return True, "录制已结束（metadata.yaml 已在）"
        return False, "没找到录制进程，也没有 metadata.yaml"

    log("结束录制进程（%s），等数据库收尾…" % " ".join(map(str, pids)))
    for sig, wait in ((signal.SIGINT, timeout),
                      (signal.SIGTERM, 10.0),
                      (signal.SIGKILL, 5.0)):
        for pid in pids:
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        # 等进程消失 **且** metadata.yaml 出现
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            still = [p for p in pids if _alive(p)]
            meta = os.path.isfile(os.path.join(bag_dir, "metadata.yaml"))
            if not still and meta:
                return True, ("录制已有序结束（信号 %s，metadata.yaml 已落盘）"
                              % _signame(sig))
            time.sleep(0.2)
    return False, ("录制未能在超时内收尾（metadata.yaml=%s）"
                   % os.path.isfile(os.path.join(bag_dir, "metadata.yaml")))


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _signame(sig):
    return {signal.SIGINT: "SIGINT", signal.SIGTERM: "SIGTERM",
            signal.SIGKILL: "SIGKILL"}.get(sig, str(sig))


# --------------------------------------------------------------------------
# 命名与备份（沿用二维保存的老规矩：不覆盖、先备份）
# --------------------------------------------------------------------------
def newest_existing():
    try:
        names = [n for n in os.listdir(os.path.join(
            WORKSPACE, "runtime", "maps")) if n.endswith(".yaml")]
    except OSError:
        return None
    if not names:
        return None
    p = max((os.path.join(WORKSPACE, "runtime", "maps", n) for n in names),
            key=os.path.getmtime)
    return p


def main(argv):
    bag_arg = None
    name = None
    z_min, z_max = 0.05, 0.50
    force = False
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--bag" and i + 1 < len(argv):
            bag_arg = argv[i + 1]; i += 2
        elif a == "--name" and i + 1 < len(argv):
            name = argv[i + 1]; i += 2
        elif a == "--z-min" and i + 1 < len(argv):
            z_min = float(argv[i + 1]); i += 2
        elif a == "--z-max" and i + 1 < len(argv):
            z_max = float(argv[i + 1]); i += 2
        elif a == "--force":
            force = True; i += 1
        else:
            return fail(2, "未知参数：%s" % a)
        if not (a.startswith("--")):
            return fail(2, "未知参数：%s" % a)

    # ---- 1) 定位当前会话 ----
    ptr, why = find_pointer(bag_arg)
    if ptr is None:
        return fail(2, "找不到当前三维建图会话：%s" % why,
                    "确认建图还在跑：\n"
                    "  ros2 launch wheeltec_slam_toolbox online_async_launch.py "
                    "mapping_mode:=3d\n"
                    "该会话启动时会写 <bag目录旁>/.current_session.json")
    with open(ptr, encoding="utf-8") as fh:
        sess = json.load(fh)
    bag_dir = sess["bag_dir"]
    if bag_arg:
        bag_dir = os.path.abspath(bag_arg)
    if not os.path.isdir(bag_dir):
        return fail(2, "会话 bag 目录不存在：%s" % bag_dir)

    log("当前会话：%s（启动于 %s）" % (bag_dir, sess.get("started_at", "?")))

    # ---- 2) 有序结束录制（不动会话本体）----
    ok, msg = stop_recorder(bag_dir)
    log(msg)
    if not ok:
        return fail(3, "录制收尾失败，未生成地图", msg)

    # ---- 3) 命名：沿用原有地图命名/目录规则，不覆盖 ----
    stamp = time.strftime("%Y%m%d-%H%M%S")
    if not name:
        base = os.path.basename(bag_dir.rstrip("/"))
        name = ("%s_%s" % (base, stamp)).replace("-", "")
        name = name.replace("_bag", "")
    out_dir = os.path.join(MAP_GROUP_ROOT, name)
    if os.path.isdir(out_dir) and os.listdir(out_dir) and not force:
        return fail(2, "目标地图组已存在，拒绝覆盖：%s" % out_dir,
                    "换名字：--name <新名字>\n或确认要覆盖：加 --force")

    before_backup = newest_existing()

    # ---- 4) 生成完整三维 + 导航二维 ----
    cmd = [sys.executable, AIRYMAP_BAG, "save",
           "--bag", bag_dir, "--out-dir", out_dir, "--name", name,
           "--z-min", str(z_min), "--z-max", str(z_max)]
    if force:
        cmd.append("--force")
    log("生成地图组：%s" % " ".join(cmd))
    rc = subprocess.call(cmd)
    if rc != 0:
        return fail(4, "地图组生成失败（airymap_bag 退出码 %d）" % rc,
                    "上面的 ❌ 行是具体原因；失败产物已留在 %s，"
                    "不会出现在选图列表里" % out_dir)

    # ---- 5) 校验：全过才算成功 ----
    log("校验地图组 …")
    rc = subprocess.call([sys.executable, AIRYMAP_GROUP, "verify",
                          "--group-dir", out_dir])
    if rc != 0:
        return fail(5, "地图组校验未通过（退出码 %d）" % rc,
                    "该地图组**不得**用于导航；请检查上面的 ❌ 行")

    # ---- 6) 报告 ----
    after_backup = newest_existing()
    if after_backup and after_backup != before_backup:
        log("二维地图已按原规则备份：%s" % after_backup)

    print("", flush=True)
    log("✅ 地图保存成功（当前会话）：%s" % out_dir)
    for f in sorted(os.listdir(out_dir)):
        p = os.path.join(out_dir, f)
        if os.path.isfile(p):
            print("   %-34s %d B" % (f, os.path.getsize(p)), flush=True)
    print("", flush=True)
    log("选图（改 MANDA_MAP_FILE 后重启定位）：")
    log("  %s/src/manda_bringup/config/manda.env" % WORKSPACE)
    log("  → MANDA_MAP_FILE=%s/%s.yaml" % (out_dir, name))
    log("⚠ 录制已随本次保存结束；要继续采图请重新启动三维建图会话")
    log("⚠ 外参/整车高度未实测时，本图仍不得当正式导航图验收")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_bt_xml_plugin_names.py — 行为树 XML 与 plugin_lib_names 的交叉检查

为什么需要它
============
bt_navigator 只加载 plugin_lib_names 里列出的 .so。若 XML 用了某个节点名，
而它既不在 Nav2 默认清单里、也没在 manda 插件库里注册，运行期才会报
    Node not recognized: <名字>
而那时导航已经在跑。本测试在离线阶段把这件事查出来。

检查项
======
1. XML 里每个节点名，要么在 Nav2 的 BT 节点库里（plugin_lib_names 对应
   的 .so 文件存在于 /opt 或本工作区 install），要么是 manda 自定义节点；
2. manda 自定义节点（MandaHealthGate / MandaSafeRotate）必须出现在
   bt_plugins.xml 的声明里；
3. MandaSafeRotate 在 XML 中使用的端口，必须是该类 providedPorts() 里
   声明过的（防止拼错端口导致运行期异常）；
4. 60°/10° 起步阈值与 3 cm / 3° 终点容差确实落在
   controller_server.FollowPath / goal_checker 命名空间。

不启动任何节点、不发送目标。
"""

import os
import re
import subprocess
import sys

import pytest

import yaml

WS = "/nvme/sunrise/manda_cpy"
PARAM = os.path.join(WS, "src/wheeltec_robot_nav2/param/wheeltec_params/param_manda.yaml")
BT_XML = os.path.join(WS, "src/wheeltec_robot_nav2/behavior_trees/navigate_forward_backup.xml")
BT_PLUGIN_XML = os.path.join(WS, "src/manda_controller_plugins/plugins/bt_plugins.xml")

# BT.CPP 内置节点（BehaviorTreeFactory 构造时自动注册，不需要 .so）
BUILTIN_NODES = {
    "AlwaysSuccess", "AlwaysFailure", "Sequence", "Fallback", "Parallel",
    "ReactiveSequence", "ReactiveFallback", "Inverter", "ForceSuccess",
    "ForceFailure", "Repeat", "RetryUntilSuccessful", "PipelineSequence",
    "RoundRobin", "IfThenElse", "WhileDoElse", "SubTree", "SetBlackboard",
    "Script", "ScriptCondition", "Precondition", "Sleep", "Timeout",
}

# MandaSafeRotate::providedPorts() 的端口清单（与源码保持一致）
SAFE_ROTATE_PORTS = {
    "mode", "cmd_vel_topic", "costmap_topic", "global_frame",
    "robot_base_frame", "footprint", "spin_speed", "candidate_step_deg",
    "candidate_max_deg", "yaw_tolerance_deg", "timeout_sec",
    "no_motion_timeout_sec", "costmap_wait_sec", "costmap_stale_sec",
    "health_stale_sec", "recheck_sec", "mode_confirm_sec",
    "start_trigger_deg", "xy_tolerance", "require_plan_check",
    "plan_check_timeout_sec", "require_owner", "allow_degraded_owner",
    "timeout_pad_sec", "min_timeout_sec", "max_timeout_sec",
    "settle_sec", "stable_lin_vel", "stable_ang_vel", "odom_topic",
    "max_rotations_per_goal",
    "rotated_deg", "xy_err_m", "yaw_err_deg",
}

# MandaHealthGate::providedPorts()
HEALTH_GATE_PORTS = {"topic", "health_stale_ms", "require", "fail_open"}

# MandaNearBranchRouter::providedPorts()（与 near_branch_router.hpp 一致）
NEAR_ROUTER_PORTS = {
    "mode", "action_name", "max_dist_m", "pos_tol_m", "yaw_tol_deg",
    "timeout_sec", "allow_crab", "global_frame", "robot_base_frame",
    "server_wait_sec", "pose_wait_sec", "require_enable",
}

# XML 里出现的结构标签（不是 BT 节点）
STRUCT_TAGS = {"root", "BehaviorTree"}

MANDA_NODES = {"MandaHealthGate", "MandaSafeRotate",
               "MandaNearBranchRouter"}


def load_yaml(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def lib_exists(lib_name, search_dirs):
    """plugin_lib_names 的条目 → 对应的 .so 是否存在。"""
    for d in search_dirs:
        if os.path.exists(os.path.join(d, "lib%s.so" % lib_name)):
            return True
    return False


def parse_xml_nodes(text):
    """返回 [(节点名, {属性名: 属性值})]；先剔除 XML 注释。"""
    text = re.sub(r"<!--.*?-->", "", text, flags=re.S)
    out = []
    for m in re.finditer(r"<([A-Za-z_][A-Za-z0-9_]*)((?:\s+[^<>]*?)?)/?>", text):
        tag = m.group(1)
        if tag in STRUCT_TAGS:
            continue
        attrs = {}
        for am in re.finditer(r'([A-Za-z_][A-Za-z0-9_]*)\s*=\s*"([^"]*)"', m.group(2) or ""):
            attrs[am.group(1)] = am.group(2)
        out.append((tag, attrs))
    return out


def main():
    errors = []
    notes = []

    cfg = load_yaml(PARAM)
    bt_params = cfg["bt_navigator"]["ros__parameters"]
    plugin_libs = list(bt_params["plugin_lib_names"])
    bt_xml_path = bt_params["default_nav_to_pose_bt_xml"]

    # ---- 1) 库搜索路径 ----
    search_dirs = []
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(":"):
        if prefix:
            search_dirs.append(os.path.join(prefix, "lib"))
    search_dirs += ["/opt/ros/humble/lib"]
    # 直接跑 pytest（未 source install）时 AMENT_PREFIX_PATH 可能为空，
    # 这里补上本工作区的安装/构建目录，避免把"没 source"误判成"库缺失"。
    for base in (os.path.join(WS, "install"), os.path.join(WS, "build")):
        if not os.path.isdir(base):
            continue
        for name in os.listdir(base):
            libdir = os.path.join(base, name, "lib")
            if os.path.isdir(libdir):
                search_dirs.append(libdir)

    missing_libs = [lib for lib in plugin_libs
                    if not lib_exists(lib, search_dirs)]
    if missing_libs:
        errors.append("plugin_lib_names 中的库不存在: %s" % ", ".join(missing_libs))
    notes.append("plugin_lib_names 共 %d 项，全部可解析" % len(plugin_libs)
                 if not missing_libs else "")

    # ---- 2) XML 节点名 ----
    xml_text = open(BT_XML, encoding="utf-8").read()
    nodes = parse_xml_nodes(xml_text)
    used = sorted({n for n, _ in nodes})

    names = set(used)
    if "manda_bt_plugins" not in plugin_libs:
        errors.append("bt_navigator.plugin_lib_names 缺少 manda_bt_plugins")

    # 节点名 → 是否出现在某个已安装 .so 的字符串表里（BT 注册名是明文）
    strings_cache = {}

    def lib_defines_node(lib, node_name):
        path = None
        for d in search_dirs:
            cand = os.path.join(d, "lib%s.so" % lib)
            if os.path.exists(cand):
                path = cand
                break
        if path is None:
            return False
        if path not in strings_cache:
            try:
                out = subprocess.run(["strings", path], capture_output=True,
                                     text=True, timeout=60).stdout
            except Exception:  # noqa: BLE001
                out = ""
            strings_cache[path] = set(out.splitlines())
        return node_name in strings_cache[path]

    for n in used:
        if n in BUILTIN_NODES or n in MANDA_NODES:
            continue
        matched = any(lib_defines_node(lib, n) for lib in plugin_libs
                      if lib not in BUILTIN_NODES)
        if not matched:
            errors.append("XML 使用了未注册的节点: %s（plugin_lib_names 的 .so 里"
                          "找不到该注册名）" % n)

    # ---- 3) manda 节点必须在 bt_plugins.xml 中声明 ----
    decl = open(BT_PLUGIN_XML, encoding="utf-8").read()
    for n in MANDA_NODES:
        if 'name="%s"' % n not in decl:
            errors.append("bt_plugins.xml 未声明节点: %s" % n)
    for n in MANDA_NODES:
        if n not in used:
            notes.append("提示：XML 未使用 %s（可能被模板化）" % n)

    # ---- 4) MandaSafeRotate 端口检查 ----
    for tag, attrs in nodes:
        if tag == "MandaSafeRotate":
            for k in attrs:
                if k in ("name",):
                    continue
                if k not in SAFE_ROTATE_PORTS:
                    errors.append(
                        "MandaSafeRotate 使用了未声明的端口: %s（节点 %s）"
                        % (k, attrs.get("name", "?")))
        if tag == "MandaHealthGate":
            for k in attrs:
                if k in ("name",):
                    continue
                if k not in HEALTH_GATE_PORTS:
                    errors.append("MandaHealthGate 使用了未声明的端口: %s" % k)
        if tag == "MandaNearBranchRouter":
            for k in attrs:
                if k in ("name",):
                    continue
                if k not in NEAR_ROUTER_PORTS:
                    errors.append(
                        "MandaNearBranchRouter 使用了未声明的端口: %s（节点 %s）"
                        % (k, attrs.get("name", "?")))

    # ---- 5) 关键阈值落在正确命名空间 ----
    fp = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    gc = cfg["controller_server"]["ros__parameters"]["goal_checker"]

    if abs(float(fp["angular_dist_threshold"]) - 1.0472) > 1e-6:
        errors.append("FollowPath.angular_dist_threshold 不是 60°(1.0472)")
    if abs(float(fp["angular_disengage_threshold"]) - 0.1745) > 1e-6:
        errors.append("FollowPath.angular_disengage_threshold 不是 10°(0.1745)")
    if abs(float(fp["transform_tolerance"]) - 0.25) > 1e-9:
        errors.append("FollowPath.transform_tolerance 不是 0.25 s")
    if abs(float(gc["xy_goal_tolerance"]) - 0.03) > 1e-9:
        errors.append("goal_checker.xy_goal_tolerance 不是 0.03（最终 XY 3cm）")
    if abs(float(gc["yaw_goal_tolerance"]) - 0.05236) > 1e-6:
        errors.append("goal_checker.yaw_goal_tolerance 不是 3°(0.05236)")
    if fp.get("rotate_to_goal_heading", True) is not False:
        errors.append(
            "FollowPath.rotate_to_goal_heading 必须为 false（禁用 Shim 终点原地旋转）")

    # ---- 6) 行为树文件路径存在 ----
    if not os.path.exists(bt_xml_path):
        errors.append("default_nav_to_pose_bt_xml 指向的文件不存在: %s" % bt_xml_path)

    # ---- 输出 ----
    print("=== 行为树节点清单 ===")
    for n in used:
        kind = ("builtin" if n in BUILTIN_NODES
                else "manda" if n in MANDA_NODES else "nav2")
        print("  %-28s %s" % (n, kind))
    for note in notes:
        if note:
            print("[note] " + note)

    if errors:
        print("\n=== 失败项 ===")
        for e in errors:
            print("  ❌ " + e)
        return 1
    print("\n=== 全部检查通过 ===")
    return 0



# ============================================================
# 唯一旋转入口审计（静态）
# ============================================================
SRC_ROOT = os.path.join(WS, "src")

# 允许发布 /cmd_vel_spin 的文件（恢复/起步/终点旋转的唯一执行器）
CMD_VEL_SPIN_PUBLISHERS = {
    "src/manda_controller_plugins/src/safe_rotate_bt_node.cpp",
    "src/manda_multimode_navigation/src/leg_executor_node.cpp",   # 航点近距链
    # 桥只是声明参数名 cmd_vel_spin_topic，不产生旋转意图
    "src/turn_on_wheeltec_robot_01/src/manda_can_bridge.cpp",
}

# 允许申请 requested_mode=4（OWNER_SPIN）的文件
OWNER_SPIN_REQUESTERS = {
    "src/manda_controller_plugins/src/safe_rotate_bt_node.cpp",
    "src/manda_multimode_navigation/src/leg_executor_node.cpp",
}

# 允许"发纯旋转 wz"的文件（即可能产生原地旋转的地方）
PURE_ROTATION_EMITTERS = {
    "src/manda_controller_plugins/src/safe_rotate_bt_node.cpp",
    "src/manda_multimode_navigation/src/leg_executor_node.cpp",
    "src/waypoint_action_publisher/src/json_nav_action_publisher.cpp",
}


def _scan_sources(pattern, allow, errors, what):
    found = set()
    for root, _dirs, files in os.walk(SRC_ROOT):
        if "install" in root.split(os.sep) or "build" in root.split(os.sep):
            continue
        if "navigation2-humble" in root:
            continue
        for f in files:
            if not f.endswith((".cpp", ".hpp", ".h", ".py")):
                continue
            if f.startswith("test_") or "/test/" in os.path.join(root, f):
                continue   # 测试文件不算生产入口
            path = os.path.join(root, f)
            try:
                text = open(path, encoding="utf-8", errors="ignore").read()
            except OSError:
                continue
            if pattern in text:
                rel = os.path.relpath(path, WS)
                found.add(rel)
    extra = found - allow
    if extra:
        errors.append("%s 出现在未授权的文件: %s" % (what, ", ".join(sorted(extra))))
    return found


def audit_single_rotation_entry():
    """检查旋转入口是否唯一：发布 /cmd_vel_spin、申请 mode=4 的文件集合。"""
    errors = []
    spin = _scan_sources('"/cmd_vel_spin"', CMD_VEL_SPIN_PUBLISHERS, errors,
                         "cmd_vel_spin 话题")
    owner = _scan_sources("requested_mode = 4", OWNER_SPIN_REQUESTERS, errors,
                          "requested_mode=4")
    return errors, spin, owner

# ---- pytest 入口（colcon test 走这里）----
def test_behavior_tree_matches_plugins_and_params():
    """XML 节点名、端口名、关键阈值必须与插件声明和参数一致。"""
    assert main() == 0


def test_single_rotation_entry():
    """原地旋转的执行入口必须唯一：只有 MandaSafeRotate 与航点近距链。"""
    errors, spin, owner = audit_single_rotation_entry()
    print("发布 /cmd_vel_spin 的文件:", sorted(spin))
    print("申请 requested_mode=4 的文件:", sorted(owner))
    assert errors == [], "\n".join(errors)
    assert "src/manda_controller_plugins/src/safe_rotate_bt_node.cpp" in spin


if __name__ == "__main__":
    sys.exit(main())


# ---------------------------------------------------------------------------
# 2026-12-01：三模式统一入口的结构约束
# ---------------------------------------------------------------------------
def _bt_text():
    with open(BT_XML, encoding="utf-8") as f:
        return f.read()


def test_near_route_is_followed_by_precision_verify():
    """★ 蟹行成功后必须也走终点精度核验。

    要求原文：“GoalPrecisionVerify 位于所有模式完成后的公共流程，
    无论阿克曼、原地旋转还是蟹行，均执行最终位姿核验。”
    所以 route 分支必须被包在 Sequence 里、且同一 Sequence 内还有一个
    MandaSafeRotate mode="verify"；只是一颗裸的 route 节点会让蟹行绕过核验。
    """
    text = _bt_text()
    m = re.search(r'<Sequence\s+name="NearRouteThenVerify"\s*>(.*?)</Sequence>',
                  text, re.S)
    assert m, ("BT 顶层缺少 <Sequence name=\"NearRouteThenVerify\">："
               "蟹行分支必须被包在 Sequence 里，才能把终点核验串在同一条成功路径上")
    block = m.group(1)
    assert re.search(r'<MandaNearBranchRouter[^>]*mode="route"', block, re.S), \
        "NearRouteThenVerify 里缺少 MandaNearBranchRouter mode=route"
    assert re.search(r'<MandaSafeRotate[^>]*mode="verify"', block, re.S), \
        ("★ 近距离（蟹行）分支没有挂 verify 节点 —— "
         "蟹行会绕过 XY≤3cm / yaw≤3° 的最终核验")


def test_guard_precedes_original_navigation():
    """guard 必须位于原导航分支的最前面（阻断降级）。"""
    text = _bt_text()
    m = re.search(r'<Sequence\s+name="DoNavigation"\s*>(.*?)(?=<Sequence\s+name="|</Fallback>|</BehaviorTree>)',
                  text, re.S)
    assert m, "BT 缺少 <Sequence name=\"DoNavigation\">"
    block = m.group(1)
    # 取该 Sequence 的第一个子标签
    first = re.search(r'<([A-Za-z_][A-Za-z0-9_]*)', block.strip())
    assert first, "DoNavigation 为空"
    assert first.group(1) == "MandaNearBranchRouter", (
        "★ DoNavigation 的第一个子节点必须是 MandaNearBranchRouter(mode=guard)，"
        "否则近距分支硬失败后仍会降级去跑阿克曼")
    assert re.search(r'mode="guard"', block[:400], re.S), \
        "DoNavigation 首个 MandaNearBranchRouter 必须是 mode=\"guard\""


def test_no_near_route_bt_is_in_sync_and_has_no_router():
    """★ 同一航点段只允许一次近距分流。

    JSON 航点在每段开头已经用 runNearLeg() 判过一次。回退原导航时它会把
    NavigateToPose.goal.behavior_tree 指向航点专用变体，避免 BT 二次分流，
    并先从当前位姿尝试规划；规划失败后仍保留安全旋转恢复。

    这里同时校验两件事：
      ① 变体文件存在、且与主 BT 保持同步（由生成脚本比对，防手工漂移）
      ② 变体没有 mode="route" 和 mode="start" 节点，但保留 mode="recovery"
    """
    gen = os.path.join(WS, "tools", "gen_bt_no_near_route.py")
    no_route = os.path.join(
        WS, "src/wheeltec_robot_nav2/behavior_trees/navigate_no_near_route.xml")
    if not os.path.exists(gen):
        pytest.skip("缺少生成脚本 %s" % gen)
    if not os.path.exists(no_route):
        raise AssertionError(
            "缺少 %s —— 请运行 python3 tools/gen_bt_no_near_route.py"
            % os.path.basename(no_route))

    r = subprocess.run([sys.executable, gen, "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, (
        "无近距分流的 BT 变体与主 BT 不同步（手工改过？）:\n%s%s"
        % (r.stdout, r.stderr))

    with open(no_route, encoding="utf-8") as f:
        text = f.read()
    routers = re.findall(r"<MandaNearBranchRouter\b[^>]*>", text, re.S)
    route_modes = [t for t in routers if 'mode="route"' in t]
    assert not route_modes, (
        "★ 变体里仍有 MandaNearBranchRouter mode=\"route\" —— "
        "JSON 回退时会被二次分流")
    start_align = re.findall(
        r'<MandaSafeRotate\b[^>]*mode="start"[^>]*/?>', text, re.S)
    assert not start_align, (
        "航点变体不应在正常规划前执行固定阈值起步旋转；"
        "规划失败后仍由安全恢复分支决定是否旋转")
    assert re.search(r'<MandaSafeRotate\b[^>]*mode="recovery"', text, re.S), \
        "航点变体必须保留规划失败后的安全旋转恢复"
    # 主树必须仍带 route（RViz 入口依赖它）
    main_text = _bt_text()
    assert re.search(r'mode="route"', main_text), \
        "主 BT 缺少 mode=\"route\" —— RViz 单点目标不会走蟹行"

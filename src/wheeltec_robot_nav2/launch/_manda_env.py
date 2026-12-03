#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_manda_env.py — 启动文件的内部辅助模块（不是 launch 文件）

作用：从唯一配置源 manda.env 读取 ROS_DOMAIN_ID，并通过
SetEnvironmentVariable 强制下发给孩子进程。

为什么必须这么做
================
本工程定位是开机常驻的（systemd，默认使用 ROS 默认域 0）。若在另一个终端里
export ROS_DOMAIN_ID=其他值后启动导航，导航栈会加入别的域，而 EKF /
AMCL / map_server 都在域 42，于是：

  Invalid frame ID "odom_combined" passed to canTransform
  Timed out waiting for transform from base_footprint to odom_combined

并且 RViz 也看不到 /map。强制对齐后，只要配置源正确就不会再出现。

配置优先级：manda.env > 终端环境变量 ROS_DOMAIN_ID > 0（ROS 默认）
即：工程配置始终为准。终端里残留的 `export ROS_DOMAIN_ID=40`
（旧 wheeltec 文档里的写法）不会再让导航跑到别的域。
要换域请改 manda.env，而不是 export。
"""

import os

MANDA_ENV_FILE = os.environ.get(
    "MANDA_ENV_FILE",
    "/nvme/sunrise/manda_cpy/src/manda_bringup/config/manda.env")


def read_env_file(path=None):
    """极简 .env 读取，避免为 launch 引入额外依赖。"""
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
    """返回应当使用的 domain 字符串。manda.env 为准。"""
    configured = read_env_file().get("ROS_DOMAIN_ID", "").strip()
    if configured:
        return configured
    return os.environ.get("ROS_DOMAIN_ID", "").strip() or "42"


def domain_summary():
    """返回 (terminal_domain, forced_domain, mismatch) 供日志打印。"""
    terminal = os.environ.get("ROS_DOMAIN_ID", "").strip()
    forced = desired_domain()
    return terminal, forced, bool(terminal) and terminal != forced


def force_domain_actions():
    """生成用于 LaunchDescription 的动作列表。"""
    from launch.actions import LogInfo, SetEnvironmentVariable

    terminal, forced, mismatch = domain_summary()
    actions = [SetEnvironmentVariable("ROS_DOMAIN_ID", forced)]
    if mismatch:
        actions.append(LogInfo(msg=(
            "[manda] 警告: 终端 ROS_DOMAIN_ID=%s 与工程配置 %s 不一致，"
            "已强制使用 %s，否则导航看不到常驻定位（odom_combined/map 会缺失）"
            % (terminal, forced, forced))))
    elif forced == "0":
        actions.append(LogInfo(msg="[manda] ROS_DOMAIN_ID=0（ROS 默认域）"))
    else:
        actions.append(LogInfo(msg="[manda] ROS_DOMAIN_ID=%s" % forced))
    return actions

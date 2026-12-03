#!/bin/bash
# ================================================================
# manda-env.sh — 终端环境统一入口（用于 source，不要直接执行）
#
# 用法（每个新终端都执行一次）:
#   source /nvme/sunrise/manda_cpy/src/manda_bringup/scripts/manda-env.sh
#
# 等价于手工执行:
#   source /opt/ros/humble/setup.bash
#   source /nvme/sunrise/manda_cpy/install/setup.bash
#   export ROS_DOMAIN_ID=42
#   export ROS_LOCALHOST_ONLY=0
#
# 作用是保证终端与常驻定位服务使用同一个 ROS_DOMAIN_ID，
# 否则看不到 /map、/amcl_pose、/pose_memory 等话题。
# ================================================================

MANDA_WORKSPACE="${MANDA_WORKSPACE:-/nvme/sunrise/manda_cpy}"
MANDA_ROS_SETUP="${MANDA_ROS_SETUP:-/opt/ros/humble/setup.bash}"
MANDA_ENV_FILE="${MANDA_ENV_FILE:-$MANDA_WORKSPACE/src/manda_bringup/config/manda.env}"

if [ -f "$MANDA_ENV_FILE" ]; then
    # shellcheck disable=SC1090
    set -a
    . "$MANDA_ENV_FILE"
    set +a
else
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
    export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
fi

if [ -f "$MANDA_ROS_SETUP" ]; then
    # shellcheck disable=SC1090
    set +u
    source "$MANDA_ROS_SETUP"
    set -u
fi

if [ -f "$MANDA_WORKSPACE/install/setup.bash" ]; then
    # shellcheck disable=SC1090
    set +u
    source "$MANDA_WORKSPACE/install/setup.bash"
    set -u
fi

cd "$MANDA_WORKSPACE" 2>/dev/null || true

echo "[manda-env] workspace=$MANDA_WORKSPACE ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

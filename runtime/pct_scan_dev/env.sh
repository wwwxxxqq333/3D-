#!/usr/bin/env bash
# ============================================================================
# PCT / SCAN 隔离开发环境（只用于离线验证，不接生产控制链）
# ----------------------------------------------------------------------------
# 设计约束：
#   · 不覆盖 /opt/ros/humble，不升级系统 NumPy，不安装 deb 到系统
#   · GTSAM 4.2.0 来自 ros-humble-gtsam arm64 deb，dpkg -x 解到 deps/install，
#     未进入系统包数据库
#   · OSQP 1.0.0 从源码编译到 deps/install（qdldl 0.1.8 预取，构建期不联网）
#   · ROS_DOMAIN_ID 固定 77（生产是 42），避免误连生产节点
#   · 不发任何速度指令
#
# 用法： source runtime/pct_scan_dev/env.sh
# ============================================================================
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "必须 source，不能直接执行：source $0" >&2
  exit 2
fi

export PCT_SCAN_DEV_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
export PCT_SCAN_DEPS_ROOT="$PCT_SCAN_DEV_ROOT/deps/install"

# ---- 隔离 domain ----
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=0

set +u
source /opt/ros/humble/setup.bash

# ---- 第三方依赖前缀（GTSAM / OSQP）----
export GTSAM_DIR="$PCT_SCAN_DEPS_ROOT/gtsam-4.2/lib/cmake/GTSAM"
export osqp_DIR="$PCT_SCAN_DEPS_ROOT/osqp-1.0.0/lib/cmake/osqp"
export OSQP_DIR="$osqp_DIR"
export CMAKE_PREFIX_PATH="$PCT_SCAN_DEPS_ROOT/gtsam-4.2:$PCT_SCAN_DEPS_ROOT/osqp-1.0.0${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$PCT_SCAN_DEPS_ROOT/gtsam-4.2/lib/aarch64-linux-gnu:$PCT_SCAN_DEPS_ROOT/osqp-1.0.0/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

# ---- 隔离工作区（如果已构建）----
if [[ -f "$PCT_SCAN_DEV_ROOT/ws/install/setup.bash" ]]; then
  source "$PCT_SCAN_DEV_ROOT/ws/install/setup.bash"
fi
set -u

export PCT_SCAN_DEV_LOG="$PCT_SCAN_DEV_ROOT/logs"
mkdir -p "$PCT_SCAN_DEV_LOG"

echo "[pct-scan-dev] ROS_DOMAIN_ID=$ROS_DOMAIN_ID (生产=42)"
echo "[pct-scan-dev] GTSAM=$GTSAM_DIR"
echo "[pct-scan-dev] osqp=$osqp_DIR"

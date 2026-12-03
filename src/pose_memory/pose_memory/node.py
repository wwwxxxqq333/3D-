"""Map-pose persistence and one-shot AMCL initialization for ROS 2 Humble."""

import math
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.srv import SetInitialPose
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .storage import PoseStore, QualityGate, map_fingerprint, new_record


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_of(q):
    values = (q.x, q.y, q.z, q.w)
    norm = math.sqrt(sum(v * v for v in values))
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("invalid quaternion")
    x, y, z, w = (v / norm for v in values)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class PoseMemory(Node):
    def __init__(self):
        super().__init__("pose_memory")
        defaults = {
            "state_directory": "~/.ros/pose_memory",
            "save_period": 0.5, "cleanup_period": 60.0,
            "amcl_node": "/amcl", "pose_topic": "/amcl_pose",
            "initialpose_topic": "/initialpose",
            "scan_topic": "", "map_topic": "",
            "sensor_timeout": 2.0, "amcl_timeout": 3.0, "tf_timeout": 1.0,
            "max_position_stddev": 0.5, "max_yaw_stddev": 0.5,
            "confirmation_samples": 3,
            "restore_position_stddev": 0.15, "restore_yaw_stddev": 0.175,
            # ★ 2026-12-03：静止更新（/request_nomotion_update）必须仅在
            #   真的静止时发。现场一小时内发出 3600+ 次，绝大多数发生在
            #   车辆行驶中：AMCL 每次都要对所有粒子重算似然（白烧 CPU），
            #   而扫描与位姿时间不一致时还会把误差写进估计。
            "odom_topic": "/odom_wheel",
            "nomotion_max_speed": 0.02,
            "nomotion_max_yaw_rate": 0.03,
        }
        self.p = {name: self.declare_parameter(name, default).value
                  for name, default in defaults.items()}
        for name in ("save_period", "cleanup_period", "sensor_timeout", "amcl_timeout",
                     "tf_timeout", "max_position_stddev", "max_yaw_stddev",
                     "restore_position_stddev", "restore_yaw_stddev"):
            if not math.isfinite(self.p[name]) or self.p[name] <= 0:
                raise ValueError(name + " must be positive")
        if self.p["save_period"] < 0.1 or self.p["confirmation_samples"] < 2:
            raise ValueError("save_period >= 0.1 and confirmation_samples >= 2 required")
        self.store = PoseStore(self.p["state_directory"])
        self.saved, source, errors = self.store.load()
        for error in errors:
            self.get_logger().warning(error)
        if source:
            self.get_logger().info("Found saved pose: " + source)
        self.gate = QualityGate(self.p["confirmation_samples"],
                                self.p["max_position_stddev"], self.p["max_yaw_stddev"])
        self.map_id = None
        self.frames = None
        self.scan_ns = self.amcl_ns = self.seed_ns = 0
        self.covariance = None
        self.manual_pending = None
        self.live_pose_before_seed = False
        self.restore_attempted = False
        # 显式原点初始化（reset_origin.launch.py）会把它置位：
        # 期间禁止自动恢复旧记录、禁止沿用旧 READY，必须由新的 AMCL
        # 确认序列重新通过检查后才允许写盘。
        self.reset_pending = False
        self.seed_generation = 0
        self.active = False
        self.active_checked = 0.0
        self.last_save = self.last_cleanup = self.last_nomotion = 0.0
        # ★ 2026-12-03：底盘实测速度（判“是否真的静止”）
        self.odom_lin = 0.0
        self.odom_ang = 0.0
        self.odom_seen = 0.0
        self.nomotion_skipped = 0
        self.last_nomotion_skip_log = 0.0
        self.last_config = self.last_state_poll = 0.0
        self.config_future = self.state_future = self.nomotion_future = None
        self.restore_future = None
        self.restore_started = 0.0
        self.status = "STARTING"
        self.last_ready = None
        self.first_write = True
        self.last_save_warning = 0.0
        self.last_scan_reject = 0.0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, "/pose_memory/ready", durable)
        self.status_pub = self.create_publisher(String, "/pose_memory/status", durable)
        self.create_subscription(PoseWithCovarianceStamped, self.p["pose_topic"],
                                 self.on_pose, durable)
        self.create_subscription(Odometry, self.p["odom_topic"], self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, self.p["initialpose_topic"],
                                 self.on_manual_pose, QoSProfile(depth=10))
        amcl = "/" + self.p["amcl_node"].strip("/")
        self.namespace = amcl.rsplit("/", 1)[0]
        self.config_client = self.create_client(GetParameters, amcl + "/get_parameters")
        self.state_client = self.create_client(GetState, amcl + "/get_state")
        self.restore_client = self.create_client(SetInitialPose, self.topic("set_initial_pose"))
        self.nomotion_client = self.create_client(Empty, self.topic("request_nomotion_update"))
        self.create_service(Trigger, "/pose_memory/accept_current", self.accept_current)
        self.create_service(Trigger, "/pose_memory/prepare_reset_origin",
                            self.prepare_reset_origin)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.1, self.tick, clock=self.steady_clock)
        self.publish_state(False, "WAIT_AMCL_PARAMETERS")
        self.get_logger().info(
            f"save_period={self.p['save_period']}s, cleanup_period={self.p['cleanup_period']}s; "
            "latest + one backup only; this node sends no motion commands")

    def topic(self, name):
        return name if name.startswith("/") else self.namespace + "/" + name

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def fresh(self, value, limit, future=0.5):
        age = (self.now_ns() - value) / 1e9
        return value > 0 and -future <= age <= limit

    def publish_state(self, ready, status):
        if self.last_ready != ready or self.status != status:
            self.get_logger().info("State: " + status)
        self.last_ready, self.status = ready, status
        self.ready_pub.publish(Bool(data=ready))
        self.status_pub.publish(String(data=status))

    def poll_configuration(self, now):
        if self.config_future is not None:
            if self.config_future.done():
                future, self.config_future = self.config_future, None
                try:
                    values = future.result().values
                    if len(values) != 6 or any(v.type != 4 for v in values[:3]):
                        raise ValueError("AMCL frame parameters unavailable")
                    if values[3].type != 1 or any(v.type != 4 for v in values[4:]):
                        raise ValueError("AMCL initialization/topic parameters unavailable")
                    if values[3].bool_value:
                        self.publish_state(False, "CONFIG_CONFLICT_SET_INITIAL_POSE_TRUE")
                        self.get_logger().warning(
                            "Set amcl.set_initial_pose=false in the loaded YAML and restart; "
                            "automatic fixed-origin initialization conflicts with pose_memory")
                        return
                    self.frames = tuple(v.string_value.lstrip("/") for v in values[:3])
                    if not all(self.frames):
                        raise ValueError("empty AMCL frame name")
                    scan = self.p["scan_topic"] or self.topic(values[4].string_value)
                    map_topic = self.p["map_topic"] or self.topic(values[5].string_value)
                    self.create_subscription(LaserScan, scan, self.on_scan, qos_profile_sensor_data)
                    durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
                    self.create_subscription(OccupancyGrid, map_topic, self.on_map, durable)
                    self.get_logger().info(
                        f"Frames map/base/odom={self.frames}, scan={scan}, map={map_topic}")
                    if self.manual_pending is not None:
                        self.on_manual_pose(self.manual_pending)
                        self.manual_pending = None
                except Exception as error:
                    self.publish_state(False, "WAIT_AMCL_PARAMETERS")
                    self.get_logger().warning(str(error))
            elif now - self.last_config > 3.0:
                self.config_future.cancel()
                self.config_future = None
            return
        if now - self.last_config >= 3.0 and self.config_client.service_is_ready():
            request = GetParameters.Request()
            request.names = ["global_frame_id", "base_frame_id", "odom_frame_id",
                             "set_initial_pose", "scan_topic", "map_topic"]
            self.config_future = self.config_client.call_async(request)
            self.last_config = now

    def poll_lifecycle(self, now):
        if self.state_future is not None:
            if self.state_future.done():
                future, self.state_future = self.state_future, None
                try:
                    active = future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                    if self.active and not active:
                        self.gate.disarm()
                        self.restore_attempted = False
                        self.live_pose_before_seed = False
                        # 显式原点初始化期间不要重新加载磁盘旧记录，
                        # 否则 AMCL 重启后旧位姿会重新参与竞争。
                        if not self.reset_pending:
                            self.saved, _, _ = self.store.load()
                        self.amcl_ns = 0
                    self.active = active
                    self.active_checked = now
                except Exception:
                    self.active = False
            elif now - self.last_state_poll > 3.0:
                self.state_future.cancel()
                self.state_future = None
                self.active = False
            return
        if now - self.last_state_poll >= 1.0 and self.state_client.service_is_ready():
            self.state_future = self.state_client.call_async(GetState.Request())
            self.last_state_poll = now

    def on_scan(self, message):
        stamp = stamp_ns(message.header.stamp)
        # 同 ROS 域内若有 Gazebo 仿真/rosbag 回放，会额外发布一帧 /scan，
        # 其时间戳来自仿真时钟（可能只有几千秒）。若直接采信，scan_ns 会
        # 一直"过期"，pose_memory 永远停在 WAIT_FRESH_SCAN，导航被拒绝。
        # 这里只接受与本地墙钟接近的扫描，其余忽略并限流告警。
        now = self.now_ns()
        if abs(now - stamp) > 10_000_000_000:
            now_mono = time.monotonic()
            if now_mono - self.last_scan_reject >= 5.0:
                self.last_scan_reject = now_mono
                self.get_logger().warning(
                    "Ignoring /scan with non-wall-clock stamp (delta=%.1fs); "
                    "check for a Gazebo/rosbag publisher in the same ROS domain"
                    % ((stamp - now) / 1e9))
            return
        self.scan_ns = stamp

    def on_map(self, message):
        if message.header.frame_id.lstrip("/") != self.frames[0]:
            self.publish_state(False, "MAP_FRAME_MISMATCH")
            self.gate.disarm()
            self.map_id = None
            return
        p, q = message.info.origin.position, message.info.origin.orientation
        try:
            fingerprint = map_fingerprint(
                self.frames[0], message.info.width, message.info.height, message.info.resolution,
                (p.x, p.y, p.z, q.x, q.y, q.z, q.w), message.data)
        except ValueError as error:
            self.get_logger().error(str(error))
            self.map_id = None
            self.gate.disarm()
            return
        if self.map_id is not None and fingerprint != self.map_id:
            self.gate.disarm()
            self.restore_attempted = True  # in-session map changes require a new manual seed
            self.get_logger().warning("Map changed. Provide a correct new initial pose.")
        self.map_id = fingerprint

    def arm(self, seed_ns):
        self.seed_generation += 1
        previous = getattr(self, "restore_future", None)
        if previous is not None and not previous.done():
            previous.cancel()
        self.restore_future = None
        self.seed_ns = seed_ns
        self.amcl_ns = 0
        self.covariance = None
        self.gate.arm()
        self.restore_attempted = True
        self.publish_state(False, "WAIT_FRESH_AMCL_CONFIRMATION")

    def on_manual_pose(self, message):
        if self.frames is None:
            self.manual_pending = message
            return
        if message.header.frame_id.lstrip("/") != self.frames[0]:
            return
        try:
            yaw_of(message.pose.pose.orientation)
            if not all(math.isfinite(v) for v in (
                    message.pose.pose.position.x, message.pose.pose.position.y)):
                return
        except ValueError:
            return
        self.arm(self.now_ns())
        self.get_logger().info("Observed initialpose; waiting for fresh AMCL updates")

    def accept_current(self, request, response):
        del request
        if not self.active or self.map_id is None or not self.live_pose_before_seed:
            response.success = False
            response.message = "No existing AMCL localization to accept; use RViz initialpose"
            return response
        self.arm(self.now_ns())
        response.success = True
        response.message = "Current AMCL localization accepted; fresh confirmations still required"
        return response

    def prepare_reset_origin(self, request, response):
        """
        为「显式原点初始化」做准备：
          1) 丢弃内存中的旧记录，禁止自动恢复（旧位姿不允许再竞争）；
          2) 撤销旧 READY —— 解除 quality gate 武装，必须重新累计确认次数；
          3) 在收到新的初始位姿之前不写盘（gate.ready=False 时 save_pose 直接返回）。
        之后调用方发布 /initialpose，正常的 arm→确认→READY 流程会写上新记录。
        """
        del request
        if self.frames is None:
            response.success = False
            response.message = "AMCL parameters not ready yet; retry after localization is up"
            return response
        self.saved = None
        self.reset_pending = True
        self.restore_attempted = True
        self.live_pose_before_seed = False
        self.seed_ns = 0
        self.amcl_ns = 0
        self.covariance = None
        if self.restore_future is not None and not self.restore_future.done():
            self.restore_future.cancel()
        self.restore_future = None
        self.gate.disarm()
        self.publish_state(False, "WAIT_RESET_ORIGIN_SEED")
        self.get_logger().warning(
            "Explicit origin reset requested: saved pose dropped, auto-restore disabled; "
            "waiting for a new initial pose")
        response.success = True
        response.message = "Ready for explicit origin seed; old record ignored until new pose is validated"
        return response

    def on_pose(self, message):
        if self.frames is None or message.header.frame_id.lstrip("/") != self.frames[0]:
            return
        stamp = stamp_ns(message.header.stamp)
        if not self.fresh(stamp, self.p["amcl_timeout"]):
            return
        if not self.gate.armed:
            # A late-started memory node must not reset an already localized AMCL.
            self.live_pose_before_seed = True
            return
        if stamp <= self.seed_ns or stamp <= self.amcl_ns:
            return
        try:
            pose = message.pose.pose
            yaw = yaw_of(pose.orientation)
            # ============================================================
            # ★ 2026-12-01：退化协方差告警（**不改变判定**，只让问题可见）
            # ------------------------------------------------------------
            # QualityGate 用 AMCL 协方差判"位姿是否可信"，阈值
            # max_position_stddev=0.5 / max_yaw_stddev=0.5。
            # 现场实测 /amcl_pose 的协方差是 **浮点零**（xx≈-1.9e-13,
            # yy≈1.3e-15, yaw≈1.3e-15）⇒ 0 < 0.5 恒成立 ⇒ 本门必然通过。
            # 但同一时刻按扫描-地图残差算，位姿实际偏了 0.29 m / 5°
            # （nav_bringup_gate 因此拒绝启动）。
            # 也就是说「协方差≈0」并不代表"高置信"，而是"AMCL 没给出
            # 可用的不确定性信息"，把它当确定性使用是错的。
            # 这里只在检测到退化时报一次警，避免与 nav_bringup_gate
            # 的结论互相矛盾却无人察觉。
            # ============================================================
            cov = message.pose.covariance
            degenerate = (
                len(cov) >= 36 and
                max(abs(cov[0]), abs(cov[7]), abs(cov[35])) < 1e-9)
            if degenerate and not getattr(self, "_cov_degenerate_warned", False):
                self._cov_degenerate_warned = True
                self.get_logger().warning(
                    "AMCL 协方差近乎为零（xx=%.1e yy=%.1e yaw=%.1e）："
                    "quality gate 的实际判别力已失效（0 恒小于阈值 %.2f）。"
                    "位姿是否可信请以 nav_bringup_gate 的扫描-地图残差为准；"
                    "若准入被拒，运行 python3 tools/diag_fit_peak.py 可给出"
                    "应重新初始化的位姿。"
                    % (cov[0], cov[7], cov[35], self.p["max_position_stddev"]))
            elif not degenerate:
                self._cov_degenerate_warned = False
            self.gate.observe(pose.position.x, pose.position.y, yaw, cov)
            self.amcl_ns = stamp
            self.covariance = list(message.pose.covariance)
        except (ValueError, TypeError):
            self.gate.reset()

    def checked_transform(self, target, source):
        transform = self.tf.lookup_transform(target, source, Time())
        if not self.fresh(stamp_ns(transform.header.stamp), self.p["tf_timeout"], future=2.0):
            raise ValueError("stale TF " + target + " -> " + source)
        return transform

    def attempt_restore(self, now):
        if self.reset_pending:
            self.publish_state(False, "WAIT_RESET_ORIGIN_SEED")
            return
        if self.live_pose_before_seed:
            self.publish_state(False, "EXISTING_AMCL_POSE_USE_ACCEPT_CURRENT")
            return
        if self.restore_attempted:
            self.publish_state(False, "WAIT_MANUAL_INITIAL_POSE")
            return
        if self.saved is None:
            self.publish_state(False, "FIRST_USE_WAIT_MANUAL_INITIAL_POSE")
            return
        if (self.saved["map_sha256"] != self.map_id or
                (self.saved["map_frame"], self.saved["base_frame"]) != self.frames[:2]):
            self.restore_attempted = True
            self.publish_state(False, "SAVED_MAP_OR_FRAME_MISMATCH")
            self.get_logger().warning("Saved pose belongs to another map/frame; not restored")
            return
        if not self.restore_client.service_is_ready():
            self.publish_state(False, "WAIT_SET_INITIAL_POSE_SERVICE")
            return
        try:
            self.checked_transform(self.frames[2], self.frames[1])
        except (TransformException, ValueError):
            self.publish_state(False, "WAIT_ODOM_TF")
            return
        request = SetInitialPose.Request()
        request.pose.header.frame_id = self.frames[0]
        request.pose.header.stamp = self.get_clock().now().to_msg()
        pose = request.pose.pose.pose
        pose.position.x, pose.position.y = self.saved["x"], self.saved["y"]
        pose.orientation.z = math.sin(self.saved["yaw"] / 2)
        pose.orientation.w = math.cos(self.saved["yaw"] / 2)
        covariance = list(self.saved["covariance"])
        for index in (0, 7):
            covariance[index] = max(covariance[index], self.p["restore_position_stddev"] ** 2)
        covariance[35] = max(covariance[35], self.p["restore_yaw_stddev"] ** 2)
        request.pose.pose.covariance = covariance
        self.arm(stamp_ns(request.pose.header.stamp))
        self.restore_started = now
        generation = self.seed_generation
        self.restore_future = self.restore_client.call_async(request)

        def acknowledged(future):
            if generation != self.seed_generation:
                return
            try:
                future.result()
                self.get_logger().info("Saved initial pose submitted once; waiting for laser updates")
            except Exception as error:
                self.gate.disarm()
                self.get_logger().error("Initial pose request failed: " + str(error))
        self.restore_future.add_done_callback(acknowledged)

    def request_update(self, now):
        if self.nomotion_future is not None:
            if self.nomotion_future.done():
                try:
                    self.nomotion_future.result()
                except Exception:
                    pass
                self.nomotion_future = None
            elif now - self.last_nomotion > 3.0:
                self.nomotion_future.cancel()
                self.nomotion_future = None
        if not self.nomotion_allowed(now):
            # ★ 2026-12-03：运动中不得请求静止更新（见 nomotion_allowed）
            self.nomotion_skipped += 1
            if now - self.last_nomotion_skip_log >= 30.0:
                self.last_nomotion_skip_log = now
                self.get_logger().info(
                    "Skip /request_nomotion_update while moving "
                    "(v=%.3f m/s, w=%.3f rad/s, skipped %d times)"
                    % (self.odom_lin, self.odom_ang, self.nomotion_skipped))
            return
        if (self.nomotion_future is None and now - self.last_nomotion >= 1.0
                and self.nomotion_client.service_is_ready()):
            self.nomotion_future = self.nomotion_client.call_async(Empty.Request())
            self.last_nomotion = now

    def on_odom(self, message):
        """记录底盘实测速度（只用于判断“是否静止”，不参与任何写盘）。"""
        twist = message.twist.twist
        self.odom_lin = math.hypot(twist.linear.x, twist.linear.y)
        self.odom_ang = abs(twist.angular.z)
        self.odom_seen = time.monotonic()

    def nomotion_allowed(self, now):
        """运动中禁止请求 AMCL 静止更新。

        判据：轮速新鲜 ⇒ 看实测速度；轮速不可用 ⇒ **保守放行**（保持旧行为）。
        不能让“拿不到速度”变成“永不请求”——那会让 READY 永远等不到，
        等于用一个新的卡死换掉一个 CPU 浪费。
        """
        if self.odom_seen <= 0.0:
            return True
        if now - self.odom_seen > self.p.get("sensor_timeout", 2.0):
            return True
        return (self.odom_lin <= self.p.get("nomotion_max_speed", 0.02)
                and self.odom_ang <= self.p.get("nomotion_max_yaw_rate", 0.03))

    def save_pose(self, force=False):
        now = time.monotonic()
        if (not self.active or now - self.active_checked > 3.0 or not self.gate.ready
                or not self.map_id or self.covariance is None
                or not self.fresh(self.scan_ns, self.p["sensor_timeout"])
                or not self.fresh(self.amcl_ns, self.p["amcl_timeout"])):
            return False
        try:
            self.checked_transform(self.frames[2], self.frames[1])
            transform = self.checked_transform(self.frames[0], self.frames[1])
            t = transform.transform
            record = new_record(self.map_id, self.frames[0], self.frames[1],
                                t.translation.x, t.translation.y, yaw_of(t.rotation),
                                self.covariance, stamp_ns(transform.header.stamp), self.amcl_ns)
            if force or now - self.last_save >= self.p["save_period"]:
                self.store.save(record)
                self.last_save = now
                if self.first_write:
                    self.first_write = False
                    self.get_logger().info("First valid pose committed to disk")
            return True
        except (TransformException, ValueError, OSError) as error:
            if now - self.last_save_warning >= 5.0:
                self.get_logger().warning(str(error))
                self.last_save_warning = now
            return False

    def tick(self):
        now = time.monotonic()
        if now - self.last_cleanup >= self.p["cleanup_period"]:
            try:
                removed = self.store.cleanup()
                if removed:
                    self.get_logger().info(f"Removed {removed} obsolete pose files")
            except OSError as error:
                self.get_logger().warning("Pose cleanup failed: " + str(error))
            self.last_cleanup = now
        if self.frames is None:
            self.poll_configuration(now)
            return
        self.poll_lifecycle(now)
        if not self.active or now - self.active_checked > 3.0:
            self.publish_state(False, "WAIT_ACTIVE_AMCL")
            return
        if self.map_id is None:
            self.publish_state(False, "WAIT_MAP")
            return
        if not self.fresh(self.scan_ns, self.p["sensor_timeout"]):
            self.gate.reset()
            self.publish_state(False, "WAIT_FRESH_SCAN")
            return
        if not self.gate.armed:
            self.attempt_restore(now)
            return
        if self.restore_future is not None and not self.restore_future.done():
            if now - self.restore_started > 5.0:
                self.restore_future.cancel()
                self.gate.disarm()
                self.publish_state(False, "RESTORE_TIMEOUT_WAIT_MANUAL_INITIAL_POSE")
            return
        self.request_update(now)
        if self.amcl_ns and not self.fresh(self.amcl_ns, self.p["amcl_timeout"]):
            self.gate.reset()
        valid = self.save_pose()
        if valid and self.reset_pending:
            # 新的定位结果已经通过全部检查并落盘，显式原点初始化到此完成。
            self.reset_pending = False
            self.get_logger().info(
                "Explicit origin reset complete: new pose validated and saved")
        self.publish_state(valid, "READY" if valid else "WAIT_VALID_LOCALIZATION")


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopped = False

    def stop(signum, frame):
        nonlocal stopped
        del signum, frame
        stopped = True

    previous = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = PoseMemory()
        while rclpy.ok() and not stopped:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.save_pose(force=True)
            finally:
                node.store.close()
                node.destroy_node()
        for s, handler in previous.items():
            signal.signal(s, handler)
        if rclpy.ok():
            rclpy.shutdown()

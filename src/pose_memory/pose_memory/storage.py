"""Bounded, crash-resistant pose storage. This module has no ROS dependency."""

import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time


def encoded(value):
    """规范紧凑编码（canonical）。

    只用于计算 SHA256：地图指纹和记录校验和都基于它。
    必须保持"同一数据 -> 同一字节序列"，不要改分隔符或排序，
    否则已保存的记录会被判定为校验和不符。
    """
    return json.dumps(value, sort_keys=True, separators=(",", ":"),
                      allow_nan=False).encode("utf-8")


def pretty(value):
    """人类可读的多行缩进编码，用于写入磁盘文件。

    与 encoded() 分离的原因：文件排版可以随时变，但校验和所用的
    规范编码必须稳定，这样旧文件也能继续通过校验。
    """
    return (json.dumps(value, sort_keys=True, indent=2, ensure_ascii=False,
                       allow_nan=False) + "\n").encode("utf-8")


# 小于该值的协方差分量视为数值零（AMCL 静止时会出现 -1e-17 级浮点噪声）。
COVARIANCE_TOLERANCE = 1e-9


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def validate_covariance(values):
    if len(values) != 36 or not all(math.isfinite(v) for v in values):
        raise ValueError("covariance must contain 36 finite values")
    # AMCL 在粒子全部重合时（静止 + nomotion update）会输出 -1e-17 量级的
    # 浮点噪声。这属于数值零，不是"负方差"；只有超出容差才算非法。
    indices = (0, 1, 5)
    m = [[float(values[r * 6 + c]) for c in indices] for r in indices]
    for i in range(3):
        for j in range(3):
            if abs(m[i][j]) <= COVARIANCE_TOLERANCE:
                m[i][j] = 0.0
    if any(m[i][i] < 0 for i in range(3)):
        raise ValueError("negative covariance")
    if any(abs(m[i][j] - m[j][i]) > 1e-7 for i in range(3) for j in range(3)):
        raise ValueError("asymmetric covariance")
    if any(m[i][i] * m[j][j] - m[i][j] ** 2 < -1e-10
           for i in range(3) for j in range(i + 1, 3)):
        raise ValueError("covariance is not positive semidefinite")
    a, b, c = m[0]
    d, e = m[1][1:]
    f = m[2][2]
    if a * d * f + 2 * b * c * e - a * e * e - d * c * c - f * b * b < -1e-10:
        raise ValueError("covariance is not positive semidefinite")


def validate_record(record):
    if not isinstance(record, dict):
        raise ValueError("pose record must be an object")
    if record.get("schema") != 1:
        raise ValueError("unsupported pose record")
    for key in ("map_frame", "base_frame", "map_sha256"):
        if not isinstance(record.get(key), str) or not record[key]:
            raise ValueError("missing " + key)
    if len(record["map_sha256"]) != 64 or any(
            c not in "0123456789abcdef" for c in record["map_sha256"]):
        raise ValueError("bad map fingerprint")
    for key in ("saved_at_ns", "pose_stamp_ns", "amcl_stamp_ns"):
        if type(record.get(key)) is not int or record[key] <= 0:
            raise ValueError("invalid " + key)
    for key in ("x", "y", "yaw"):
        if not isinstance(record.get(key), (int, float)) or not math.isfinite(record[key]):
            raise ValueError("invalid " + key)
    validate_covariance(record["covariance"])


def map_fingerprint(frame, width, height, resolution, origin, cells):
    """Ignore map load/publish timestamps; include map geometry and occupancy."""
    if width <= 0 or height <= 0 or len(cells) != width * height:
        raise ValueError("invalid map dimensions")
    if resolution <= 0 or not all(math.isfinite(v) for v in [resolution, *origin]):
        raise ValueError("invalid map geometry")
    h = hashlib.sha256(encoded([frame, width, height, resolution, list(origin)]))
    h.update(bytes((int(v) & 255) for v in cells))
    return h.hexdigest()


class PoseStore:
    """One latest record + one previous record. Never append pose history."""

    def __init__(self, directory):
        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.latest = self.directory / "last_pose.json"
        self.backup = self.directory / "last_pose.backup.json"
        self.lock = open(self.directory / ".pose_memory.lock", "a+b")
        try:
            fcntl.flock(self.lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.lock.close()
            raise RuntimeError("another pose_memory process owns this directory")
        self.cleanup()

    def close(self):
        if not self.lock.closed:
            fcntl.flock(self.lock.fileno(), fcntl.LOCK_UN)
            self.lock.close()

    # 顶层的说明字段：不参与校验和计算，只为了让文件自解释。
    _README = [
        "pose_memory 保存的地图位姿（单条记录，每 save_period 覆盖一次）。",
        "record.x / record.y   : 车体在地图中的位置，单位米",
        "record.yaw            : 车头朝向，单位弧度（0 = 指向 map 的 +x）",
        "record.covariance     : AMCL 的 6x6 协方差，行优先展开的 36 个数",
        "record.map_frame      : 全局坐标系，通常为 map",
        "record.base_frame     : 车体坐标系，通常为 base_footprint",
        "record.map_sha256     : 地图指纹；换图后与旧值不同，旧位姿不会被套用",
        "record.pose_stamp_ns  : TF 位姿时间戳（纳秒）",
        "record.amcl_stamp_ns  : 最近一次有效 AMCL 更新的时间戳（纳秒）",
        "record.saved_at_ns    : 写盘时间（纳秒，系统时钟）",
        "record.schema         : 记录格式版本",
        "sha256                : 对 record 规范编码的校验和；文件损坏时回退到 backup",
    ]

    @staticmethod
    def _wrap(record):
        validate_record(record)
        wrapper = {
            "_readme": PoseStore._README,
            "sha256": hashlib.sha256(encoded(record)).hexdigest(),
            "record": record,
        }
        return pretty(wrapper)

    @staticmethod
    def _read(path):
        if path.stat().st_size > 32768:
            raise ValueError("record is too large")
        wrapper = json.loads(path.read_bytes())
        if not isinstance(wrapper, dict):
            raise ValueError("pose wrapper must be an object")
        record = wrapper["record"]
        validate_record(record)
        if hashlib.sha256(encoded(record)).hexdigest() != wrapper["sha256"]:
            raise ValueError("record checksum mismatch")
        return record

    def load(self):
        candidates, errors = [], []
        for path in (self.latest, self.backup):
            try:
                candidates.append((self._read(path), path.name))
            except FileNotFoundError:
                pass
            except (OSError, ValueError, KeyError, TypeError) as error:
                errors.append(f"{path.name}: {error}")
        if not candidates:
            return None, None, errors
        # Atomic replacement makes a valid primary authoritative. Wall time may
        # jump backwards after a reboot/NTP correction, so never sort by it.
        record, name = candidates[0]
        return record, name, errors

    def _sync_directory(self):
        fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def _atomic_write(self, target, content):
        fd, temporary = tempfile.mkstemp(prefix=".pose-memory-", suffix=".tmp",
                                         dir=self.directory)
        try:
            with os.fdopen(fd, "wb") as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, target)
            self._sync_directory()
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)

    def save(self, record):
        content = self._wrap(record)  # validate before touching either file
        previous, _, _ = self.load()
        if previous is not None:
            self._atomic_write(self.backup, self._wrap(previous))
        self._atomic_write(self.latest, content)

    def cleanup(self):
        """Clean only this application's temporary/retired snapshot filenames."""
        removed = 0
        for pattern in (".pose-memory-*.tmp", "pose_snapshot_*.json"):
            for path in self.directory.glob(pattern):
                if path.is_file() or path.is_symlink():
                    path.unlink()
                    removed += 1
        if removed:
            self._sync_directory()
        return removed


class QualityGate:
    """Quality/freshness preconditions, not an independent scan-match verifier."""

    def __init__(self, samples=3, position_stddev=0.5, yaw_stddev=0.5):
        self.samples = samples
        self.position_variance = position_stddev ** 2
        self.yaw_variance = yaw_stddev ** 2
        self.armed = False
        self.reset()

    def reset(self):
        self.count = 0
        self.previous = None
        self.ready = False

    def arm(self):
        self.armed = True
        self.reset()

    def disarm(self):
        self.armed = False
        self.reset()

    def observe(self, x, y, yaw, covariance):
        if not self.armed:
            return False
        try:
            validate_covariance(covariance)
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                raise ValueError("nonfinite pose")
            if max(covariance[0], covariance[7]) > self.position_variance:
                raise ValueError("position uncertainty too large")
            if covariance[35] > self.yaw_variance:
                raise ValueError("yaw uncertainty too large")
        except (ValueError, TypeError):
            self.reset()
            return False
        if self.previous is not None and (
                math.hypot(x - self.previous[0], y - self.previous[1]) > 0.20 or
                abs(angle_difference(yaw, self.previous[2])) > 0.25):
            self.reset()
        self.previous = (x, y, yaw)
        self.count += 1
        self.ready = self.count >= self.samples
        return self.ready


def new_record(map_sha256, map_frame, base_frame, x, y, yaw, covariance,
               pose_stamp_ns, amcl_stamp_ns):
    # 落盘前把浮点噪声归零，避免文件里出现 -1e-17 这种"负方差"。
    clean_covariance = [
        0.0 if abs(v) <= COVARIANCE_TOLERANCE else float(v) for v in covariance]
    result = dict(schema=1, map_sha256=map_sha256, map_frame=map_frame,
                  base_frame=base_frame, x=float(x), y=float(y), yaw=float(yaw),
                  covariance=clean_covariance, pose_stamp_ns=int(pose_stamp_ns),
                  amcl_stamp_ns=int(amcl_stamp_ns), saved_at_ns=time.time_ns())
    validate_record(result)
    return result

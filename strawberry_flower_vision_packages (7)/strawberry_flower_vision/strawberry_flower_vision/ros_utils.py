"""Conversions between ROS 2 messages and NumPy. Imported only by the ROS nodes.

Image conversion is done here instead of cv_bridge, to avoid cv_bridge/NumPy version
mismatches on Humble.
"""

import numpy as np
from geometry_msgs.msg import Pose, TransformStamped, Vector3
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import Image

from .geometry import (CameraIntrinsics, frame_from_normal, matrix_to_quaternion,
                       quaternion_to_matrix)


def image_to_numpy(msg):
    """sensor_msgs/Image -> (array, kind). kind is 'bgr' or 'depth' (metres, float32)."""
    enc = msg.encoding.lower()
    big = bool(msg.is_bigendian)
    if enc in ("bgr8", "rgb8", "bgra8", "rgba8"):
        channels = 4 if "a" in enc[3:] else 3
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
        arr = arr.reshape(msg.height, msg.width, channels)
        if enc.startswith("rgb"):
            arr = arr[..., [2, 1, 0]]
        else:
            arr = arr[..., :3]
        return np.ascontiguousarray(arr), "bgr"
    if enc in ("mono8", "8uc1"):
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        return np.ascontiguousarray(np.repeat(arr[..., None], 3, axis=2)), "bgr"
    if enc == "32fc1":
        dtype = np.dtype(">f4" if big else "<f4")
        arr = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 4)[:, :msg.width]
        return arr.astype(np.float32), "depth"
    if enc in ("16uc1", "mono16"):
        dtype = np.dtype(">u2" if big else "<u2")
        arr = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 2)[:, :msg.width]
        depth = arr.astype(np.float32) / 1000.0
        depth[arr == 0] = np.nan
        return depth, "depth"
    raise ValueError(f"Unsupported image encoding '{msg.encoding}'")


def numpy_to_bgr_image(arr, header):
    msg = Image()
    if header is not None:
        msg.header = header
    msg.height, msg.width = arr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(arr, dtype=np.uint8).tobytes()
    return msg


def intrinsics_from_camera_info(info):
    k = np.array(info.k, dtype=float).reshape(3, 3)
    if info.p[0] > 0:   # rectified projection matrix, if filled
        p = np.array(info.p, dtype=float).reshape(3, 4)
        k = p[:, :3]
    return CameraIntrinsics.from_k(k, info.width, info.height)


def transform_to_matrix(transform):
    """geometry_msgs/Transform (or TransformStamped) -> 4x4."""
    if isinstance(transform, TransformStamped):
        transform = transform.transform
    t = transform.translation
    q = transform.rotation
    out = np.eye(4)
    out[:3, :3] = quaternion_to_matrix([q.x, q.y, q.z, q.w])
    out[:3, 3] = [t.x, t.y, t.z]
    return out


def matrix_to_pose(matrix):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in matrix[:3, 3])
    q = matrix_to_quaternion(matrix[:3, :3])
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in q)
    return pose


def pose_to_matrix(pose):
    out = np.eye(4)
    q = pose.orientation
    out[:3, :3] = quaternion_to_matrix([q.x, q.y, q.z, q.w])
    out[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return out


def flower_pose_matrix(position, normal, up=(0.0, 0.0, 1.0)):
    out = np.eye(4)
    out[:3, :3] = frame_from_normal(normal, up)
    out[:3, 3] = position
    return out


def vector3(v):
    msg = Vector3()
    msg.x, msg.y, msg.z = (float(x) for x in v)
    return msg


def matrix_to_transform_stamped(matrix, parent, child, stamp):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = stamp
    msg.child_frame_id = child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = (
        float(v) for v in matrix[:3, 3])
    q = matrix_to_quaternion(matrix[:3, :3])
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = (float(v) for v in q)
    return msg


def lookup_matrix(buffer, target, source, stamp, timeout_s=0.2, fallback_latest=True):
    """4x4 transform taking points from `source` to `target`, or None.

    Tries the image time first, then the latest available transform.
    Returns (matrix, used_latest).
    """
    try:
        tf = buffer.lookup_transform(target, source, stamp, timeout=Duration(seconds=timeout_s))
        return transform_to_matrix(tf), False
    except Exception:
        if not fallback_latest:
            return None, False
    try:
        tf = buffer.lookup_transform(target, source, Time())
        return transform_to_matrix(tf), True
    except Exception:
        return None, False


class TfWaitQueue:
    """Hold messages until the TF at their timestamp has arrived, without blocking.

    Blocking TF lookups with a timeout did not wait for new data in rclpy (Humble)
    when tested, so callbacks add items here and a timer collects the ready ones.
    """

    def __init__(self, buffer, target_frame, timeout_s=1.0, maxlen=60):
        from collections import deque
        import time as _time
        self._time = _time
        self.buffer = buffer
        self.target = target_frame
        self.timeout = timeout_s
        self.items = deque(maxlen=maxlen)

    def add(self, item, source_frame, stamp_msg):
        self.items.append((item, source_frame, stamp_msg, self._time.monotonic()))

    def pop_ready(self):
        """Returns (ready, expired). ready: list of (item, 4x4 source->target), oldest first.
        expired: list of (item, source_frame, stamp_msg) that waited longer than timeout."""
        now = self._time.monotonic()
        ready, expired, keep = [], [], []
        for item, source, stamp, t0 in self.items:
            when = Time.from_msg(stamp)
            if self.buffer.can_transform(self.target, source, when):
                try:
                    ready.append((item, transform_to_matrix(
                        self.buffer.lookup_transform(self.target, source, when))))
                    continue
                except Exception:
                    pass
            if now - t0 > self.timeout:
                expired.append((item, source, stamp))
            else:
                keep.append((item, source, stamp, t0))
        self.items.clear()
        self.items.extend(keep)
        return ready, expired


def tf_lag_report(buffer, target, source, stamp):
    """Explain why a transform at `stamp` is missing: compare with the newest TF available."""
    try:
        latest = buffer.lookup_transform(target, source, Time())
    except Exception as error:  # frames not connected at all
        return f"no transform {target} <- {source} at any time ({type(error).__name__}: {error})"
    latest_s = stamp_to_sec(latest.header.stamp)
    image_s = stamp_to_sec(stamp.to_msg() if hasattr(stamp, "to_msg") else stamp)
    lag = image_s - latest_s
    if lag > 0:
        return (f"newest TF is {lag:.2f} s older than the image (TF lagging: check /joint_states "
                f"and /tf rates); image t={image_s:.2f}, TF t={latest_s:.2f}")
    return (f"image is {-lag:.2f} s older than the newest TF, beyond the TF cache "
            f"(images lagging); image t={image_s:.2f}, TF t={latest_s:.2f}")


def declare_nested(node, prefix, defaults):
    """Declare parameters from a nested dict as dotted names; return the filled dict."""
    out = {}
    for key, value in defaults.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            out[key] = declare_nested(node, name + ".", value)
        else:
            # dynamic_typing lets a YAML file write 2 for a float parameter.
            val = node.declare_parameter(name, value, ParameterDescriptor(dynamic_typing=True)).value
            if isinstance(value, float) and isinstance(val, int) and not isinstance(val, bool):
                val = float(val)
            out[key] = val
    return out


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9

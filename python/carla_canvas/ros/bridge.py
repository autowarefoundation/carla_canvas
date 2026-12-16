"""CARLA's native ROS 2 interface, published by carla_canvas for the sensors it
renders: the same topics, types, frames and conversions as the CARLA server's
publishers (LibCarla/source/carla/ros2), so ROS 2 nodes cannot tell the
difference and no renderer implements any of it.

For a sensor with ROS enabled (``sensor.enable_for_ros()``):

* name: the blueprint's ``ros_name`` attribute, resolved as CARLA's
  ActorDispatcher does when it is the blueprint id (its default):
  ``vehicle<id>`` for vehicles, else ``<prefix><id>`` with the id's last part
  (CARLA numbers by stream id, carla_canvas by actor id): ``rgb``, ``depth``,
  ``semantic_segmentation``, ``instance_segmentation``, ``ray_cast``,
  ``ray_cast_semantic``; ``<prefix>__`` is that placeholder too;
* topic base: ``/carla/[<parent name>/...]<name>`` (ancestors with a name
  other than the sensor's, as ROS2::BuildParentChain), or CARLA 1.0's
  ``ros_topic_name`` attribute in its place (ROS2::BuildBaseTopicName; unset
  when it is the blueprint id, its default); frame_id: CARLA 1.0's
  ``ros_frame_id`` attribute, else the name;
* cameras: ``<base>/image`` (sensor_msgs/Image, ``bgra8``) and
  ``<base>/camera_info`` (plumb_bob, no distortion, fx = fy = width / (2
  tan(fov / 2)), principal point at the center);
* LiDARs: ``<base>/point_cloud``, or ``<base>`` itself when ``ros_topic_name``
  set it (sensor_msgs/PointCloud2; x, y, z, intensity float32, or x, y, z,
  cos_inc_angle float32 + object_idx, object_tag uint32; y negated into ROS's
  right-handed frame; height 1, is_dense false). A ray-cast LiDAR of a CARLA
  1.0 server (its blueprint has ``azimuth_direction``) with two channels or
  more is in Autoware's PointXYZIRCAEDT layout instead, as that server
  publishes it (CarlaLidarPublisher's extended path): see
  :func:`extended_point_cloud`;
* ``/tf``: the sensor's transform in its parent's frame (``map`` when the
  parent has no ROS name), y and the rotation converted as CARLA does; not
  for a sensor whose CARLA 1.0 ``ros_publish_tf`` attribute is false;
* ``/clock``: the simulation time, once per frame.

Stamps are the simulation time (elapsed_seconds).
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass

import numpy as np

from ..geometry import PinholeCamera, Transform, relative, rotation_from_matrix
from ..lidar import SEMANTIC_DTYPE
from ..scene import ActorInfo, Scene
from . import messages as m
from .transports import Transport

LIDAR_FIELDS = [m.PointField("x", 0, m.PointField.FLOAT32), m.PointField("y", 4, m.PointField.FLOAT32),
                m.PointField("z", 8, m.PointField.FLOAT32),
                m.PointField("intensity", 12, m.PointField.FLOAT32)]
# Autoware's PointXYZIRCAEDT (CARLA 1.0's kLidarFieldsEx, PointCloudFieldsLayout.h): 32 bytes
EXTENDED_LIDAR_DTYPE = np.dtype({
    "names": ["x", "y", "z", "intensity", "return_type", "channel", "azimuth", "elevation",
              "distance", "time_stamp"],
    "formats": ["<f4", "<f4", "<f4", "u1", "u1", "<u2", "<f4", "<f4", "<f4", "<u4"],
    "offsets": [0, 4, 8, 12, 13, 14, 16, 20, 24, 28], "itemsize": 32})
EXTENDED_LIDAR_FIELDS = [
    m.PointField("x", 0, m.PointField.FLOAT32), m.PointField("y", 4, m.PointField.FLOAT32),
    m.PointField("z", 8, m.PointField.FLOAT32), m.PointField("intensity", 12, m.PointField.UINT8),
    m.PointField("return_type", 13, m.PointField.UINT8),
    m.PointField("channel", 14, m.PointField.UINT16),
    m.PointField("azimuth", 16, m.PointField.FLOAT32),
    m.PointField("elevation", 20, m.PointField.FLOAT32),
    m.PointField("distance", 24, m.PointField.FLOAT32),
    m.PointField("time_stamp", 28, m.PointField.UINT32)]
SEMANTIC_LIDAR_FIELDS = [
    m.PointField("x", 0, m.PointField.FLOAT32), m.PointField("y", 4, m.PointField.FLOAT32),
    m.PointField("z", 8, m.PointField.FLOAT32), m.PointField("cos_inc_angle", 12, m.PointField.FLOAT32),
    m.PointField("object_idx", 16, m.PointField.UINT32),
    m.PointField("object_tag", 20, m.PointField.UINT32)]


def resolved_ros_name(actor: ActorInfo | None) -> str:
    """The actor's ROS name as CARLA's UActorDispatcher::RegisterActor resolves
    the ros_name attribute (default: the blueprint id), "" for none: the id
    gives "vehicle<id>" for vehicles, else the placeholder "<last part>__",
    which a sensor's stream fills in ("<last part><id>"; carla_canvas uses the
    actor id) and other actors keep (no name here)."""
    if actor is None:
        return ""
    sensor = actor.type_id.startswith("sensor.")
    name = actor.attributes.get("ros_name", actor.type_id)
    if name == actor.type_id:
        if "vehicle" in name:
            return f"vehicle{actor.id}"
        return _auto_name(actor) if sensor and "." in name else ""
    if name.endswith("__"):
        return f"{name[:-2]}{actor.id}" if sensor else ""
    return name


def _auto_name(actor: ActorInfo) -> str:
    return f"{actor.type_id.rsplit('.', 1)[-1]}{actor.id}"


def ros_name(actor: ActorInfo) -> str:
    """A rendered sensor's name (resolved_ros_name, else "<last part><id>")."""
    return resolved_ros_name(actor) or _auto_name(actor)


def parent_chain(scene: Scene, actor: ActorInfo) -> str:
    """"a/b" of the ancestors' names (outermost first), skipping those without
    one or with the sensor's own name (ROS2::BuildParentChain)."""
    own = ros_name(actor)
    names = [resolved_ros_name(scene.actors.get(p)) for p in scene.ancestors(actor.id)]
    return "/".join(reversed([n for n in names if n and n != own]))


def topic_override(actor: ActorInfo) -> str:
    """CARLA 1.0's ``ros_topic_name`` as the topic base it gives ("" when it is
    not set: empty, or the blueprint id, its default), with the leading "/"
    ROS2::BuildBaseTopicName adds."""
    name = actor.attributes.get("ros_topic_name", "")
    if not name or name == actor.type_id:
        return ""
    return name if name.startswith("/") else "/" + name


def _is_true(value: str) -> bool:
    return value.strip().lower() not in ("false", "0", "no", "off")


def carla_to_ros_transform(location, rotation) -> m.TransformMsg:
    """CARLA's TransformFromCarlaRotation (LibCarla ros2/publishers/TransformQuaternion.h)."""
    tx, ty, tz = location
    pitch, yaw, roll = rotation
    rx, ry, rz = -math.radians(pitch), -math.radians(yaw), math.radians(roll)
    cr, sr = math.cos(rz * 0.5), math.sin(rz * 0.5)
    cp, sp = math.cos(rx * 0.5), math.sin(rx * 0.5)
    cy, sy = math.cos(ry * 0.5), math.sin(ry * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return m.TransformMsg(m.Vector3(tx, -ty, tz), m.Quaternion(x, y, z, w))


def camera_info(header: m.Header, width: int, height: int, fov: float) -> m.CameraInfo:
    """The model the image was rendered with (PinholeCamera)."""
    k = PinholeCamera(width, height, fov).intrinsics()
    return m.CameraInfo(
        header=header, height=height, width=width, distortion_model="plumb_bob",
        d=[0.0] * 5, k=k.ravel().tolist(), r=np.eye(3).ravel().tolist(),
        p=np.hstack([k, np.zeros((3, 1))]).ravel().tolist(),
        roi=m.RegionOfInterest(0, 0, height, width, True))


def point_cloud(header: m.Header, raw: bytes, semantic: bool) -> m.PointCloud2:
    step = SEMANTIC_DTYPE.itemsize if semantic else 16
    n = len(raw) // step
    if semantic:
        rec = np.frombuffer(raw, SEMANTIC_DTYPE, n).copy()
        rec["y"] *= -1.0
        data = rec.tobytes()
    else:
        pts = np.frombuffer(raw, "<f4", n * 4).reshape(n, 4).copy()
        pts[:, 1] *= -1.0
        data = pts.tobytes()
    return m.PointCloud2(header=header, height=1, width=n,
                         fields=SEMANTIC_LIDAR_FIELDS if semantic else LIDAR_FIELDS,
                         is_bigendian=False, point_step=step, row_step=n * step, data=data,
                         is_dense=False)


def uses_extended_lidar(sensor: ActorInfo, channels: int) -> bool:
    """Whether CARLA publishes this LiDAR in the extended layout: a CARLA 1.0
    server (whose ray-cast LiDAR blueprints carry the extended layout's
    ``azimuth_direction``) routes every ray-cast LiDAR with two channels or
    more there (ROS2::ProcessDataFromLidar)."""
    return (sensor.type_id == "sensor.lidar.ray_cast" and "azimuth_direction" in sensor.attributes
            and channels >= 2)


def _float_attribute(sensor: ActorInfo, key: str, default: float) -> float:
    try:
        return float(sensor.attributes.get(key, default))
    except ValueError:
        return default


def azimuth_range(sensor: ActorInfo) -> tuple[bool, np.float32, np.float32]:
    """(clockwise, start, end) in radians from the ``azimuth_direction``,
    ``azimuth_range_start`` and ``azimuth_range_end`` attributes (degrees),
    with CARLA's defaults (counter-clockwise, [-180, 180]) for an invalid
    direction or a range that is not 360 degrees wide
    (UActorBlueprintFunctionLibrary::SetLidar, LidarAzimuthRange::FromDegrees)."""
    clockwise = sensor.attributes.get("azimuth_direction", "counterclockwise") == "clockwise"
    start = _float_attribute(sensor, "azimuth_range_start", -180.0)
    end = _float_attribute(sensor, "azimuth_range_end", 180.0)
    if abs((end - start) - 360.0) > 1e-3:
        start, end = -180.0, 180.0
    return clockwise, np.float32(start * math.pi / 180.0), np.float32(end * math.pi / 180.0)


def lidar_azimuth(x: np.ndarray, y: np.ndarray, clockwise: bool, start: np.float32,
                  end: np.float32) -> np.ndarray:
    """ComputeLidarAzimuth over ROS-frame x, y: atan2, wrapped into [start, end)
    only where it falls outside."""
    two_pi = np.float32(2.0 * math.pi)
    azimuth = np.arctan2(-y if clockwise else y, x).astype(np.float32)
    outside = (azimuth < start) | (azimuth > end)
    wrapped = (start + np.fmod(azimuth - start, two_pi)).astype(np.float32)
    wrapped = np.where(wrapped < start, wrapped + two_pi, wrapped).astype(np.float32)
    wrapped = np.where(wrapped >= end, start, wrapped).astype(np.float32)
    return np.where(outside, wrapped, azimuth).astype(np.float32)


def extended_point_cloud(header: m.Header, raw: bytes, points_per_channel, channels: int,
                         upper_fov: float, lower_fov: float, clockwise: bool = False,
                         azimuth_start: float = -math.pi,
                         azimuth_end: float = math.pi) -> m.PointCloud2:
    """CARLA 1.0's extended LiDAR message (CarlaLidarPublisher::ExpandPoints):
    y negated; intensity in [0, 1] scaled to a uint8; return_type 0; the
    channel from the per-channel point counts (points are channel-major) and
    its elevation, uniformly spaced from ``upper_fov`` (channel 0) to
    ``lower_fov``; distance and azimuth from the mirrored point; time_stamp 0
    (every ray of a scan is cast at the same instant)."""
    n = len(raw) // 16
    pts = np.frombuffer(raw, "<f4", n * 4).reshape(n, 4)
    out = np.zeros(n, EXTENDED_LIDAR_DTYPE)
    x, y, z = pts[:, 0], -pts[:, 1], pts[:, 2]
    out["x"], out["y"], out["z"] = x, y, z
    out["intensity"] = (np.clip(pts[:, 3], 0.0, 1.0) * np.float32(255.0)
                        + np.float32(0.5)).astype(np.uint8)
    out["distance"] = np.sqrt(x * x + y * y + z * z)
    out["azimuth"] = lidar_azimuth(x, y, clockwise, np.float32(azimuth_start),
                                   np.float32(azimuth_end))
    counts = np.asarray(list(points_per_channel), dtype=np.int64)
    channel = np.repeat(np.arange(len(counts)), counts)[:n]
    upper = np.float32(upper_fov) * np.float32(math.pi) / np.float32(180.0)
    lower = np.float32(lower_fov) * np.float32(math.pi) / np.float32(180.0)
    step = (upper - lower) / np.float32(max(channels - 1, 1))
    vertical = (upper - np.arange(channels, dtype=np.float32) * step).astype(np.float32)
    elevation = np.zeros(len(channel), np.float32)
    known = channel < channels
    elevation[known] = vertical[channel[known]]
    out["channel"][: len(channel)] = channel
    out["elevation"][: len(channel)] = elevation
    return m.PointCloud2(header=header, height=1, width=n, fields=EXTENDED_LIDAR_FIELDS,
                         is_bigendian=False, point_step=EXTENDED_LIDAR_DTYPE.itemsize,
                         row_step=n * EXTENDED_LIDAR_DTYPE.itemsize, data=out.tobytes(),
                         is_dense=False)


def lidar_message(header: m.Header, sensor: ActorInfo, lidar, semantic: bool) -> m.PointCloud2:
    """The PointCloud2 CARLA publishes for this LiDAR's measurement."""
    if not semantic:
        channels = int(_float_attribute(sensor, "channels", len(lidar.points_per_channel)))
        if uses_extended_lidar(sensor, channels):
            clockwise, start, end = azimuth_range(sensor)
            return extended_point_cloud(
                header, bytes(lidar.raw_data), lidar.points_per_channel, channels,
                _float_attribute(sensor, "upper_fov", 10.0),
                _float_attribute(sensor, "lower_fov", -30.0), clockwise, start, end)
    return point_cloud(header, bytes(lidar.raw_data), semantic)


@dataclass
class _Published:
    base: str
    frame_id: str
    parent_frame: str
    overridden: bool = False  # ros_topic_name set the base
    tf: bool = True  # ros_publish_tf


class RosBridge:
    """Publishes the measurements of the ROS-enabled sensors."""

    def __init__(self, transport: Transport, publish_tf: bool = True, publish_clock: bool = True):
        self.transport = transport
        self.publish_tf = publish_tf
        self.publish_clock = publish_clock
        self._enabled: set[int] = set()  # names are resolved when publishing
        self._publishers: dict[str, object] = {}
        self._last_clock_frame = -1
        self._lock = threading.Lock()

    def is_enabled(self, sensor_id: int) -> bool:
        return sensor_id in self._enabled

    def set_enabled(self, sensor_id: int, enabled: bool) -> None:
        with self._lock:
            if enabled:
                self._enabled.add(sensor_id)
            else:
                self._enabled.discard(sensor_id)

    @staticmethod
    def names(scene: Scene, sensor: ActorInfo) -> _Published:
        """Topic base, frame id and TF parent frame (the parents must be known:
        they come with the frame's snapshot, after enable_for_ros)."""
        chain = parent_chain(scene, sensor)
        name = ros_name(sensor)
        override = topic_override(sensor)
        base = override or "/carla/" + (chain + "/" if chain else "") + name
        frame_id = sensor.attributes.get("ros_frame_id", "") or name
        tf = _is_true(sensor.attributes.get("ros_publish_tf", "true"))
        # CARLA's ParentFrameOrMap(BuildParentChain(actor)): the whole chain
        return _Published(base, frame_id, chain or "map", bool(override), tf)

    def _publisher(self, topic: str, msg_type):
        pub = self._publishers.get(topic)
        if pub is None:
            pub = self.transport.publisher(topic, msg_type)
            self._publishers[topic] = pub
        return pub

    def publish(self, scene: Scene, sensor: ActorInfo, data) -> None:
        """`data`: a carla_canvas.v1.SensorData of the sensor."""
        with self._lock:
            if sensor.id not in self._enabled:
                return
            p = self.names(scene, sensor)
            header = m.Header(m.Time.from_seconds(data.timestamp), p.frame_id)
            kind = data.WhichOneof("data")
            if kind == "image":
                img = data.image
                self._publisher(p.base + "/image", m.Image).publish(m.Image(
                    header=header, height=img.height, width=img.width, encoding="bgra8",
                    is_bigendian=0, step=img.width * 4, data=bytes(img.raw_data)))
                self._publisher(p.base + "/camera_info", m.CameraInfo).publish(
                    camera_info(header, img.width, img.height, img.fov))
            elif kind in ("lidar", "semantic_lidar"):
                # a ros_topic_name LiDAR topic is used verbatim, without /point_cloud
                topic = p.base if p.overridden else p.base + "/point_cloud"
                self._publisher(topic, m.PointCloud2).publish(
                    lidar_message(header, sensor, getattr(data, kind), kind == "semantic_lidar"))
            if self.publish_tf and p.tf:
                self._publish_tf(scene, sensor, p, header, Transform.from_proto(data.transform))
            if self.publish_clock and scene.frame != self._last_clock_frame:
                self._last_clock_frame = scene.frame
                self._publisher("/clock", m.Clock).publish(m.Clock(header.stamp))

    def _publish_tf(self, scene: Scene, sensor: ActorInfo, p: _Published, header: m.Header,
                    world: Transform) -> None:
        location, rotation = world.location, world.rotation
        if p.parent_frame != "map" and sensor.parent_id in scene.states:
            t, r = relative(scene.transform(sensor.parent_id), world)
            location, rotation = tuple(t), rotation_from_matrix(r)
        ts = m.TransformStamped(m.Header(header.stamp, p.parent_frame), p.frame_id,
                                carla_to_ros_transform(location, rotation))
        self._publisher("/tf", m.TFMessage).publish(m.TFMessage([ts]))

    def close(self) -> None:
        self.transport.close()


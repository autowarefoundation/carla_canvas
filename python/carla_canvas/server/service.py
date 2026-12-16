"""The renderer service: carla_canvas.v1.Renderer over a :class:`Renderer`.

It keeps the scene (actors and transforms) from the client's calls, turns
each due sensor into camera renders or LiDAR ray casts, encodes them as
CARLA's measurements, publishes the ROS 2 topics of ROS-enabled sensors and
returns the measurements the client listens to.
"""

from __future__ import annotations

import functools
import logging
import threading
from concurrent import futures
from dataclasses import dataclass

import grpc
import numpy as np
from google.protobuf import json_format

from .. import __version__, encodings
from ..config import CanvasConfig
from ..geometry import PinholeCamera
from ..lidar import LidarSimulator
from ..renderer import CameraView, Renderer, WorldInfo
from ..ros.bridge import RosBridge
from ..scene import ActorInfo, Scene
from ..sensors import CAMERA_TYPES, CameraSpec, LidarSpec
from ..v1 import renderer_pb2 as pb
from ..v1 import renderer_pb2_grpc as pb_grpc

PROTOCOL_VERSION = 3
log = logging.getLogger("carla_canvas")


@dataclass
class SensorRuntime:
    info: ActorInfo
    camera: CameraSpec | None = None
    lidar: LidarSimulator | None = None
    #: its last measurement, answered again when the client retries that frame
    last: pb.SensorData | None = None


def merge(base: dict, over: dict) -> dict:
    """Deep merge: `over`'s keys win, mappings merge."""
    out = dict(base)
    for k, v in over.items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


class RenderError(Exception):
    def __init__(self, code: grpc.StatusCode, message: str):
        super().__init__(message)
        self.code = code


def _rpc(method):
    """One call at a time, on the renderer's own thread: the scene is shared, and a
    renderer's GPU contexts (OpenGL / EGL, ...) belong to the thread that made them,
    whichever client calls (several programs can render through one service). Errors
    become gRPC statuses."""

    def locked(self, request):
        with self._lock:
            return method(self, request)

    @functools.wraps(method)
    def wrapper(self, request, context):
        try:
            return self._renderer_thread.submit(locked, self, request).result()
        except RenderError as e:
            context.abort(e.code, str(e))
        except (KeyError, ValueError) as e:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(e))
        except Exception as e:  # noqa: BLE001 - reported to the client
            log.exception("renderer failure")
            context.abort(grpc.StatusCode.INTERNAL, f"{type(e).__name__}: {e}")

    return wrapper


class RendererService(pb_grpc.RendererServicer):
    def __init__(self, renderer: Renderer, config: CanvasConfig | None = None,
                 ros: RosBridge | None = None):
        self.renderer = renderer
        self.config = config or CanvasConfig()
        self.ros = ros
        self.scene = Scene()
        self.sensors: dict[int, SensorRuntime] = {}
        self.world_loaded = False
        self.newest_frame = -1  # of the episode: frames only move forward, whichever client sends them
        self.present: set[int] = set()  # the actors in that frame's snapshot
        self._lock = threading.Lock()
        self._renderer_thread = futures.ThreadPoolExecutor(max_workers=1,
                                                           thread_name_prefix="carla_canvas-renderer")

    def sensor_types(self) -> list[str]:
        outputs = self.renderer.camera_outputs
        return [t for t, kind in CAMERA_TYPES.items() if kind in outputs] + self.renderer.lidar_types

    # --- RPCs ---------------------------------------------------------------------

    def GetInfo(self, request, context):
        return pb.RendererInfo(name=self.renderer.name,
                               version=f"{self.renderer.version} (carla_canvas {__version__})",
                               protocol_version=PROTOCOL_VERSION, sensor_types=self.sensor_types())

    @_rpc
    def LoadWorld(self, request):
        if self.world_loaded and (self.scene.map_name, self.scene.episode_id) == \
                (request.map_name, request.episode_id):
            # The episode loaded already: another client of the same CARLA
            # server (several programs can render through one service), or
            # a client recovering its state. Its sensors and actors are
            # kept, and the client spawns and sends its own again.
            log.info("world %s (episode %d) is loaded already", request.map_name,
                     request.episode_id)
            return pb.LoadWorldResponse()
        sent = json_format.MessageToDict(request.renderer_config) \
            if request.HasField("renderer_config") else {}
        # The service's own configuration, with what the client's file says on top
        # (usually the same file). Options are resolved here, once: renderers read
        # self.options.
        config = merge(self.config.renderer, sent)
        self.renderer.options = merge(self.renderer.options, config.get("options") or {})
        base = self.config.path.parent if self.config.path else None
        self.renderer.load_world(WorldInfo(request.map_name, request.episode_id, config, base,
                                           request.opendrive))
        self.scene.reset(request.map_name, request.episode_id)
        self.sensors.clear()
        self.newest_frame = -1
        self.present = set()
        self.world_loaded = True
        log.info("world %s (episode %d)", request.map_name, request.episode_id)
        return pb.LoadWorldResponse()

    @_rpc
    def SpawnSensor(self, request):
        info = ActorInfo.from_proto(request.sensor)
        if info.type_id not in self.sensor_types():
            raise RenderError(grpc.StatusCode.UNIMPLEMENTED,
                              f"renderer '{self.renderer.name}' does not render "
                              f"{info.type_id} (it renders {', '.join(self.sensor_types())})")
        runtime = SensorRuntime(info)
        if info.type_id in CAMERA_TYPES:
            runtime.camera = CameraSpec.from_actor(info)
        else:
            runtime.lidar = LidarSimulator(LidarSpec.from_actor(info), info.id, info.attributes)
        self.sensors[info.id] = runtime
        self.scene.add_actor(info)
        log.info("sensor %d: %s", info.id, info.type_id)
        return pb.SpawnSensorResponse()

    @_rpc
    def DestroySensor(self, request):
        self.sensors.pop(request.sensor_id, None)
        if self.ros is not None:
            self.ros.set_enabled(request.sensor_id, False)
        return pb.DestroySensorResponse()

    @_rpc
    def EnableForRos(self, request):
        self._sensor(request.sensor_id)
        if self.ros is not None:
            self.ros.set_enabled(request.sensor_id, request.enabled)
        elif request.enabled:
            raise RenderError(grpc.StatusCode.FAILED_PRECONDITION,
                              "ROS 2 output is off (ros.backend: none, or no rclpy or "
                              "cyclonedds for auto: pip install 'carla-canvas[ros]')")
        return pb.EnableForRosResponse()

    @_rpc
    def Render(self, request):
        return self.render(request)

    # --- rendering -------------------------------------------------------------------

    def _sensor(self, sensor_id: int) -> SensorRuntime:
        sensor = self.sensors.get(sensor_id)
        if sensor is None:
            raise RenderError(grpc.StatusCode.NOT_FOUND, f"no sensor {sensor_id} (SpawnSensor first)")
        return sensor

    def render(self, request) -> pb.RenderResponse:
        if not self.world_loaded:
            raise RenderError(grpc.StatusCode.FAILED_PRECONDITION, "LoadWorld first")
        if request.snapshot.id != self.scene.episode_id:
            # A late call of another episode, or a renderer another client moved to another
            # episode: nothing is touched, and the client loads its world again.
            raise RenderError(grpc.StatusCode.FAILED_PRECONDITION,
                              f"the renderer has episode {self.scene.episode_id} loaded, not "
                              f"{request.snapshot.id} (LoadWorld first)")
        frame = request.snapshot.timestamp.frame
        stale = frame < self.newest_frame
        if stale:
            # An older frame than one rendered already: another client's asynchronous call
            # that came after the ticking client's. The scene does not go back (a renderer
            # with state, such as a world model, would see time run backwards); the actors
            # it brings are kept, and its sensors are served at the scene's frame below.
            self._apply_actor_changes(request)
        else:
            self.newest_frame = frame
            self.present = {a.id for a in request.snapshot.actors}
            self.scene.apply(request)
        response = pb.RenderResponse()
        wanted = [(r.sensor_id, r.deliver) for r in request.sensors]
        if request.ros_sensors:
            # the other ROS sensors due in this frame (another client's, which may not tick)
            asked = {sensor_id for sensor_id, _ in wanted}
            wanted += [(sensor_id, False) for sensor_id in self._ros_sensors_due() if sensor_id not in asked]
        for sensor_id, deliver in wanted:
            sensor = self._sensor(sensor_id)
            last = sensor.last
            if stale and sensor_id not in self.present:
                # gone from the newest frame (its state may linger): not rendered again
                if deliver and last is not None:
                    response.measurements.add().CopyFrom(last)
                continue
            if last is not None and ((last.frame, last.timestamp) == (self.scene.frame,
                                                                      self.scene.elapsed_seconds)
                                     or not self._due(sensor)):
                # a retried frame (after a failure or a client deadline), one another
                # client's call rendered already, or one before the sensor's sensor_tick
                # elapsed since its last measurement (another client's call rendered it):
                # the latest measurement, published once
                if deliver:
                    response.measurements.add().CopyFrom(last)
                continue
            # built in place: a measurement holds a whole image
            data = response.measurements.add() if deliver else pb.SensorData()
            self.render_sensor(sensor, data)
            sensor.last = data
            if self.ros is not None and self.ros.is_enabled(sensor.info.id):
                self.ros.publish(self.scene, sensor.info, data)
        return response

    def _apply_actor_changes(self, request) -> None:
        for a in request.new_actors:
            self.scene.add_actor(ActorInfo.from_proto(a))
        for actor_id in request.removed_actors:
            self.scene.actors.pop(actor_id, None)
            self.scene.states.pop(actor_id, None)

    def _due(self, sensor: SensorRuntime) -> bool:
        """Every frame unless the sensor's sensor_tick has not elapsed since its last
        measurement (the plugin's rule, applied here too: another client's call may have
        rendered the sensor since)."""
        if sensor.last is None:
            return True
        try:
            tick = max(0.0, float(sensor.info.attributes.get("sensor_tick", 0.0) or 0.0))
        except ValueError:
            tick = 0.0
        return tick <= 0.0 or self.scene.elapsed_seconds - sensor.last.timestamp + 1e-9 >= tick

    def _ros_sensors_due(self) -> list[int]:
        """The sensors with ROS 2 output on that are in the newest frame's snapshot and due.
        By the snapshot, not the scene's states, which keep an actor until a client removes
        it: one that ticks may never have known a sensor that vanished before it joined."""
        if self.ros is None:
            return []
        return [sensor_id for sensor_id, sensor in self.sensors.items()
                if self.ros.is_enabled(sensor_id) and sensor_id in self.present and self._due(sensor)]

    def render_sensor(self, sensor: SensorRuntime, data: pb.SensorData) -> None:
        scene = self.scene
        pose = scene.transform(sensor.info.id)
        data.sensor_id, data.frame, data.timestamp = sensor.info.id, scene.frame, scene.elapsed_seconds
        pose.to_proto(data.transform)
        if sensor.camera is not None:
            spec = sensor.camera
            outputs = {"rgb": {"rgb"}, "depth": {"depth"}, "semantic": {"semantic"},
                       "instance": {"semantic", "instance"}}[spec.kind]
            frame = self.renderer.render_camera(CameraView(
                PinholeCamera(spec.width, spec.height, spec.fov, pose), scene, frozenset(outputs),
                sensor.info.id, sensor.info.attributes, frame=self.renderer.coordinate_frame))
            data.image.width, data.image.height, data.image.fov = spec.width, spec.height, spec.fov
            data.image.raw_data = self._encode_camera(spec, frame).tobytes()
        else:
            # The sweep covers the time since the sensor's last measurement (more
            # than one frame with sensor_tick), as CARLA's LiDAR does; at most a
            # revolution (after a stop(): CARLA's LiDAR kept sweeping meanwhile).
            revolution = 1.0 / max(sensor.lidar.spec.rotation_frequency, 1e-6)
            dt = scene.delta_seconds if sensor.last is None \
                else min(scene.elapsed_seconds - sensor.last.timestamp,
                         max(revolution, scene.delta_seconds))
            ignore = frozenset([sensor.info.id] + scene.ancestors(sensor.info.id))
            scan = sensor.lidar.scan(self.renderer, scene, pose, dt, ignore)
            target = data.semantic_lidar if sensor.lidar.spec.semantic else data.lidar
            target.horizontal_angle = scan.horizontal_angle
            target.points_per_channel.extend(scan.points_per_channel)
            target.raw_data = scan.raw_data

    @staticmethod
    def _encode_camera(spec: CameraSpec, frame) -> np.ndarray:
        shape = (spec.height, spec.width)

        def need(array, what):
            if array is None:
                raise RenderError(grpc.StatusCode.INTERNAL, f"the renderer returned no {what}")
            if array.shape[:2] != shape:
                raise RenderError(grpc.StatusCode.INTERNAL,
                                  f"the renderer's {what} is {array.shape[:2]}, not {shape}")
            return array

        if spec.kind == "rgb":
            return encodings.bgra(np.asarray(need(frame.rgb, "rgb image"), np.uint8))
        if spec.kind == "depth":
            return encodings.depth_bgra(np.asarray(need(frame.depth, "depth"), np.float64))
        if spec.kind == "semantic":
            return encodings.semantic_bgra(need(frame.semantic, "segmentation"))
        return encodings.instance_bgra(need(frame.semantic, "segmentation"),
                                       need(frame.actor_id, "actor ids"))

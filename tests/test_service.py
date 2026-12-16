from __future__ import annotations

import math
import time

import grpc
import numpy as np
import pytest

from carla_canvas.encodings import decode_depth
from carla_canvas.geometry import Transform
from carla_canvas.lidar import SEMANTIC_DTYPE
from carla_canvas.renderer import CameraFrame, Renderer
from carla_canvas.renderers.primitives import PrimitiveRenderer
from carla_canvas.ros import messages as m
from carla_canvas.ros.bridge import (EXTENDED_LIDAR_DTYPE, carla_to_ros_transform,
                                     extended_point_cloud, lidar_azimuth, parent_chain,
                                     resolved_ros_name, ros_name, topic_override)
from carla_canvas.scene import ActorInfo, CityObjectLabel, Scene
from carla_canvas.server.service import PROTOCOL_VERSION
from carla_canvas.v1 import renderer_pb2 as pb
from carla_canvas.v1 import renderer_pb2_grpc as pb_grpc
from conftest import actor, snapshot_request

VEHICLE, CAMERA, LIDAR, SEM = 10, 11, 12, 13


def setup_world(stub):
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/Town01", episode_id=1))
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        CAMERA, "sensor.camera.depth", VEHICLE, image_size_x=40, image_size_y=20, fov=90,
        ros_name="front")))
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        LIDAR, "sensor.lidar.ray_cast", VEHICLE, channels=8, range=60, points_per_second=8000,
        upper_fov=0, lower_fov=-30, dropoff_general_rate=0, dropoff_intensity_limit=0)))
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        SEM, "sensor.lidar.ray_cast_semantic", VEHICLE, channels=4, range=60,
        points_per_second=4000, upper_fov=0, lower_fov=-20)))


def poses():
    return {VEHICLE: Transform((0, 0, 0)), CAMERA: Transform((1.5, 0, 0.5)),
            LIDAR: Transform((0, 0, 2.5)), SEM: Transform((0, 0, 2.5)),
            20: Transform((12, 0, 0))}


def new_actors():
    return [actor(VEHICLE, "vehicle.ego", extent=(2, 1, 0.8), ros_name="hero"),
            actor(20, "vehicle.other", extent=(2.2, 1.0, 0.75), base_type="truck")]


def test_info_and_errors(make_server):
    stub, _ = make_server(PrimitiveRenderer())
    info = stub.GetInfo(pb.GetInfoRequest())
    assert info.name == "primitives" and info.protocol_version == PROTOCOL_VERSION
    assert "sensor.lidar.ray_cast_semantic" in info.sensor_types
    with pytest.raises(grpc.RpcError) as e:
        stub.Render(snapshot_request(1, {}))
    assert e.value.code() == grpc.StatusCode.FAILED_PRECONDITION
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/Town01", episode_id=1))
    with pytest.raises(grpc.RpcError) as e:
        stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(5, "sensor.other.gnss")))
    assert e.value.code() == grpc.StatusCode.UNIMPLEMENTED
    with pytest.raises(grpc.RpcError) as e:
        stub.Render(snapshot_request(1, {}, sensors=[(99, True)]))
    assert e.value.code() == grpc.StatusCode.NOT_FOUND
    with pytest.raises(grpc.RpcError) as e:
        stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(6, "sensor.camera.rgb", fov=0)))
    assert e.value.code() == grpc.StatusCode.INVALID_ARGUMENT


def test_render_measurements(make_server):
    stub, service = make_server(PrimitiveRenderer())
    setup_world(stub)
    r = stub.Render(snapshot_request(7, poses(), new=new_actors(),
                                     sensors=[(CAMERA, True), (LIDAR, True), (SEM, True)]))
    by_id = {d.sensor_id: d for d in r.measurements}
    cam = by_id[CAMERA]
    assert cam.frame == 7 and cam.timestamp == pytest.approx(0.35)
    assert cam.transform.location.x == 1.5 and cam.image.width == 40 and cam.image.height == 20
    depth = decode_depth(np.frombuffer(cam.image.raw_data, np.uint8).reshape(20, 40, 4))
    # the truck's rear face at x = 12 - 2.2, seen from x = 1.5 (from inside the ego's box,
    # which does not hide it)
    assert depth[10, 20] == pytest.approx(12 - 2.2 - 1.5, abs=0.01)
    lidar = by_id[LIDAR].lidar
    pts = np.frombuffer(lidar.raw_data, "<f4").reshape(-1, 4)
    assert sum(lidar.points_per_channel) == len(pts) and len(lidar.points_per_channel) == 8
    assert lidar.horizontal_angle == pytest.approx(math.pi)
    assert pts[:, 2].min() == pytest.approx(-2.5, abs=1e-4)  # ground, 2.5 m below
    sem = np.frombuffer(by_id[SEM].semantic_lidar.raw_data, SEMANTIC_DTYPE)
    tags = set(sem["object_tag"].tolist())
    assert CityObjectLabel.Truck in tags and CityObjectLabel.Roads in tags
    assert VEHICLE not in set(sem["object_idx"].tolist())  # a LiDAR ignores its own vehicle
    # deliver=False: rendered (for ROS) but not returned
    r = stub.Render(snapshot_request(8, poses(), sensors=[(CAMERA, False)]))
    assert len(r.measurements) == 0
    # removed actors leave the scene
    stub.Render(snapshot_request(9, {k: v for k, v in poses().items() if k != 20}, removed=[20]))
    assert 20 not in service.scene.actors


def test_a_second_client_of_the_episode_keeps_the_firsts_sensors(make_server):
    # Two programs on one CARLA server rendering through one service (a
    # scenario runner and a HILS bridge): the second's LoadWorld of the same
    # episode must not drop the first's sensors, nor load the world again.
    renderer = _Counting()
    stub, service = make_server(renderer)
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/X", episode_id=1))
    world = renderer.world
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        CAMERA, "sensor.camera.rgb", image_size_x=4, image_size_y=2, fov=90)))
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/X", episode_id=1))
    assert renderer.world is world and CAMERA in service.sensors
    r = stub.Render(snapshot_request(1, {CAMERA: Transform()}, sensors=[(CAMERA, True)]))
    assert len(r.measurements) == 1
    # A new episode starts over.
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/X", episode_id=2))
    assert renderer.world is not world and service.sensors == {}
    with pytest.raises(grpc.RpcError) as e:
        stub.Render(snapshot_request(2, {CAMERA: Transform()}, sensors=[(CAMERA, True)], episode=2))
    assert e.value.code() == grpc.StatusCode.NOT_FOUND


class _Counting(Renderer):
    name = "counting"
    camera_outputs = frozenset({"rgb", "depth"})

    def __init__(self, options=None):
        super().__init__(options)
        self.calls = 0

    def load_world(self, world):
        self.world = world

    def render_camera(self, view):
        self.calls += 1
        h, w = view.camera.height, view.camera.width
        return CameraFrame(rgb=np.full((h, w, 3), 7, np.uint8), depth=np.full((h, w), 5.0, np.float32))


def test_camera_only_renderer_gets_lidar_through_depth(make_server):
    renderer = _Counting()
    stub, _ = make_server(renderer, renderer_config={"options": {"x": 1}})
    info = stub.GetInfo(pb.GetInfoRequest())
    assert set(info.sensor_types) == {"sensor.camera.rgb", "sensor.camera.depth",
                                      "sensor.lidar.ray_cast"}
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/X", episode_id=1))
    assert renderer.world.config == {"options": {"x": 1}}  # from the service's configuration
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        LIDAR, "sensor.lidar.ray_cast", channels=2, range=100, points_per_second=400,
        upper_fov=0, lower_fov=-1, dropoff_general_rate=0, dropoff_intensity_limit=0)))
    r = stub.Render(snapshot_request(1, {LIDAR: Transform()}, sensors=[(LIDAR, True)]))
    pts = np.frombuffer(r.measurements[0].lidar.raw_data, "<f4").reshape(-1, 4)
    assert len(pts) == 20 and renderer.calls >= 1
    # every virtual camera sees a wall at depth 5 along its axis (front, back, sides)
    np.testing.assert_allclose(np.abs(pts[:, :2]).max(axis=1), 5.0, rtol=1e-4)


def test_ros_topics_like_carla(make_server):
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=LIDAR, enabled=True))
    stub.Render(snapshot_request(4, poses(), new=new_actors(),
                                 sensors=[(CAMERA, False), (LIDAR, False)]))
    msgs = service.ros.transport.messages
    image = msgs["/carla/hero/front/image"][0]
    assert image.encoding == "bgra8" and image.width == 40 and image.step == 160
    assert image.header.frame_id == "front" and image.header.stamp == m.Time(0, 200_000_000)
    info = msgs["/carla/hero/front/camera_info"][0]
    assert info.k[0] == pytest.approx(20.0) and info.k[2] == 20.0 and info.k[5] == 10.0
    assert info.distortion_model == "plumb_bob" and info.roi.do_rectify
    cloud = msgs[f"/carla/hero/ray_cast{LIDAR}/point_cloud"][0]
    assert cloud.point_step == 16 and [f.name for f in cloud.fields] == ["x", "y", "z", "intensity"]
    tf = [t for msg in msgs["/tf"] for t in msg.transforms]
    cam_tf = next(t for t in tf if t.child_frame_id == "front")
    assert cam_tf.header.frame_id == "hero"  # relative to the parent with a ROS name
    assert cam_tf.transform.translation.x == pytest.approx(1.5)
    assert cam_tf.transform.translation.z == pytest.approx(0.5)
    assert len(msgs["/clock"]) == 1
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=False))
    stub.Render(snapshot_request(5, poses(), sensors=[(CAMERA, False)]))
    assert len(msgs["/carla/hero/front/image"]) == 1


EPISODE = 1  # setup_world's


def _owner_frame(frame, sensors=(), new=(), extra=None):
    """A Render of the episode setup_world loads (the sensors' owner, which may not tick)."""
    r = snapshot_request(frame, {**poses(), **(extra or {})}, new=new, sensors=sensors)
    r.snapshot.id = EPISODE
    return r


def _ros_frame(frame, new=(), sensors=(), extra=None):
    """A ticking client's Render: ros_sensors, maybe none of its own sensors."""
    r = _owner_frame(frame, sensors=sensors, new=new, extra=extra)
    r.ros_sensors = True
    return r


def test_a_ticking_client_renders_another_clients_ros_sensors(make_server):
    """One program owns a ROS-enabled camera and never ticks (its renders are asynchronous);
    another ticks the world with no sensor of its own: its Render (ros_sensors) renders
    the camera in its frame, once."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)  # the owner's sensors
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    msgs = service.ros.transport.messages
    stub.Render(_ros_frame(4, new=new_actors()))
    assert len(msgs["/carla/hero/front/image"]) == 1
    assert msgs["/carla/hero/front/image"][0].header.stamp == m.Time(0, 200_000_000)
    assert f"/carla/hero/ray_cast{LIDAR}/point_cloud" not in msgs  # no ROS output asked for it
    # the owner's own asynchronous Render of that frame: rendered already, not again
    r = stub.Render(_owner_frame(4, sensors=[(CAMERA, False)]))
    assert len(r.measurements) == 0 and len(msgs["/carla/hero/front/image"]) == 1
    # without ros_sensors (an older client): the camera is not rendered for it
    stub.Render(_owner_frame(5))
    assert len(msgs["/carla/hero/front/image"]) == 1
    stub.Render(_ros_frame(6))
    assert len(msgs["/carla/hero/front/image"]) == 2


def test_ros_sensors_follow_sensor_tick(make_server):
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        14, "sensor.camera.rgb", VEHICLE, image_size_x=40, image_size_y=20, fov=90,
        ros_name="slow", sensor_tick=0.2)))
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=14, enabled=True))
    rendered = []
    for frame in range(4, 13):  # 0.05 s apart: 0.2 s ... 0.6 s
        stub.Render(_ros_frame(frame, new=new_actors() if frame == 4 else (),
                               extra={14: Transform((1.5, 0, 0.6))}))
        rendered.append(len(service.ros.transport.messages.get("/carla/hero/slow/image", [])))
    # the plugin's rule: due unless sensor_tick has not elapsed since the last measurement
    assert rendered == [1, 1, 1, 1, 2, 2, 2, 2, 3]


def test_an_older_frame_does_not_take_the_scene_back(make_server):
    """A late asynchronous call for a frame older than one rendered already: the scene and
    the renderer stay at the newer frame; a listener gets the latest measurement."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    stub.Render(_ros_frame(5, new=new_actors()))
    late = stub.Render(_owner_frame(4, new=[actor(30, "vehicle.late", extent=(2, 1, 1))],
                                    sensors=[(CAMERA, True)]))
    assert service.scene.frame == 5 and service.newest_frame == 5
    assert [d.frame for d in late.measurements] == [5]  # the latest, not a frame-4 render
    assert len(service.ros.transport.messages["/carla/hero/front/image"]) == 1
    assert 30 in service.scene.actors  # the actors it brought are kept


def test_another_episodes_frame_is_refused(make_server):
    """A late call of another episode touches nothing (scene, watermark, sensors) and fails
    as a renderer that lost the client's state does: the plugin loads its world again."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    old = _ros_frame(1000, new=new_actors())
    old.snapshot.id = EPISODE + 1
    with pytest.raises(grpc.RpcError) as e:
        stub.Render(old)
    assert e.value.code() == grpc.StatusCode.FAILED_PRECONDITION
    assert service.newest_frame == -1 and service.scene.frame == 0 and not service.scene.states
    assert "/carla/hero/front/image" not in service.ros.transport.messages
    stub.Render(_ros_frame(1, new=new_actors()))
    assert service.newest_frame == 1 and service.scene.frame == 1


def test_a_sensor_gone_from_the_snapshot_is_not_rendered_for_ros(make_server):
    """A ticking client that never knew the sensor sends no removal for it: the sensor is
    left out once it is not in the snapshot, though the scene still holds its state."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    stub.Render(_ros_frame(1, new=new_actors()))
    gone = {k: v for k, v in poses().items() if k != CAMERA}
    r = snapshot_request(2, gone, episode=EPISODE)
    r.ros_sensors = True
    stub.Render(r)
    assert len(service.ros.transport.messages["/carla/hero/front/image"]) == 1


@pytest.mark.parametrize("removed", [False, True])
def test_a_late_call_does_not_render_a_sensor_gone_since(make_server, removed):
    """The owner's call for frame 2 arrives after frame 3, where its camera is gone (and
    maybe removed): it gets the camera's last measurement; nothing is rendered again."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    stub.Render(_owner_frame(1, sensors=[(CAMERA, True)], new=new_actors()))
    gone = {k: v for k, v in poses().items() if k != CAMERA}
    later = snapshot_request(3, gone, removed=[CAMERA] if removed else [], episode=EPISODE)
    later.ros_sensors = True
    stub.Render(later)
    late = stub.Render(_owner_frame(2, sensors=[(CAMERA, True)]))
    assert [d.frame for d in late.measurements] == [1]
    assert len(service.ros.transport.messages["/carla/hero/front/image"]) == 1


def test_a_late_listener_still_gets_its_sensor_rendered(make_server):
    """The ticking client's frames reach the service first every time; the owner listens to
    a sensor without ROS output (only it asks for it): it is rendered at the scene's frame."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.Render(_ros_frame(2, new=new_actors()))
    frames = []
    for frame in range(3, 7):
        stub.Render(_ros_frame(frame))
        r = stub.Render(_owner_frame(frame - 1, sensors=[(LIDAR, True)]))
        frames.append([d.frame for d in r.measurements])
    assert frames == [[3], [4], [5], [6]]


def test_a_requested_sensor_keeps_its_sensor_tick_across_clients(make_server):
    """The ticking client rendered the camera at 0.20 s; the owner's late call (0.15 s) and
    its call at 0.35 s get that measurement; it is rendered again at 0.40 s."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    setup_world(stub)
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        14, "sensor.camera.rgb", VEHICLE, image_size_x=40, image_size_y=20, fov=90,
        ros_name="slow", sensor_tick=0.2)))
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=14, enabled=True))
    slow = {14: Transform((1.5, 0, 0.6))}
    stub.Render(_ros_frame(4, new=new_actors(), extra=slow))
    stub.Render(_owner_frame(3, sensors=[(14, True)], extra=slow))
    stub.Render(_owner_frame(7, sensors=[(14, True)], extra=slow))
    stub.Render(_owner_frame(8, sensors=[(14, True)], extra=slow))
    stamps = [msg.header.stamp for msg in service.ros.transport.messages["/carla/hero/slow/image"]]
    assert stamps == [m.Time(0, 200_000_000), m.Time(0, 400_000_000)]


class _ThreadRecorder(PrimitiveRenderer):
    """Records the threads the renderer is called on."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.threads = set()

    def load_world(self, world):
        import threading

        self.threads.add(threading.get_ident())
        super().load_world(world)

    def render_camera(self, view):
        import threading

        self.threads.add(threading.get_ident())
        time.sleep(0.01)  # long enough for the calls to overlap
        return super().render_camera(view)


def test_the_renderer_is_called_on_one_thread_whichever_client_calls(make_server):
    """Two programs call at once (one ticking with ros_sensors, one rendering its own
    sensor): every renderer call runs on the same thread, as GPU contexts need."""
    import threading

    renderer = _ThreadRecorder()
    stub, service = make_server(renderer, ros_backend="memory")
    other = pb_grpc.RendererStub(grpc.insecure_channel(service.config.endpoint))
    setup_world(stub)
    stub.EnableForRos(pb.EnableForRosRequest(sensor_id=CAMERA, enabled=True))
    stub.Render(_ros_frame(4, new=new_actors()))
    errors = []

    def call(client, request):
        try:
            client.Render(request)
        except grpc.RpcError as e:  # pragma: no cover - reported below
            errors.append(e)

    threads = []
    for frame in range(5, 15):
        threads.append(threading.Thread(target=call, args=(stub, _ros_frame(frame))))
        threads.append(threading.Thread(target=call, args=(other, _owner_frame(frame, sensors=[(CAMERA, True)]))))
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert not errors and len(renderer.threads) == 1
    assert threading.get_ident() not in renderer.threads


def test_ros_topics_like_carla_1_0(make_server):
    """CARLA 1.0's ros_topic_name / ros_frame_id / ros_publish_tf and its
    extended (Autoware PointXYZIRCAEDT) ray-cast LiDAR layout."""
    stub, service = make_server(PrimitiveRenderer(), ros_backend="memory")
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/Town01", episode_id=1))
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        CAMERA, "sensor.camera.rgb", VEHICLE, image_size_x=40, image_size_y=20, fov=90,
        ros_name="camera0/camera_optical_link", ros_topic_name="/sensing/camera/camera0",
        ros_frame_id="", ros_publish_tf="false")))
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        LIDAR, "sensor.lidar.ray_cast", VEHICLE, channels=8, range=60, points_per_second=8000,
        upper_fov=0, lower_fov=-30, dropoff_general_rate=0, dropoff_intensity_limit=0,
        ros_name="velodyne_top", ros_topic_name="sensing/lidar/top/pointcloud_raw_ex",
        ros_frame_id="lidar_top_link", azimuth_direction="counterclockwise",
        azimuth_range_start=-180, azimuth_range_end=180)))
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        SEM, "sensor.lidar.ray_cast_semantic", VEHICLE, channels=4, range=60,
        points_per_second=4000, upper_fov=0, lower_fov=-20,
        ros_topic_name="sensor.lidar.ray_cast_semantic", azimuth_direction="counterclockwise")))
    for sensor_id in (CAMERA, LIDAR, SEM):
        stub.EnableForRos(pb.EnableForRosRequest(sensor_id=sensor_id, enabled=True))
    r = stub.Render(snapshot_request(4, poses(), new=new_actors(),
                                     sensors=[(CAMERA, False), (LIDAR, True), (SEM, False)]))
    msgs = service.ros.transport.messages
    image = msgs["/sensing/camera/camera0/image"][0]
    assert image.header.frame_id == "camera0/camera_optical_link" and image.width == 40
    assert msgs["/sensing/camera/camera0/camera_info"][0].k[0] == pytest.approx(20.0)
    assert "/carla/hero/camera0/camera_optical_link/image" not in msgs
    # a ros_topic_name LiDAR topic is verbatim (the leading "/" added), in the extended layout
    cloud = msgs["/sensing/lidar/top/pointcloud_raw_ex"][0]
    assert cloud.header.frame_id == "lidar_top_link"
    assert cloud.point_step == 32 and [f.name for f in cloud.fields] == [
        "x", "y", "z", "intensity", "return_type", "channel", "azimuth", "elevation", "distance",
        "time_stamp"]
    assert [(f.offset, f.datatype) for f in cloud.fields] == [
        (0, 7), (4, 7), (8, 7), (12, 2), (13, 2), (14, 4), (16, 7), (20, 7), (24, 7), (28, 6)]
    pts = np.frombuffer(bytes(cloud.data), EXTENDED_LIDAR_DTYPE)
    raw = next(d for d in r.measurements if d.sensor_id == LIDAR).lidar
    xyzi = np.frombuffer(raw.raw_data, "<f4").reshape(-1, 4)
    assert len(pts) == len(xyzi) > 0
    np.testing.assert_allclose(pts["y"], -xyzi[:, 1])
    np.testing.assert_allclose(pts["distance"], np.linalg.norm(xyzi[:, :3], axis=1), rtol=1e-6)
    channels = np.repeat(np.arange(8), list(raw.points_per_channel))
    np.testing.assert_array_equal(pts["channel"], channels)
    np.testing.assert_allclose(pts["elevation"], np.radians(-30.0 / 7 * channels), atol=1e-6)
    assert not pts["time_stamp"].any() and not pts["return_type"].any()
    # semantic LiDAR keeps its layout; ros_topic_name at its default (the blueprint id) is unset
    sem = msgs[f"/carla/hero/ray_cast_semantic{SEM}/point_cloud"][0]
    assert sem.point_step == 24
    # ros_publish_tf false: the camera stays out of /tf, the LiDAR is in it under its frame id
    children = {t.child_frame_id for msg in msgs["/tf"] for t in msg.transforms}
    assert "lidar_top_link" in children and "camera0/camera_optical_link" not in children


def test_extended_lidar_conversions():
    # intensity [0, 1] to uint8 with rounding, channel-major channels, elevations top first
    raw = np.array([[1, 1, 0, 0.0], [1, -1, 0, 0.5], [0, 0, 2, 1.5]], "<f4").tobytes()
    cloud = extended_point_cloud(m.Header(m.Time(1, 2), "top"), raw, [2, 1], 2, 10.0, -10.0)
    pts = np.frombuffer(bytes(cloud.data), EXTENDED_LIDAR_DTYPE)
    assert pts["intensity"].tolist() == [0, 128, 255]
    assert pts["channel"].tolist() == [0, 0, 1]
    np.testing.assert_allclose(pts["elevation"], np.radians([10, 10, -10]), atol=1e-6)
    # y negated into ROS: CARLA (1, 1) is ROS (1, -1), at azimuth -45 degrees (counter-clockwise)
    np.testing.assert_allclose(pts["azimuth"][:2], np.radians([-45, 45]), atol=1e-6)
    x, y = np.array([1, 0, -1], np.float32), np.array([-1, -1, 0], np.float32)
    start, end = np.float32(0.0), np.float32(2 * math.pi)
    # clockwise in [0, 360): (1, -1) is 45 degrees, (0, -1) is 90 and (-1, 0) is 180
    np.testing.assert_allclose(lidar_azimuth(x, y, True, start, end), np.radians([45, 90, 180]),
                               atol=1e-6)
    assert topic_override(ActorInfo(1, "sensor.camera.rgb", attributes={
        "ros_topic_name": "sensing/camera/front"})) == "/sensing/camera/front"
    assert topic_override(ActorInfo(1, "sensor.camera.rgb", attributes={
        "ros_topic_name": "sensor.camera.rgb"})) == ""


def test_ros_name_and_transform_conventions():
    a = ActorInfo(42, "sensor.camera.rgb")
    assert ros_name(a) == "rgb42"
    assert ros_name(ActorInfo(42, "sensor.camera.rgb", attributes={"ros_name": "rgb__"})) == "rgb42"
    assert ros_name(ActorInfo(1, "sensor.lidar.ray_cast", attributes={"ros_name": "top"})) == "top"
    # CARLA's default ros_name is the blueprint id (ActorDispatcher resolves it)
    rgb = ActorInfo(7, "sensor.camera.rgb", parent_id=3,
                    attributes={"ros_name": "sensor.camera.rgb"})
    car = ActorInfo(3, "vehicle.tesla.model3", attributes={"ros_name": "vehicle.tesla.model3"})
    walker = ActorInfo(4, "walker.pedestrian.0001",
                       attributes={"ros_name": "walker.pedestrian.0001"})
    assert ros_name(rgb) == "rgb7" and resolved_ros_name(car) == "vehicle3"
    assert resolved_ros_name(walker) == ""
    scene = Scene()
    scene.actors.update({3: car, 7: rgb})
    assert parent_chain(scene, rgb) == "vehicle3"
    t = carla_to_ros_transform((1, 2, 3), (0, 90, 0))
    assert (t.translation.x, t.translation.y, t.translation.z) == (1, -2, 3)
    # CARLA yaw +90 (clockwise seen from above) is ROS yaw -90
    q = t.rotation
    assert q.w == pytest.approx(math.cos(math.pi / 4)) and q.z == pytest.approx(-math.sin(math.pi / 4))


def test_cyclonedds_transport_round_trip():
    pytest.importorskip("cyclonedds")
    from carla_canvas.ros.transports import CycloneDdsTransport

    t = CycloneDdsTransport(domain_id=91)
    reader = t.subscribe("/carla/test/point_cloud", m.PointCloud2)
    pub = t.publisher("/carla/test/point_cloud", m.PointCloud2)
    time.sleep(0.3)
    from carla_canvas.ros.bridge import point_cloud

    pub.publish(point_cloud(m.Header(m.Time(3, 4), "test"),
                            np.array([1, 2, 3, 0.5], "<f4").tobytes(), False))
    got = []
    for _ in range(50):
        got += list(reader.take(10))
        if got:
            break
        time.sleep(0.05)
    assert got and got[0].header.frame_id == "test" and got[0].width == 1
    assert type(got[0]).__name__ == "PointCloud2"
    assert np.frombuffer(bytes(got[0].data), "<f4").tolist() == [1, -2, 3, 0.5]  # y into ROS


class _NativeLidar(Renderer):
    """A renderer with its own LiDAR (as splatsim): fixed range, learned intensity."""

    name = "native_lidar"
    camera_outputs = frozenset({"rgb"})

    def __init__(self, options=None):
        super().__init__(options)
        self.views = []

    def load_world(self, world):
        self.world = world

    def render_camera(self, view):
        return CameraFrame(rgb=np.zeros((view.camera.height, view.camera.width, 3), np.uint8))

    def cast_lidar_rays(self, view):
        from carla_canvas.renderer import RayHits

        self.views.append(view)
        n = len(view.directions)
        return RayHits(np.full(n, 7.0), intensity=np.full(n, 0.25))


def test_native_lidar_hook(make_server):
    renderer = _NativeLidar()
    stub, _ = make_server(renderer)
    info = stub.GetInfo(pb.GetInfoRequest())
    # its own LiDAR, no semantic one (semantic_lidar is False)
    assert set(info.sensor_types) == {"sensor.camera.rgb", "sensor.lidar.ray_cast"}
    stub.LoadWorld(pb.LoadWorldRequest(map_name="Carla/Maps/X", episode_id=1,
                                       opendrive="<OpenDRIVE/>"))
    assert renderer.world.opendrive == "<OpenDRIVE/>"
    stub.SpawnSensor(pb.SpawnSensorRequest(sensor=actor(
        LIDAR, "sensor.lidar.ray_cast", channels=3, range=50, points_per_second=600,
        upper_fov=10, lower_fov=-10, dropoff_general_rate=0, dropoff_intensity_limit=0,
        role_name="top")))
    r = stub.Render(snapshot_request(1, {LIDAR: Transform()}, sensors=[(LIDAR, True)]))
    pts = np.frombuffer(r.measurements[0].lidar.raw_data, "<f4").reshape(-1, 4)
    assert len(pts) == 30
    np.testing.assert_allclose(np.linalg.norm(pts[:, :3], axis=1), 7.0, rtol=1e-5)
    np.testing.assert_allclose(pts[:, 3], 0.25)  # the renderer's intensity, not exp(-a d)
    view = renderer.views[0]
    assert view.elevations.tolist() == [10.0, 0.0, -10.0]
    assert sorted(set(view.channel.tolist())) == [0, 1, 2]
    assert view.attributes["role_name"] == "top" and view.max_distance == 50
    np.testing.assert_allclose(view.directions[:, 2], np.sin(np.radians(view.elevations[view.channel])))


def test_renderer_stops_with_the_program_not_its_parent(monkeypatch):
    """CARLA_CANVAS_PARENT_PID may be the renderer's grandparent (a wrapper
    command such as `bash -c` or `uv run`): it stops when that pid is gone."""
    import subprocess
    import threading

    from carla_canvas.server import _watch_parent

    class Server:
        stopped = threading.Event()

        def stop(self, grace):
            self.stopped.set()

    program = subprocess.Popen(["sleep", "30"])
    monkeypatch.setenv("CARLA_CANVAS_PARENT_PID", str(program.pid))
    server = Server()
    _watch_parent(server)
    assert not server.stopped.wait(1.5)
    program.kill()
    program.wait()
    assert server.stopped.wait(5.0)


def test_a_retried_frame_and_a_paused_lidar(make_server):
    stub, _ = make_server(PrimitiveRenderer())
    setup_world(stub)
    first = stub.Render(snapshot_request(7, poses(), new=new_actors(), sensors=[(LIDAR, True)]))
    # the client retries frame 7 (it failed or timed out on its side)
    again = stub.Render(snapshot_request(7, poses(), sensors=[(LIDAR, True)]))
    assert first.measurements[0].lidar.raw_data
    assert again.measurements[0] == first.measurements[0]
    # listened again 100 frames later: at most a revolution (8000 pts/s at 10 Hz)
    later = stub.Render(snapshot_request(107, poses(), sensors=[(LIDAR, True)]))
    assert sum(later.measurements[0].lidar.points_per_channel) <= 800


def test_semantic_lidar_needs_semantic_ray_hits():
    from carla_canvas.renderer import RayHits

    class DistanceOnly(Renderer):
        camera_outputs = frozenset({"rgb"})

        def load_world(self, world):
            pass

        def render_camera(self, view):
            return CameraFrame()

        def cast_rays(self, scene, origins, directions, max_distance, ignore_actors=frozenset()):
            return RayHits(np.full(len(directions), np.inf))

    assert DistanceOnly({}).lidar_types == ["sensor.lidar.ray_cast"]
    assert "sensor.lidar.ray_cast_semantic" in PrimitiveRenderer().lidar_types


def test_auto_ros_without_ros_packages(monkeypatch):
    from carla_canvas.ros import transports

    def missing(*args):
        raise transports.TransportError("not installed")

    monkeypatch.setattr(transports, "RclpyTransport", missing)
    monkeypatch.setattr(transports, "CycloneDdsTransport", missing)
    assert transports.make_transport("auto") is None
    with pytest.raises(transports.TransportError):
        transports.make_transport("cyclonedds")

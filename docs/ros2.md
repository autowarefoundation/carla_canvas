# ROS 2 output

CARLA UE5 publishes a sensor on ROS 2 after `sensor.enable_for_ros()`. For the
sensors carla_canvas renders, the server never sees that call: the renderer
service publishes the same topics, with the same message types, frames,
stamps and conversions as CARLA's publishers
(`LibCarla/source/carla/ros2/`). It is implemented once in `carla_canvas.ros`,
so no renderer implements DDS and nodes cannot tell the difference.

| CARLA sensor | topics | type |
|---|---|---|
| cameras | `<base>/image` | `sensor_msgs/Image`, `bgra8`, step = width·4 |
| | `<base>/camera_info` | `sensor_msgs/CameraInfo`: `plumb_bob`, D = 0, K = [fx 0 w/2; 0 fx h/2; 0 0 1] with fx = w / (2 tan(fov/2)), R = I, P = [K 0], ROI = image, do_rectify |
| `sensor.lidar.ray_cast` | `<base>/point_cloud` | `sensor_msgs/PointCloud2`: x, y, z, intensity (float32), 16 B per point |
| `sensor.lidar.ray_cast_semantic` | `<base>/point_cloud` | x, y, z, cos_inc_angle (float32), object_idx, object_tag (uint32), 24 B |
| every published sensor | `/tf` | `tf2_msgs/TFMessage`: parent frame → sensor frame |
| | `/clock` | `rosgraph_msgs/Clock`, once per frame |

* `<base>` = `/carla/` + the ancestors' names (those that have one, other
  than the sensor's own) + the sensor's name. A name is the blueprint's
  `ros_name` attribute, resolved as CARLA does when it is left at its default
  (the blueprint id): `vehicle<id>` for vehicles, `<last part><id>` for sensors
  (`rgb7`, `ray_cast9`; CARLA numbers by stream id, carla_canvas by actor id;
  also for the placeholder `rgb__`), none for other actors. The frame id is
  the name.
* Points and transforms are converted to ROS's right-handed frame as CARLA
  does: y negated; rotations with CARLA's `TransformFromCarlaRotation`. The TF
  is relative to the parent with a ROS name, or to `map`.
* Stamps are simulation time (`elapsed_seconds`).
* PointCloud2: height 1, little endian, `is_dense` false.

## CARLA 1.0

CARLA 1.0 (UE 5.8) adds blueprint attributes for stacks such as Autoware
([ros2_native_sensors.md](https://github.com/carla-simulator/carla/blob/ue58-dev/Docs/ros2_native_sensors.md));
carla_canvas follows them for the sensors it renders:

| attribute | effect |
|---|---|
| `ros_topic_name` | replaces `/carla/<parents>/<name>` (a leading `/` is added if missing); cameras still get `/image` and `/camera_info` under it, LiDARs publish on it verbatim, without `/point_cloud`. Unset when empty or the blueprint id (its default) |
| `ros_frame_id` | the messages' `frame_id` and the TF child frame, instead of the name (empty: the name) |
| `ros_publish_tf` | `false` keeps the sensor out of `/tf` |

* A CARLA 1.0 server publishes a ray-cast LiDAR with two channels or more in
  Autoware's PointXYZIRCAEDT layout (32 bytes: x, y, z float32; intensity,
  return_type uint8; channel uint16; azimuth, elevation, distance float32;
  time_stamp uint32), so carla_canvas does too when the sensor is a CARLA 1.0
  one (its blueprint has `azimuth_direction`): intensity [0, 1] scaled to
  0–255, return_type 0, the channel from the per-channel point counts, the
  channel's elevation spaced uniformly from `upper_fov` to `lower_fov`,
  distance and azimuth from the point in ROS's frame (`azimuth_direction`,
  `azimuth_range_start`, `azimuth_range_end`), time_stamp 0. The semantic
  LiDAR keeps its layout. `ros_full_scan` (whole rotations, per-point
  times) is not reproduced: each frame is published as rendered.
* CARLA 1.0 publishes every sensor that has a ROS 2 publisher from its spawn,
  `enable_for_ros()` or not (the project setting "ROS2 Topics Visible On
  Startup"). When the plugin claims a sensor it turns the server's own output
  of it off (`disable_for_ros()` on the server, once), so the topic has one
  publisher, carla_canvas; on earlier servers this changes nothing. The
  claimed sensor is published by carla_canvas after the program's
  `enable_for_ros()`, as before.
* The server keeps publishing `/clock`; set `ros.publish_clock: false` to
  leave it the only publisher.

## Transports

| `ros.backend` | |
|---|---|
| `cyclonedds` | plain DDS (`pip install 'carla-canvas[ros]'`), no ROS installation: ROS 2 type names (`sensor_msgs::msg::dds_::Image_`), topic names `rt/carla/...`, QoS reliable / volatile / keep last 10. ROS 2 nodes on Cyclone DDS or Fast DDS receive them in the same `ROS_DOMAIN_ID` |
| `rclpy` | a node `carla_canvas` in a sourced ROS 2 environment |
| `auto` | rclpy if it imports, else cyclonedds, else none (`enable_for_ros()` fails) |
| `none` | off: `enable_for_ros()` on a rendered sensor fails |

The transports take carla_canvas's own message dataclasses
(`carla_canvas.ros.messages`); adding another middleware is a `Transport`
subclass with one `publisher(topic, type)` method.

# topic_probe - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T18:46:23
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- device-tree: `unknown`
- sim mode: True, rate window: 10 s, elapsed: 20.4 s

## missing

- **missing** `/imu` - not advertised by any node
- **missing** `/odom/filtered` - not advertised by any node
- **missing** `/limo_status` - not advertised by any node
- **missing** `/cmd_vel` - advertised but no message in 10s

## topics

| topic | type | Hz | period ms | jitter ms | publishers | subscribers |
|---|---|---|---|---|---|---|
| `/ackermann_controller/cmd_vel` | geometry_msgs/msg/Twist | n/a | n/a | n/a | ackermann_twist_adapter | limo_ackermann_controller |
| `/clock` | rosgraph_msgs/msg/Clock | 10.00 | 100.0 | 2.79 | gazebo | ackermann_twist_adapter, gazebo, gazebo_ros_laser_sensor, imu_plugin, limo_ackermann_controller, limo_ackermann_joint_states, robot_state_publisher |
| `/cmd_vel` | geometry_msgs/msg/Twist | n/a | n/a | n/a | - | ackermann_twist_adapter |
| `/imu_plugin/out` | sensor_msgs/msg/Imu | 83.26 | 12.0 | 0.77 | imu_plugin | - |
| `/joint_states` | sensor_msgs/msg/JointState | 83.26 | 12.0 | 0.83 | limo_ackermann_joint_states | robot_state_publisher |
| `/odom` | nav_msgs/msg/Odometry | 249.79 | 4.0 | 0.65 | limo_ackermann_controller | - |
| `/parameter_events` | rcl_interfaces/msg/ParameterEvent | n/a | n/a | n/a | _ros2cli_daemon_0_586676f1f43e488b9bd5464f2dd72245, ackermann_twist_adapter, gazebo, gazebo_ros_laser_sensor, imu_plugin, limo_ackermann_controller, limo_ackermann_joint_states, limo_topic_probe, robot_state_publisher | gazebo, gazebo_ros_laser_sensor, imu_plugin, limo_ackermann_controller, limo_ackermann_joint_states, robot_state_publisher |
| `/performance_metrics` | gazebo_msgs/msg/PerformanceMetrics | 4.95 | 202.0 | 2.02 | gazebo | - |
| `/robot_description` | std_msgs/msg/String | n/a | n/a | n/a | robot_state_publisher | - |
| `/rosout` | rcl_interfaces/msg/Log | n/a | n/a | n/a | _ros2cli_daemon_0_586676f1f43e488b9bd5464f2dd72245, ackermann_twist_adapter, gazebo, gazebo_ros_laser_sensor, imu_plugin, limo_ackermann_controller, limo_ackermann_joint_states, limo_topic_probe, robot_state_publisher | - |
| `/scan` | sensor_msgs/msg/LaserScan | 7.80 | 128.3 | 1.80 | gazebo_ros_laser_sensor | - |
| `/tf` | tf2_msgs/msg/TFMessage | 292.92 | 3.4 | 1.37 | limo_ackermann_controller, robot_state_publisher | - |
| `/tf_static` | tf2_msgs/msg/TFMessage | n/a | n/a | n/a | robot_state_publisher | - |

## /scan

- frame_id: `laser_link`
- angle: min -2.0944 rad (-120.0 deg), max 2.0944 rad (120.0 deg), increment 0.005826 rad (0.334 deg)
- range: 0.200 .. 8.000 m
- beams: 720 (angle span implies 720)
- inf 0.0556, NaN 0.0000, zero 0.0000 of the beams
- scan_time 0.00000 s, time_increment 0.000000 s
- beam runs blocked by the chassis (>= 3 beams):
  - index 311..350 (40 beams), -16.2 deg .. -3.2 deg

## /odom

- frame_id `odom` -> child_frame_id `base_link`
- pose [x y z] = [-0.0001, 1.0, 0.1439], yaw 0.0000 rad
- pose covariance diag: [1e-05, 1e-05, 1000000000000.0, 1000000000000.0, 1000000000000.0, 0.001]
- twist covariance diag: [1e-05, 1e-05, 1000000000000.0, 1000000000000.0, 1000000000000.0, 0.001]

## /odom/filtered

- **missing**

## /imu

- frame_id `imu_link`, 416 samples
- gyro z bias 0.00000 rad/s (stdev 0.00002) - valid only if the robot stood still during the probe
- **note**: /imu is not published here, measuring /imu_plugin/out instead

## TF

- /tf publishers: limo_ackermann_controller, robot_state_publisher
- /tf_static publishers: robot_state_publisher
- odometry TF key: `odom->base_link`

| transform | kind | count | Hz | stamp regressions | repeated stamps |
|---|---|---|---|---|---|
| `base_link->front_left_steer_link` | dynamic | 650 | 43.37 | 0 | 0 |
| `base_link->front_right_steer_link` | dynamic | 650 | 43.37 | 0 | 0 |
| `base_link->rear_left_wheel_link` | dynamic | 650 | 43.37 | 0 | 0 |
| `base_link->rear_right_wheel_link` | dynamic | 650 | 43.37 | 0 | 0 |
| `front_left_steer_link->front_left_wheel_link` | dynamic | 650 | 43.37 | 0 | 0 |
| `front_right_steer_link->front_right_wheel_link` | dynamic | 650 | 43.37 | 0 | 0 |
| `odom->base_link` | dynamic | 3746 | 249.58 | 0 | 0 |
| `base_link->depth_camera_link` | static | - | - | - | - |
| `base_link->imu_link` | static | - | - | - | - |
| `base_link->laser_link` | static | - | - | - | - |
| `depth_camera_link->depth_link` | static | - | - | - | - |

- **warning**: 2 nodes publish on /tf (limo_ackermann_controller, robot_state_publisher) - check that only one of them publishes odom->base_link

## base_link -> lidar

- frame `laser_link` via base_link->laser_link
- translation [x y z] = [0.1236, 0.0000, -0.0100] m
- rotation [roll pitch yaw] = [0.0000, 0.0000, 0.0000] rad

## /limo_status

- **missing** (expected in Gazebo, a real problem on the robot)

## /cmd_vel and safety interfaces

- `/cmd_vel` publishers: none
- `/cmd_vel` subscribers: ackermann_twist_adapter
- no joystick or stop related topic found
- no joystick or stop related service found

## nodes

- `/_ros2cli_daemon_0_586676f1f43e488b9bd5464f2dd72245`
- `/ackermann_twist_adapter`
- `/gazebo`
- `/gazebo_ros_laser_sensor`
- `/imu_plugin`
- `/limo_ackermann_controller`
- `/limo_ackermann_joint_states`
- `/limo_topic_probe`
- `/robot_state_publisher`

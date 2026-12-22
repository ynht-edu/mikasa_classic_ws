# mikasa_ws

![Two drones carrying a beam over the hurdle towards the pads](docs/media/banner.jpg)

Two simulated ArduPilot drones pick up a beam on tethers, carry it over a hurdle and place it on the pad named in a text prompt. It runs on ROS 2, Gazebo, ArduCopter SITL and MAVROS.

Flights and results: [docs/experiments.md](docs/experiments.md)

## Setup

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MAVROS 2, RViz 2
- ArduPilot with Copter SITL built, version Copter-4.7.2: [build instructions](https://github.com/ArduPilot/ardupilot/blob/master/BUILD.md)

```bash
cd mikasa_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
export ARDUPILOT_HOME=/path/to/ardupilot
```

In zsh, source `setup.zsh` instead of `setup.bash`. SITL runs `$ARDUPILOT_HOME/build/sitl/bin/arducopter`.

## Usage

```bash
# beam to the blue pad
ros2 launch mikasa_bringup demo.launch.xml

# beam starts 0.2 m to the side, turned 15 degrees
ros2 launch mikasa_bringup demo.launch.xml beam_offset_lat:=0.2 beam_yaw_deg:=15.0

# prompt changes to the red pad while carrying
ros2 launch mikasa_bringup demo.launch.xml pad_switch:=true

# one run without windows, result in runs/test/result.yaml
ros2 run mikasa_bringup fly.sh runs/test

# the test matrix of the report, tier A or B, one row per flight in runs/matrix/results.csv
ros2 run mikasa_bringup experiments.py runs/matrix A

# metrics of saved runs
ros2 run mikasa_eval metrics.py runs/test
```

| Argument          | Default | Meaning                                         |
| ----------------- | ------- | ----------------------------------------------- |
| `use_viz`         | `true`  | open RViz                                       |
| `headless`        | `false` | run Gazebo without its window                   |
| `beam_mass`       | `0.4`   | beam mass, kg                                   |
| `pad`             | `blue`  | pad in the first prompt, `blue` or `red`        |
| `beam_offset_lat` | `0.0`   | beam start offset, m                            |
| `beam_yaw_deg`    | `0.0`   | beam start yaw, deg                             |
| `pad_switch`      | `false` | change the prompt to the other pad while carrying |
| `pad_switch_delay` | `3.0`  | time from both latched to the change, s         |
| `eval_dir`        | empty   | folder for `result.yaml` and `ground_truth.csv` |
| `ardupilot_dir`   | `$ARDUPILOT_HOME` | ArduPilot folder                      |

`fly.sh` takes the same arguments after the folder. Settings are in `src/mikasa_bringup/config`.

## Packages

| Package             | Purpose                                           |
| ------------------- | ------------------------------------------------- |
| `mikasa_bringup`    | launch files and config                           |
| `mikasa_gz`         | Gazebo world, beam, drones and SITL               |
| `mikasa_mavros`     | MAVROS and the drone command bridge               |
| `mikasa_interfaces` | takeoff service                                   |
| `mikasa_perception` | finds the beam and the pads in the overhead image |
| `mikasa_transport`  | formation planner and scenario                    |
| `mikasa_eval`       | judges the run                                    |
| `mikasa_viz`        | RViz view                                         |

## Inputs and outputs

`uav_N` is `uav_1` or `uav_2`. Services are marked (srv), "in" means the package offers the service and "out" means it calls it.

**mikasa_gz**

| Name                                                     | Type                              | Direction |
| -------------------------------------------------------- | --------------------------------- | --------- |
| `/uav_N/payload/attach`, `/uav_N/payload/detach`         | `std_msgs/Empty`                  | in        |
| `/world/mikasa_transport/set_pose` (srv)                 | `ros_gz_interfaces/SetEntityPose` | in        |
| `/sensing/overhead/image_raw`                            | `sensor_msgs/Image`               | out       |
| `/sensing/overhead/camera_info`                          | `sensor_msgs/CameraInfo`          | out       |
| `/uav_N/payload/latch_state`                             | `std_msgs/String`                 | out       |
| `/uav_N/ground_truth/odom`, `/payload/ground_truth/odom` | `nav_msgs/Odometry`               | out       |
| `/payload/contacts`                                      | `ros_gz_interfaces/Contacts`      | out       |
| `/payload/tether_N/wrench`                               | `geometry_msgs/WrenchStamped`     | out       |

**mikasa_mavros**

| Name                                                               | Type                          | Direction |
| ------------------------------------------------------------------ | ----------------------------- | --------- |
| `/uav_N/control/pose_setpoint`                                     | `geometry_msgs/PoseStamped`   | in        |
| `/uav_N/control/velocity_setpoint`                                 | `geometry_msgs/TwistStamped`  | in        |
| `/uav_N/control/guided`, `arm`, `disarm`, `land`, `hold` (srv)     | `std_srvs/Trigger`            | in        |
| `/uav_N/control/takeoff` (srv)                                     | `mikasa_interfaces/Takeoff`   | in        |
| `/uav_N/mavros/setpoint_raw/local`                                 | `mavros_msgs/PositionTarget`  | out       |
| `/uav_N/mavros/local_position/pose`                                | `geometry_msgs/PoseStamped`   | out       |
| `/uav_N/vehicle/armed`                                             | `std_msgs/Bool`               | out       |
| `/uav_N/vehicle/mode`                                              | `std_msgs/String`             | out       |

**mikasa_perception**

| Name                                                           | Type                         | Direction |
| -------------------------------------------------------------- | ---------------------------- | --------- |
| `/sensing/overhead/image_raw`                                  | `sensor_msgs/Image`          | in        |
| `/sensing/overhead/camera_info`                                | `sensor_msgs/CameraInfo`     | in        |
| `/planning/phase` (only for the debug image)                   | `std_msgs/String`            | in        |
| `/perception/payload/eyelet_1`, `/perception/payload/eyelet_2` | `geometry_msgs/PointStamped` | out       |
| `/perception/pad/blue`, `/perception/pad/red`                  | `geometry_msgs/PointStamped` | out       |
| `/perception/debug_image`                                      | `sensor_msgs/Image`          | out       |

**mikasa_transport**, planner

| Name                                                           | Type                         | Direction |
| -------------------------------------------------------------- | ---------------------------- | --------- |
| `/mission/prompt`                                              | `std_msgs/String`            | in        |
| `/mission/ready`                                               | `std_msgs/Bool`              | in        |
| `/perception/payload/eyelet_1`, `/perception/payload/eyelet_2` | `geometry_msgs/PointStamped` | in        |
| `/perception/pad/blue`, `/perception/pad/red`                  | `geometry_msgs/PointStamped` | in        |
| `/uav_N/mavros/local_position/pose`                            | `geometry_msgs/PoseStamped`  | in        |
| `/uav_N/vehicle/armed`                                         | `std_msgs/Bool`              | in        |
| `/uav_N/vehicle/mode`                                          | `std_msgs/String`            | in        |
| `/uav_N/payload/latch_state`                                   | `std_msgs/String`            | in        |
| `/uav_N/control/pose_setpoint`                                 | `geometry_msgs/PoseStamped`  | out       |
| `/uav_N/payload/attach`, `/uav_N/payload/detach`               | `std_msgs/Empty`             | out       |
| `/uav_N/planning/path`                                         | `nav_msgs/Path`              | out       |
| `/planning/phase`                                              | `std_msgs/String`            | out       |
| `/planning/formation_error`                                    | `std_msgs/Float64`           | out       |
| `/uav_N/control/guided`, `arm`, `land` (srv)                   | `std_srvs/Trigger`           | out       |
| `/uav_N/control/takeoff` (srv)                                 | `mikasa_interfaces/Takeoff`  | out       |

**mikasa_transport**, scenario

| Name                                     | Type                              | Direction |
| ---------------------------------------- | --------------------------------- | --------- |
| `/uav_N/payload/latch_state`             | `std_msgs/String`                 | in        |
| `/mission/prompt`                        | `std_msgs/String`                 | out       |
| `/mission/ready`                         | `std_msgs/Bool`                   | out       |
| `/uav_N/payload/detach`                  | `std_msgs/Empty`                  | out       |
| `/world/mikasa_transport/set_pose` (srv) | `ros_gz_interfaces/SetEntityPose` | out       |

**mikasa_eval**

| Name                                                     | Type                         | Direction |
| -------------------------------------------------------- | ---------------------------- | --------- |
| `/mission/prompt`, `/planning/phase`                     | `std_msgs/String`            | in        |
| `/uav_N/ground_truth/odom`, `/payload/ground_truth/odom` | `nav_msgs/Odometry`          | in        |
| `/uav_N/payload/latch_state`                             | `std_msgs/String`            | in        |
| `/uav_N/control/pose_setpoint` (only for the log)        | `geometry_msgs/PoseStamped`  | in        |
| `/payload/contacts`                                      | `ros_gz_interfaces/Contacts` | in        |
| `/payload/tether_N/wrench` (only for the log)            | `geometry_msgs/WrenchStamped` | in       |
| `/eval/events`, `/eval/score`                            | `std_msgs/String`            | out       |

**mikasa_viz**

| Name                                                                  | Type                             | Direction |
| --------------------------------------------------------------------- | -------------------------------- | --------- |
| all topics of the packages above that RViz shows                      |                                  | in        |
| `/viz/scene/markers`, `/viz/drones/markers`, `/viz/setpoints/markers` | `visualization_msgs/MarkerArray` | out       |

## TF tree

From `ros2 run tf2_tools view_frames` with both drones in the air.

![TF tree](docs/tf_tree.png)

# PetDog – ROS 2 Quadruped Simulation

**ROS 2 Jazzy · Gazebo Sim 8 (Harmonic) · CHAMP · Python · SDF/URDF**

A ROS 2 workspace that simulates a 12-DOF quadruped (the Spot model from
[`spot_gazebo_ros2`](https://github.com/justyx404/spot_gazebo_ros2)) in Gazebo
Sim. The robot is driven with `/cmd_vel` through the CHAMP quadruped
controller. Joint states, odometry and LiDAR data are bridged into ROS 2.
I use this simulation as the reference for **PetDog**, my own servo-driven
quadruped. The repository also contains my sim-to-hardware tools, which turn
the simulated joint angles into servo commands for a Raspberry Pi.

<p align="center">
  <img src="docs/images/gazebo_spot_petdog_test.png" width="560" alt="Spot quadruped standing in the petdog_test Gazebo world">
</p>

> **Credit:** the robot model, Gazebo worlds, bridge configuration and the
> ROS 2 port of CHAMP come from
> [justyx404/spot_gazebo_ros2](https://github.com/justyx404/spot_gazebo_ros2)
> (Apache-2.0). The controller is
> [CHAMP](https://github.com/chvmp/champ) (BSD-3-Clause). The table below
> shows which parts are my own work. My changes to the upstream files are
> also on the `petdog` branch of my fork,
> [jishnuguttula/spot_gazebo_ros2](https://github.com/jishnuguttula/spot_gazebo_ros2/tree/petdog).

---

## What it does

- Builds a colcon workspace with the robot description, Gazebo world files,
  bridge configuration and the CHAMP controller.
- Launches Gazebo Sim with my flat test world (`petdog_test.sdf`), into
  which the robot is spawned from its SDF model, or with one of the
  upstream worlds (tunnel, mine, substation), which include the robot
  themselves.
- `quadruped_controller_node` (CHAMP) turns `geometry_msgs/Twist` commands on
  `/cmd_vel` into leg trajectories with inverse kinematics. It publishes them
  on `/spot/joint_trajectory`, and `ros_gz_bridge` forwards them to Gazebo's
  joint trajectory controller.
- Gazebo sends joint states, odometry, a 2D LiDAR scan and a 3D LiDAR point
  cloud back into ROS 2 through `ros_gz_bridge`. `robot_state_publisher`
  turns the joint states into `/tf`.
- My Python test nodes publish timed velocity commands and measure the
  robot's displacement and heading change from `/spot/odometry` in
  simulation time.
- My sim-to-hardware scripts subscribe to `/spot/joint_states` and map the 12
  simulated joints to the CHAMP joint convention. They then either publish
  servo commands (`/petdog/servo_cmd`) or stream them over SSH to a Raspberry
  Pi servo driver.

This project does **not** implement SLAM, Nav2, autonomous navigation or a
new gait. Upstream `spot_bringup` also contains launch files for third-party
LiDAR odometry and planners (DLO, FAST-LIO, FAR planner). I did not use or
test them here, and they need packages this workspace does not include.

## My contributions vs. upstream

My changes to upstream files (the rows marked **Fix in**, **Change in**
and **New** below) are also kept as commits on the `petdog` branch of my
fork, [jishnuguttula/spot_gazebo_ros2](https://github.com/jishnuguttula/spot_gazebo_ros2/tree/petdog),
where you can
[compare them with upstream](https://github.com/jishnuguttula/spot_gazebo_ros2/compare/champ...petdog).

| Part | Author | Notes |
|---|---|---|
| `src/spot_gazebo_ros2/` (spot_description, spot_gazebo, spot_bringup) | Yixiang Gao (upstream, Apache-2.0) | Robot SDF/URDF, worlds, bridge config, launch files |
| `src/spot_gazebo_ros2/champ*` (champ, champ_base, champ_config, champ_msgs) | Juan Miguel Jimeno (CHAMP, BSD-3); ROS 2 port by upstream | Quadruped controller, gait generator, kinematics |
| **Fix in** `champ/include/champ/leg_controller/phase_generator.h` | **Me** | Added a stance-phase branch for negative leg-clock values (see below) |
| **Change in** `spot_description/models/spot/model.sdf` | **Me** | Mesh URIs changed from `package://…/meshes/…` to relative `meshes/…`, so the model loads with `ros_gz_sim create -file` |
| **New** `spot_gazebo/worlds/petdog_test.sdf` | **Me** | Flat ground-plane test world |
| **Change in** `spot_bringup/launch/spot.gazebo.launch.py` | **Me** | Rewrites the relative mesh URIs to `package://spot_description/...` for `robot_description` only, so RViz can load the meshes while Gazebo still spawns the unchanged SDF |
| **Change in** `spot_description/hooks/*`, `spot_gazebo/hooks/*` | **Me** | Also export `GZ_SIM_RESOURCE_PATH`, the variable Gazebo Sim 8 reads (upstream only set the Ignition-era `IGN_GAZEBO_RESOURCE_PATH`), so the upstream worlds can find `package://spot_description/models/spot` |
| `scripts/sim_tests/` | **Me** | Odometry-based speed, turn, idle and full-sequence test nodes |
| `scripts/sim_to_hw/` | **Me** | Joint mapping from simulation to hardware, ROS relay, SSH mirror, dry-run checker |
| `hardware/pi/` | **Me** | Raspberry Pi servo driver (PCA9685), servo config and validator, gait script, mirror receiver |
| `src/petdog_walk/` | **Me** | Launch-only package that starts the servo driver and a gait script, or a gait in RViz |
| `docs/rviz/petdog_lidar.rviz`, `docs/images/` | **Me** | RViz view (robot model, TF, LiDAR) and README media |

### The gait-phase fix

CHAMP gives the two diagonal leg pairs a half-stride phase offset, so their
leg clocks can be negative. The original stance calculation only handled
positive clock values. The swing calculation only covered part of the
negative half-cycle. That left an interval where a leg had neither a stance
signal nor a swing signal. I added a branch that wraps the negative clock
into the stride period:

```cpp
else if(leg_clocks[i] < 0 &&
        (leg_clocks[i] + stride_period) > 0 &&
        (leg_clocks[i] + stride_period) < stance_phase_period)
    stance_phase_signal[i] =
        (leg_clocks[i] + stride_period) / stance_phase_period;
```

After this change the robot walked forward continuously and could stop and
start again in my tests. This is a fix to CHAMP's existing gait generator,
not a new gait. It is an empirical simulation result, not a proof that the
gap caused every earlier walking problem.

## Architecture

```mermaid
flowchart LR
    CMD["/cmd_vel<br/>(teleop or test scripts)"] --> CHAMP["quadruped_controller_node<br/>(CHAMP)"]
    CHAMP -->|/spot/joint_trajectory| BR["ros_gz_bridge"]
    BR -->|model/spot/joint_trajectory| GZ["Gazebo Sim 8<br/>Spot model: joint trajectory controller,<br/>gpu_lidar, IMU, odometry publisher"]
    GZ --> BR
    BR -->|/spot/joint_states| RSP["robot_state_publisher"] -->|/tf, /tf_static| VIZ["RViz"]
    BR -->|/spot/odometry| TESTS["scripts/sim_tests/*.py"]
    BR -->|/spot/lidar/scan<br/>/spot/lidar/points| VIZ
    BR -->|/spot/lidar/points| PCT["pointcloud_transform"] --> VP["/velodyne_points"]
    BR -->|/spot/joint_states| RELAY["scripts/sim_to_hw<br/>petdog_sim_relay / mirror_sender"]
    RELAY -->|/petdog/servo_cmd or JSON over SSH| PI["hardware/pi<br/>all_legs_servo_driver (PCA9685)"]
```

### ROS graph (live system)

![rqt_graph](docs/images/rqt_graph.png)

*Generated with rqt_graph's own dot-code generator (Nodes/Topics active,
debug and dead sinks hidden) while the simulation ran. `/lidar_viewer` is
RViz running `docs/rviz/petdog_lidar.rviz`; I renamed it because rqt_graph
hides nodes named `rviz`. `/cmd_vel` has no publisher in this snapshot
because nothing was driving the robot at that moment.*

## Topics

| Topic | Type | Direction | Publisher → Subscriber(s) |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS | teleop / `scripts/sim_tests` → `quadruped_controller_node` |
| `/spot/joint_trajectory` | `trajectory_msgs/JointTrajectory` | ROS → GZ | `quadruped_controller_node` → `ros_gz_bridge` |
| `/spot/joint_states` | `sensor_msgs/JointState` | GZ → ROS | `ros_gz_bridge` → `robot_state_publisher`, `petdog_sim_relay`, `petdog_mirror_sender` |
| `/spot/odometry` | `nav_msgs/Odometry` | GZ → ROS | `ros_gz_bridge` → `scripts/sim_tests/*`, RViz |
| `/spot/lidar/scan` | `sensor_msgs/LaserScan` | GZ → ROS | `ros_gz_bridge` → RViz |
| `/spot/lidar/points` | `sensor_msgs/PointCloud2` | GZ → ROS | `ros_gz_bridge` → `pointcloud_transform`, RViz |
| `/velodyne_points` | `sensor_msgs/PointCloud2` | ROS | `pointcloud_transform` (cloud transformed into `base_link`) |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | ROS | `robot_state_publisher` |
| `/clock` | `rosgraph_msgs/Clock` | GZ → ROS | `ros_gz_bridge` (all nodes use `use_sim_time`) |
| `/imu/data` | `sensor_msgs/Imu` | GZ → ROS | `ros_gz_bridge` |
| `/spot/camera/*` | `sensor_msgs/Image`, `CameraInfo` | GZ → ROS | `ros_gz_bridge`; `thermal_to_rgb` → `/spot/camera/thermal_rgb` |
| `/petdog/servo_cmd` | `sensor_msgs/JointState` | ROS | `petdog_sim_relay` or `petdog_mirror_receiver` → `all_legs_servo_driver` |
| `/petdog/shutdown`, `/petdog/estop` | `std_msgs/Bool` | ROS | operator → `all_legs_servo_driver` |

The LiDAR scan frame is `lidar_link`, published by `robot_state_publisher`.
The scan covers −π…π, range 0.08–100 m. Odometry uses frame `/odom_spot` →
`base_link`.

## Repository layout

```
PetDog_github/
├── src/
│   ├── spot_gazebo_ros2/        # upstream (Apache-2.0) + CHAMP (BSD-3), with my 5 changes listed above
│   │   ├── spot_description/    # model.sdf / model.urdf, meshes
│   │   ├── spot_gazebo/         # worlds (petdog_test.sdf is mine)
│   │   ├── spot_bringup/        # spot.gazebo.launch.py, spot_bridge.yaml, pointcloud_transform, thermal_to_rgb
│   │   └── champ, champ_base, champ_config, champ_msgs
│   └── petdog_walk/             # my launch package for the real robot (needs champ_description, see Limitations)
├── scripts/
│   ├── sim_tests/               # my odometry test nodes (speed, turn, idle, complete sequence)
│   └── sim_to_hw/               # my sim → servo mapping, relay and SSH mirror
├── hardware/pi/                 # my Raspberry Pi side: servo driver, config + validator, gait, mirror receiver
└── docs/
    ├── images/                  # screenshots used in this README
    └── rviz/petdog_lidar.rviz   # RViz view: robot model, TF, LiDAR scan and point cloud
```

## Prerequisites

- Ubuntu 24.04, ROS 2 Jazzy (`ros-jazzy-desktop`)
- Gazebo Sim 8 (Harmonic) with `ros_gz` for Jazzy
- `colcon` and `rosdep`

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-sdformat-urdf python3-colcon-common-extensions python3-rosdep
```

The other dependencies (PCL, `robot_state_publisher`, `xacro`, …) can be
installed with rosdep (see Build).

## Build

```bash
git clone https://github.com/jishnuguttula/PetDog-ROS2-Quadruped-Simulation.git
cd PetDog-ROS2-Quadruped-Simulation
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

There are two ways to start the simulation:

- **Option A: my flat test world** (`petdog_test.sdf`, light, recommended).
  Start the world, then spawn the robot in a second terminal.
- **Option B: an upstream world** (`simple_tunnel.sdf` is the default;
  `edgar_mine.sdf` and `electrical_substation.sdf` also work). These worlds
  already include the robot, so there is no spawn step. They are much
  heavier, and the tunnel and substation download models from
  [Gazebo Fuel](https://app.gazebosim.org) the first time (internet needed).

### Option A: `petdog_test` world

**Terminal 1: Gazebo world, bridge, CHAMP controller, robot_state_publisher**

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch spot_bringup spot.gazebo.launch.py world_file:=petdog_test.sdf rviz:=false
```

**Terminal 2: spawn the robot (once per simulation)**

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run ros_gz_sim create -world petdog_test \
  -file $(ros2 pkg prefix spot_description)/share/spot_description/models/spot/model.sdf \
  -name spot -x 0 -y 0 -z 0.5
```

### Option B: an upstream world

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch spot_bringup spot.gazebo.launch.py                              # simple_tunnel (default)
ros2 launch spot_bringup spot.gazebo.launch.py world_file:=edgar_mine.sdf    # or the mine
ros2 launch spot_bringup spot.gazebo.launch.py world_file:=electrical_substation.sdf
```

Add `rviz:=true` to any of these to open RViz as well.

### Unpause

Gazebo starts **paused**. Press ▶ in the Gazebo window, or call the world
control service. The world name is the `<world name=…>` in the SDF:
`petdog_test`, `simple_tunnel`, `edgar_mine` or `electrical_substation_v3`.

```bash
gz service -s /world/petdog_test/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: false'
```

**Drive it**

```bash
# forward
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.20}}"
# turn with a small forward component (reduces drift, see results)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.15}}"
# stop
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

`ros2 run teleop_twist_keyboard teleop_twist_keyboard` also works, because
the controller listens on `/cmd_vel`.

**Measure motion with the test nodes**

```bash
python3 scripts/sim_tests/speed_test_020.py        # 0.20 m/s forward, reports displacement / heading
python3 scripts/sim_tests/turn_comp_test.py        # +0.15 rad/s turn with 0.05 m/s forward
python3 scripts/sim_tests/complete_movement_test.py  # walk / stop / turn left / walk / turn right sequence
```

**View the LiDAR in RViz**

```bash
rviz2 -d docs/rviz/petdog_lidar.rviz --ros-args -p use_sim_time:=true
```

## Results

### Checked on a clean build of this repository (2026-12-17)

| Check | Result |
|---|---|
| `colcon build` from an empty build/install | ✅ 8 packages finished in 24 s; only a CMake/PCL policy warning from upstream |
| Launch `petdog_test.sdf`, spawn robot | ✅ `Entity creation successful`; robot stands |
| `/clock`, `/spot/joint_states` | ✅ publishing |
| `/spot/odometry`, `/spot/lidar/scan`, `/spot/lidar/points` | ✅ publishing once the simulation is unpaused (scan returns real ranges from obstacles) |
| `/cmd_vel` → walking | ✅ with 0.2 m/s commanded, odometry `x` went from 0.00 m to 2.36 m |
| RViz robot model | ✅ all meshes load (0 "Could not load resource" errors) after the launch-file URI fix |
| Upstream worlds, launched from a clean shell (only ROS + workspace sourced) | ✅ `simple_tunnel` (default), `edgar_mine`, `electrical_substation`: no Gazebo errors, robot present, joint states / odometry / LiDAR scan publishing after unpause |
| Walking in `simple_tunnel` | ✅ with 0.2 m/s commanded, the robot moved 0.81 m along its heading; the LiDAR scan returned tunnel walls out to 74 m |
| Real-time factor on the test laptop (integrated graphics) | ≈ 0.2, so wall-clock topic rates are lower than nominal |

<p align="center">
  <img src="docs/images/gazebo_lidar_test_obstacles.png" width="380" alt="Gazebo: robot surrounded by temporary obstacles">
  <img src="docs/images/rviz_lidar_scan.png" width="560" alt="RViz: LaserScan and PointCloud2 from the simulated LiDAR">
</p>

*Left: Gazebo, with five static boxes and cylinders spawned at runtime only
for this screenshot (they are not part of `petdog_test.sdf`). Right: the
same moment in RViz (`docs/rviz/petdog_lidar.rviz`, fixed frame
`base_link`). Red spheres are `/spot/lidar/scan`; the height-coloured points
are `/spot/lidar/points`. The yellow rings are ground returns.*

<p align="center">
  <img src="docs/images/rviz_robot_model.png" width="620" alt="RViz: Spot robot model with meshes, TF frames and LiDAR ground returns">
</p>

*RViz (`docs/rviz/petdog_lidar.rviz`) showing the robot model with all its
meshes loaded from `robot_description`, plus TF frames and the LiDAR's
ground returns.*

<p align="center">
  <img src="docs/images/gazebo_simple_tunnel.png" width="560" alt="Spot robot inside the simple_tunnel world in Gazebo">
</p>

*The robot in the default `simple_tunnel` world (screenshot brightened;
the tunnel is dark).*

### Recorded during development (my test log, `scripts/sim_tests`)

Speeds are horizontal displacement ÷ elapsed **simulation** time over about
3.5 s. Each command ran twice unless noted. These are observed simulation
values, not calibrated performance figures.

| Command | Measured speed | Heading change |
|---|---|---|
| `linear.x = 0.10` m/s | 0.042 – 0.045 m/s | −1.8° / +0.5° |
| `linear.x = 0.15` m/s | 0.085 – 0.087 m/s | ≈ 0° / +0.35° |
| `linear.x = 0.20` m/s | **0.127 m/s** (most repeatable) | +0.30° / +0.42° |
| `linear.x = 0.25` m/s | 0.165 – 0.175 m/s | +3.9° / −3.0° |

| Turn command | Horizontal drift | Heading change |
|---|---|---|
| `angular.z = +0.30`, `linear.x = 0` (1 run) | 0.157 m | +36.2° |
| `angular.z = ±0.15`, `linear.x = 0` | 0.148 – 0.185 m | +19.2° / +20.9° / −16.5° |
| `angular.z = ±0.15`, `linear.x = 0.05` | **0.027 – 0.035 m** | +18.4° / +15.4° / −13.3° |
| zero command (idle test) | 0.000 m | 0.00° |

Adding a small forward velocity while turning reduced drift from about
15–19 cm to about 3 cm in these intervals. The robot still does not turn
perfectly in place, and the cause of the turning bias has not been
identified.

## Sim-to-hardware (experimental)

PetDog is a 12-servo quadruped driven by a PCA9685 board on a Raspberry Pi
(ROS 2 Humble). The laptop runs Jazzy. The two DDS versions don't
interoperate here, so the live mirror sends JSON lines over SSH instead of
ROS messages.

- `scripts/sim_to_hw/petdog_joint_map.py`: maps Spot joint names to CHAMP
  names. It re-centres the simulated stand pose on the hardware neutral and
  scales the motion by `amplitude` (default 0.5).
- `scripts/sim_to_hw/play_petdog.py`: a dry run that reports the servo angle
  the driver would command for each frame of a recorded walk. It also flags
  clipping. It imports no ROS or hardware libraries.
- `scripts/sim_to_hw/petdog_sim_relay.py`: relays `/spot/joint_states` to
  `/petdog/servo_cmd`, using CHAMP joint names.
- `scripts/sim_to_hw/petdog_mirror.sh` + `petdog_mirror_sender.py`: send the
  simulated joints over SSH to `hardware/pi/petdog_mirror_receiver.py`
  (`test` mode only prints). Set `PETDOG_PI=user@host`, and optionally
  `PETDOG_PI_DIR` (default `~/petdog_hw`), the folder on the Pi that holds
  `hardware/pi/*`.
- `hardware/pi/all_legs_servo_driver.py`: a state machine with config
  validation, ramped start-up and shutdown, rate limiting, a single-publisher
  check and a latched e-stop. It requires `robot_on_stand:=true`.

> ⚠️ The servo offsets and directions in `petdog_servo_config.json` are
> marked **provisional** in the code. The servos have no brakes or position
> feedback, so the robot must be on a stand. I did not run the hardware path
> as part of the clean-build check above.

## Limitations

- **The upstream worlds are heavy.** The tunnel and substation need
  Gazebo Fuel models (downloaded once, then cached). On the test laptop, the
  first `electrical_substation` launch had the Gazebo server exit during
  start-up; the second launch worked. The walking measurements in this
  README come from `petdog_test`.
- **Gazebo starts paused.** Until you unpause, odometry and sensor topics
  don't publish (joint states and `/clock` do).
- **Commanded speed ≠ actual speed** (about 0.127 m/s for a 0.20 m/s
  command). Turning in place translates the body; a small forward component
  reduces this but doesn't remove it.
- **Performance:** on the test laptop (integrated graphics, software
  rendering) the real-time factor was about 0.2.
- **`petdog_walk` depends on `champ_description`.** That package is part of
  [CHAMP](https://github.com/chvmp/champ) and isn't in this workspace, so
  `view_walk.launch.py` needs it installed separately. `petdog_walk` builds
  without it.
- **Not included and not claimed:** SLAM, Nav2, autonomous navigation, path
  planning, or a new gait. The upstream DLO / FAST-LIO / FAR-planner launch
  files are left as they were and not tested.

## Credits and licenses

- [spot_gazebo_ros2](https://github.com/justyx404/spot_gazebo_ros2) by
  Yixiang Gao: Apache License 2.0 (`src/spot_gazebo_ros2/LICENSE`)
- [CHAMP](https://github.com/chvmp/champ) by Juan Miguel Jimeno:
  BSD 3-Clause (`src/spot_gazebo_ros2/champ/include/champ/LICENSE`)
- The Spot robot model and meshes come with the upstream repository. Spot is
  a Boston Dynamics robot; this project is not affiliated with Boston
  Dynamics.
- My own code (`scripts/`, `hardware/`, `src/petdog_walk/`, `docs/`) is
  licensed under Apache License 2.0 ([LICENSE](LICENSE)); see
  [NOTICE](NOTICE).

## Author

**Jishnu Guttula**, robotics software / ROS 2
[LinkedIn](https://www.linkedin.com/in/jishnu-guttula) · [GitHub](https://github.com/jishnuguttula)

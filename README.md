# HDU pneumatic soft crawler

This ROS 2 Humble package simulates the six-bellows HDU crawler in Gazebo Classic 11 on Ubuntu 22.04. The [Gazebo recording](results/crawler_demo.mp4) shows four steps across a calibrated mat. The rear plate starts on the amber line. The turquoise line is 200 mm ahead. Small ruler ticks are 10 mm apart.

## Start the simulation

**On this Windows machine**, double-click `Run_Crawler.cmd`. It uses the Ubuntu-22.04 WSL distribution. The launcher builds in a dedicated Linux cache and opens Gazebo. A normal run waits three simulated seconds, crawls for four 4-second cycles, then rests. Use **Edit → Reset World** or the ROS reset command below to replay. Close the window or press Ctrl+C in its terminal to stop.

**From Ubuntu or WSL**, run the helper from the package directory. The launcher prints the command for sourcing its workspace in a second terminal.

```bash
cd /mnt/z/ROS2/HDU_2026/hdu_crawler_sim
bash run.sh
```

For another experiment, close the current instance, then run one of these commands.

```bash
bash run.sh gait:=left cycles:=2
bash run.sh gait:=right cycles:=2
bash run.sh gait:=reverse cycles:=2
bash run.sh course:=rubble camera:=true
bash run.sh gui:=false fast:=true
bash run.sh --show-args
```

The rubble course has a gap between collidable blocks. Try `cycles:=8` to drive into the obstruction beyond the gap. The model can push against obstacles and slip. Its joints allow extension and in-plane yaw only.

## Build in a separate colcon workspace

Skip this section if using the launcher. On a machine with the ROS 2 Humble package repository configured, the following packages supply the build tools, Gazebo Classic and the ROS plugins.

```bash
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs ros-humble-ament-cmake-pytest
```

Place this package under `~/hdu_ws/src/hdu_crawler_sim`. Run the following from a fresh Ubuntu terminal.

```bash
source /opt/ros/humble/setup.bash
cd ~/hdu_ws
colcon build --packages-select hdu_crawler_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select hdu_crawler_sim --return-code-on-test-failure
colcon test-result --verbose
ros2 launch hdu_crawler_sim crawler.launch.py
```

The Python scene generator builds a self-contained SDF world at launch. It uses local primitives and a [Gazebo Classic model plugin](https://classic.gazebosim.org/tutorials?cat=connect_ros&tut=ros_gzplugins). It requires `gzserver`, `gzclient` and `gazebo_ros`. The `ros_gz_sim` launcher targets a different simulator.

## Measure a run

With the default simulation running, open a second Ubuntu terminal. Source the install path printed by the launcher, or run `source ~/hdu_ws/install/setup.bash` for the manual build. Use the same ROS domain as the simulation.

```bash
ros2 run hdu_crawler_sim measure --reset --csv trial.csv
```

This resets the current Gazebo simulation, waits for the three-second settling interval, and records rear-plate odometry for 16 simulated seconds. Leave Gazebo unpaused. Choose a new CSV filename for each run, or omit `--csv trial.csv` for a console result. Set `--start` to the launch delay and `--duration` to the cycle count times the period when testing other timings. The reset service affects the whole simulated world.

| Trial | Measured result in Gazebo |
| --- | --- |
| Forward, 4 cycles at 21 kPa | +200.80 mm in 16 s, 12.55 mm/s |
| Reverse, 2 cycles | −97.98 mm in 8 s |
| Left and right, 2 cycles each | +23.87° and −23.87° rear heading |
| Forward, grippers at 0 kPa, 1 cycle | +20.46 mm with passive friction alone |
| Forward, bellows at 0 kPa, 1 cycle | Under 0.01 mm of motion |
| [Rubble course](results/rubble_32s.csv), 8 cycles | +272.48 mm along x and +44.41 mm along y in 32 s. The robot slipped sideways against the block |

The [straight-run CSV](results/straight_16s.csv) contains 401 poses at 25 Hz from one of two repeat runs. The prototype in slide 15 travelled 200 mm in 16 seconds. The controller settings were selected using that benchmark, so the agreement is a calibration check. It gives no independent evidence of performance on other surfaces. The video uses the same gait with a shorter lead-in.

## Controls and telemetry

| Launch argument | Default | Meaning |
| --- | --- | --- |
| `gait` | `forward` | `forward`, `left`, `right`, `reverse` or `idle` |
| `cycles` | 4 | Set 0 to repeat until stopped |
| `period`, `delay` | 4, 3 | Cycle and initial delay in seconds |
| `pressure_kpa`, `grip_kpa` | 21, 40 | Simulated bellows and gripper pressure limits, 0–25 and 0–40 kPa |
| `course` | `bench` | Marked bench or `rubble` |
| `sensors` | true | Head IMU and 360-ray 2D LiDAR |
| `camera`, `overview` | false | Head and bench cameras. Both use OpenGL. Head camera requires `sensors:=true` |
| `gui`, `paused`, `fast` | true, false, false | Window, start paused, unlimited real-time update rate |

For live control start `bash run.sh gait:=idle`. Send one command stream at a time from the sourced second terminal. Ctrl+C stops the publisher. After one simulated second without commands the controller vents all chambers. Manual commands override the demo until a simulation reset.

```bash
# Forward with a gentle left turn
ros2 topic pub -r 10 /crawler/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0125}, angular: {z: 0.04}}'

# Direct regulator targets in circuit order V1, V2, V3, V4
ros2 topic pub -r 10 /crawler/valves_kpa std_msgs/msg/Float64MultiArray \
  '{data: [40.0, 10.0, 15.0, 0.0]}'

# Reset after stopping the publisher
ros2 service call /reset_simulation std_srvs/srv/Empty '{}'
```

Twist inputs scale the stroke and the left–right pressure difference. Positive x drives forward. Positive z requests a left turn. The controls saturate at ±0.0125 m/s and ±0.12 rad/s. These are command scales. Actual velocity depends on contact, load and slip. Turning requires a nonzero travel command. Direct pressure commands use the order **rear gripper, left row, right row, front gripper** and clamp each value to its simulated range.

| ROS 2 output | Contents |
| --- | --- |
| `/crawler/odom` | Ground-truth rear-plate pose and velocity in Gazebo, 25 Hz |
| `/crawler/joint_states` | Three slides in m and three bends in rad, ordered from rear to front |
| `/crawler/strain` | Centre slide extension divided by its 50 mm resting length |
| `/crawler/pressure_kpa`, `/crawler/phase` | Four lagged chamber pressures and the current gait phase |
| `/crawler/scan`, `/crawler/imu` | LaserScan at 10 Hz and Imu at 100 Hz |
| `/crawler/camera/image_raw`, `/crawler/camera/camera_info` | Optional 480 × 270 head camera at 10 Hz |
| `/crawler/overview/image_raw` | Optional external bench view at 960 × 540 and 15 Hz |
| `/tf`, `/clock` | Simulation time and transforms from `odom` to the tail (`base_link`), plates and head sensors |

## Model and assumptions

Slide 7 introduces the proposed research. Slides 9–10 specify the mechanism, four valves and six-phase inchworm gait. The rear foot grips while the body extends. Both feet briefly grip, then the rear releases. The front foot holds as the body contracts, then releases. Steering changes the pressure in one row. Reverse travel swaps the two anchors.

Slide 14 gives a 325.7 × 105.4 × 74.3 mm resting envelope, 54 mm between rows, and three nominal 50 mm sections. The pressure tables in [actuator.hpp](src/actuator.hpp) interpolate the plotted deformation and bending angle. At 25 kPa an unloaded section can extend about 20.3 mm. Three such sections give about 61 mm before slip. The default trial uses 21 kPa for the bellows and 40 kPa for the grippers.

This is a reduced-order model of soft actuation. For each section, the prismatic displacement is `x` and the yaw angle is `θ`. The two estimated extensions are `x − 0.027θ` and `x + 0.027θ` in metres. Each bellows generates a spring force from the difference between its pressure-dependent free extension and its estimated extension, with viscous damping. The force sum drives the slide. Their difference times the 27 mm lever arm drives yaw. Gazebo solves the moving links and ground contacts. The [folds and fingers](src/skin.hpp) follow the computed motion visually.

| Assumed parameter | Value or approximation |
| --- | --- |
| Mass including head | 0.68 kg distributed across four plates and three intermediate links |
| Axial stiffness and damping per bellows | 350 N/m and 6 N·s/m |
| First-order filling and venting time constants | 190 and 160 ms for bellows, 65 ms for grippers |
| Ground contact | Effective ODE pad friction varies with velocity direction and gripper curl. The gripped pad adds up to 2.4 to the coefficient |
| Bench solver | ODE QuickStep, 1 ms time step, 100 iterations |

Adjust contact and actuator constants in [actuator.hpp](src/actuator.hpp). Edit dimensions, masses, sensor placement and the obstacle course in [scene.py](hdu_crawler_sim/scene.py). Rebuild after changes. Gripper contact uses an equivalent pad, and body collisions use rigid envelopes. The model omits silicone stress fields, individual bristle deformation, pneumatic flow through tubing, and vertical articulation. The head sensors provide simulated data. SLAM, detection and a calibrated strain-feedback controller are outside this simulation.

## Troubleshooting

- If WSL has no working display, use `bash run.sh gui:=false` with both cameras off. With WSLg, use the normal desktop display. The Qt offscreen platform cannot host the Gazebo Classic window here.
- A warning that only local models are available is expected. The test bench needs no model downloads.
- For smoother WSL camera transport, subscribe to `/crawler/overview/image_raw/compressed`. The included MP4 was captured from this stream.
- If another Gazebo Classic instance is using the default master, stop it or choose a different `GAZEBO_MASTER_URI` and `ROS_DOMAIN_ID` for this experiment in both terminals.

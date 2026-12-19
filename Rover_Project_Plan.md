# Autonomous Rover for Terrain Exploration
## Simulation and development plan

Aniket Nagare, Sushant Kokane, Saloni Gaikwad and Shreya Kamble  
B.E. Robotics and Automation, Zeal College of Engineering and Research, Pune

**Goal.** Select a destination on a local offline map, let a six-wheel rover navigate to it without a GPS feed, and return time-stamped video, the route travelled and an updated LiDAR map. Demonstrate how the local planner handles an obstacle that was missing from the original map.

**Simulation model.** The workspace uses your uploaded [OSR source](https://github.com/helloboss105/Autonomous-Rover/tree/main/src/ROS) on ROS 2 Humble and Gazebo Classic 11. Its 150 mm wheels, six drives and four steering joints retain the repository geometry. The primary rocker pivots are fixed and the two secondary joints can move. The link masses total 42 kg. Reconcile each link inertia and mass with the intended 20 kg prototype before using simulations for motor sizing. No physical performance has been established.

**What is available now.** The starter adds a test range, manual mode, a mapping mode, Nav2 mission scripts, a camera viewer and an experimental policy preview. The offline checks are recorded in validation.txt. The demonstration below is a test protocol. Runtime performance still needs measurement.

## 1. What the first demonstration should show

1. Open the Mars-like range in Gazebo. Verify wheel direction, braking and steering by keyboard, then approach the training inclines one at a time.
2. Restart at the surveyed origin. Display the prior occupancy grid and live scan in RViz. Select a point on the grid or use the supplied checkpoints at (6, 0), (13, 0) and (20, 0) metres.
3. Point out the known rock near (4, 0). The planned path should bend around it before the local sensors reach it. A second rock at (10.6, 0.1) is deliberately absent from the prior. Compare paths before and after LiDAR observes it.
4. Watch the base station video. In shadow mode, show the learned local trajectory beside the Nav2 path without allowing it to drive. Confirm stale input clears the preview. Leave policy control disabled until the candidate checks described below have passed.
5. Save the new occupancy map and pose graph. Replay a run with its camera and scan timestamps. Compare route completion, contact events, interventions and time with the baseline. Show failed runs as well as successful ones.

The checkpoint positions span 20 m along the x-axis. Detours will increase actual distance. Ten runs per condition are a proposed pilot, not evidence of reliability.

## 2. System responsibilities

| Component | Inputs | Output and responsibility |
| --- | --- | --- |
| Gazebo | World geometry, gravity, wheel commands | Dynamics and simulated sensors. Simulator truth is reserved for scoring. |
| Rover motion | Wheel rotation and IMU | The starter integrates middle wheel velocities with a nominal 0.506 m track. The IMU gates excessive tilt. The physical integration should fuse wheel odometry and IMU yaw rate in one filter. |
| Offline site map | Surveyed occupancy grid in metres | A separate map server publishes /prior_map. It supplies known obstacles and no-go areas to the global costmap. |
| Live SLAM | Laser scans and odometry transforms | SLAM Toolbox estimates map to odom and publishes /map. It maintains a pose graph throughout the mission. |
| Global planner | /prior_map, live LiDAR obstacles, current pose and destination | Nav2 plans to each map waypoint and replans when observed obstacles change the route. |
| Local baseline | Current scan, pose and global route | The installed Nav2 controller follows the path and handles short-range avoidance. |
| Camera link | 640 × 360 RGB at a requested 12 Hz | The rover adapter JPEG-encodes frames with the original capture time. Record ROS topics at the source. |
| Base station | Received frames, three laser sectors, route bearing | The prototype computes visual contrast features and uses a learned Q-table to rank five short trajectories. It publishes the selected arc for inspection. |
| Command adapter | One selected command source, timestamps, proximity, tilt | In navigation mode the rover stops on old commands, missing scans, missing IMU data or excessive tilt. In deployment this must be supplemented by independent hardware measures. |

The prototype uses a flat, metric map frame. The transform chain is map to odom to base_footprint to base_link to laser. SLAM Toolbox owns the first transform. The motion node owns the second. Do not also launch AMCL or a second odometry broadcaster. When introducing an EKF, disable the motion node’s odometry TF output and feed raw wheel odometry to the EKF. Choose one transform publisher at each edge.

## 3. Using an offline map of Pune

Start with a surveyed part of the campus. A map of the whole city provides context but does not reveal where the rover is or which surfaces are traversable.

- **First option, map the test site.** Drive the rover with teleoperation and record the occupancy grid plus the serialized SLAM Toolbox graph. On a later visit, load the graph into mapping mode and initialise at a known pose using mapped landmarks or a marked start station. Confirm scan-to-wall alignment before allowing motion. This later-visit configuration is an integration step, not enabled by default.
- **If the starting map is geographic.** Project map landmarks and goals into the same local metric coordinates using a suitable GIS projection, such as WGS 84 / UTM zone 43N for the Pune area. Convert permitted terrain and known obstacles into a map-server occupancy grid with correct resolution and origin. Road tiles alone do not contain clearance, kerbs or drop-offs.
- **Register the map.** Match at least three non-collinear landmarks visible both on the projected site map and in the LiDAR map. The supplied align.py fits a 2D rotation and translation. It rejects excessive residuals and writes goals in metres. Also check an independent fourth landmark. This does not replace pose estimation.
- **Known start matters.** In the included world the spawn and the SLAM start pose coincide at (0, 0), facing +x. An arbitrary outdoor spawn requires relocalisation or a measured initial pose. Stop if the scan and expected landmarks disagree. Correct the alignment rather than accepting a visually plausible route.
- **Maintain separate versions.** Preserve the original prior. The changing LiDAR map and graph belong to a particular mission. In this starter the global planner receives the static prior plus current laser observations. There is no automatic permanent merge of live obstacles into the original site map.

## 4. Terrain and hardware validation

The range resembles Mars but uses Earth gravity, 9.81 m/s². The flat navigation corridor has rocks and a bypass. Eight test lanes start at y = 6 m and climb in the +y direction. Each rises 1.1 m and has a short top platform. The 50°, 55° and 60° sections are intentional limit tests. The prior marks the ramp area off limits for autonomous runs. Drive the ramp lanes manually, stopping before the end of each platform.

| Nominal angle | 5° | 10° | 15° | 25° | 35° | 50° | 55° | 60° |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Lane centre x (m) | −7 | −5 | −3 | −1 | 1 | 3 | 5 | 7 |
| Minimum ideal friction coefficient, tan(angle) | 0.09 | 0.18 | 0.27 | 0.47 | 0.70 | 1.19 | 1.43 | 1.73 |

The friction bound assumes steady motion on a uniform incline with no rolling loss. Real climbing also depends on drive torque, contact distribution, wheel slip, centre of gravity and rollover limits. Simulator friction settings are engine-dependent. The supplied model uses velocity-driven joints and simplified contacts. It cannot establish the real rover’s maximum grade. A 60° incline is approximately 173% grade. A 60% grade is only 31°.

A horizontal 2D scanner cannot measure every slope, hole or ledge. Keep steep areas excluded until a validated terrain model can mark slope and drop-off hazards. Start with IMU tilt, compare wheel motion with scan matching to flag slip, and evaluate monocular traversability against surveyed ground truth. Sloped scans also distort a 2D map. Use a level corridor for the first mapping benchmark.

## 5. Camera processing and reinforcement learning

**First baseline.** Compare Nav2 alone to the same routes with the learning module in shadow mode. Each decoded frame yields three visual features from contrast against the lower image region. Shadows and dust can fool this cue. A single frame does not provide trustworthy metric depth.

**Starter policy.** The included table uses seven target-bearing bins, eight laser masks and eight image masks. It scores five actions, comprising three forward arcs and two in-place turns. The station startup routine runs seeded tabular Q-learning on a small synthetic transition model with a reward for progress and a penalty for blockage, poor visual terrain or excessive turning. The preview masks blocked forward sectors and publishes a two-second candidate on /suggested_arc. Nav2 remains in control. This synthetic policy has no Gazebo training or depth estimation. Before enabling a learned controller, sample the swept footprint along each arc against both costmaps, reject stale transforms and proposals, enforce acceleration and steering limits and implement a single command arbiter. Test loss of the station and recovery from blocked paths in simulation.

**Next experiment.** Adapt a Gymnasium environment to the actual rover in Gazebo. Reset each episode to a known spawn. Use a short history of images, laser ranges, yaw rate, pitch, speed and relative goal bearing. Train a PPO policy on the laptop to propose bounded local arcs. Score distance reduction and checkpoint completion, penalise obstacle contact, high slip, interventions and control oscillation. Keep route planning and collision constraints separate. Freeze the policy for evaluation. Do not update its weights during a scored mission.

**Network behaviour.** Process every frame that reaches the station, discard stale control results, and record camera data on the rover computer for replay. Wireless video may lose frames. Compare frame counts and capture times at both computers to measure that loss. If complete mission footage is required, retain a local recording and transfer it after the run. Verify the 95th-percentile delay, frame gaps and response to a disconnected station. The prototype only checks message age and data freshness, with no hardware watchdog. Do not connect it to real motor controllers.

## 6. Suggested eight-week programme

| Week | Work | Evidence needed before moving on |
| --- | --- | --- |
| 1 | Inspect the real rover description and launch files. Verify the simulator and bridge versions. | All wheel joints match their controllers. Spawn, left, right and stop work. |
| 2 | Drive the flat course and the eight slope lanes. Check collision geometry and gravity. | Logged tilt, wheel rotation, simulated ground travel and any loss of contact. |
| 3 | Verify the frame tree and LiDAR alignment. Map the course while driving manually. | A readable occupancy grid and a pose graph that can be reloaded. |
| 4 | Load the prior, select offline goals and run Nav2. | A route around known rocks, a replan at the unlisted rock and a logged response when no route exists. |
| 5 | Stream camera frames and record mission topics. | Timestamped footage, measured frame loss, latency and link interruption response. |
| 6 | Evaluate the starter policy in shadow mode. Build the Gazebo training adapter. | Overlay of proposed arcs, logged rejection reasons and a repeatable training setup. |
| 7 | Train and compare policies on unseen terrain layouts. | Run logs on matched routes and seeds. Keep evaluation episodes separate from training. |
| 8 | Repeat the benchmark and demonstrate the project. | Results table, replay, updated map, expense report and limitations. |

## 7. Measurement and failure cases

Log start pose, world version, policy version, controller, run number and random seed. Use simulator ground truth only after the run to score outcomes. Count goals reached, finishing time, path length, minimum clearance, contacts, peak tilt, manual interventions and failed or abandoned runs. For mapping, measure errors at several marked features after registration. Record video capture and receive times using the same time base.

Include blocked corridors, a moving obstacle, intermittent camera loss, a stale scan, a shifted map origin, wheel slip and a texture change. The supplied world includes a stationary unlisted rock. Moving obstacle injection, communications fault tests, Gazebo training and contact instrumentation remain follow-on work.

## 8. Demonstration record

| Run | Mode and seed | Goals reached | Time (s) | Path (m) | Contacts | Peak tilt | Frame loss | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 01 | Nav2 baseline | | | | | | | |
| 02 | Nav2 with preview | | | | | | | |
| 03 | Future gated policy | | | | | | | |

Keep the same routes and obstacle layouts for comparisons. A shadow run measures computation overhead and proposed decisions. Only a controlled experiment with the policy actually driving can establish an improvement in navigation.

## Technical references

- [Source rover](https://github.com/helloboss105/Autonomous-Rover/tree/main/src/ROS)
- [Gazebo Classic ROS 2 control](https://github.com/ros-controls/gazebo_ros2_control)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [Humble Nav2 parameters](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml)

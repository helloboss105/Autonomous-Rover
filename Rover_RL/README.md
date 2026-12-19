# OSR • From SLAM to user-selected waypoints

This add-on runs directly with Python 3 in your existing ROS 2 Humble workspace. Keep your working manual and SLAM setup. Extract Rover_RL next to env.sh inside OSR_Mars_WS. No colcon rebuild is needed. The simulator uses Gazebo Classic and the existing map launch. The RL process runs on the laptop. Use one command source at a time.

## 1   Reproduce the offline tests

From OSR_Mars_WS run:

```bash
sudo apt update
sudo apt install python3-pil python3-pil.imagetk python3-tk python3-scipy python3-yaml python3-numpy ros-humble-tf2-ros ros-humble-std-srvs
cd Rover_RL
bash lab.sh test
bash lab.sh demo
python3 crossing.py
```

Inspect route.png and route.csv for the static plan. Rover_route.png shows the separate dynamic replay. The synthetic test has a marked exclusion at (8,0), radius 0.5 m. It represents a hole in the planner, with no physical pit in the original world. The unlisted rock at (10.6,0.1) appears within a 5 m sensing radius. A radius 0.32 m object crosses at x=2 m. The replay supplies ideal obstacle rings without occlusion, assumes exact pose, ideal arc tracking and zero processing delay, and uses no visual mask. It exercises planner logic independently of Gazebo. The earliest reactive-only test collided. The regression now checks the moving object's surface distance from the rover centre against 0.64 m. Inspect validation.txt for the new result. This is a single scenario.

## 2   First live route in Gazebo

Open terminals in OSR_Mars_WS/Rover_RL. Stop earlier launches and keyboard teleop. Keep simulator time running. Start in preview mode.

| Terminal | Command |
|---|---|
| A | `bash lab.sh sim` |
| B | `bash lab.sh preview` |
| C | `bash lab.sh view` |
| D | `bash lab.sh calibrate` then `bash lab.sh arm` |
| D | `bash lab.sh status` |

Calibrate only while stationary with clear ground filling the lower camera region. Check the Trigger responses. Launching the node leaves output disabled until arming. Blue is the active global leg, green is the RL arc, red points are LiDAR. A pivot projects to one point. Verify /map landmarks overlap /rl/prior, axes are at the start and the indicated first turn makes sense. The prior displays unknown cells as blocked. Preview outputs /rl/preview_cmd, so the robot stays still. A 12 s progress timeout disarms the stationary preview. Stop it with Ctrl+C in B.

For simulator motion, leave A and C running. Start `bash lab.sh drive` in B. Repeat calibration and arming in D. Observe all three legs. Run `bash lab.sh stop` to disarm. Pause Gazebo if the service becomes unresponsive. Save the updated occupancy grid and pose graph with `bash lab.sh save` while mapping is active. Original files are preserved.

Never run the drive mode together with teleop, Nav2 control, the original station policy, or hardware drivers. The simulation-only command path is /teleop → field_motion → /rover/drive → original controller. The existing motion node times out stale commands. A zero command still depends on software and simulator timing. Separate hardware interlocks are required for real motors.

### Diagnosis

From Rover_RL, source `../env.sh` before using raw ROS commands. Check `ros2 topic hz /scan`, then /mission/jpeg and /imu. Check `ros2 run tf2_ros tf2_echo map base_footprint` and `ros2 run tf2_ros tf2_echo map laser`. A single SLAM instance owns map → odom. The existing motion node publishes odom → base_footprint. /scan must have 360-degree coverage. Wait for all controllers to be active. Sensor or transform errors yield zero velocity. A stale or missing transform requires timing repair. Avoid bypassing the checks.

A central visual alarm disarms. Inspect the actual scene, add a mapped exclusion around the hazard and replan from a verified clear position. Do not calibrate over a suspected obstacle. A blocked route causes another planning attempt after a short hold. If tracking stalls, examine /rl/status, transform alignment, clearance, and the Q-policy choice. Saving or restarting from a shifted pose requires realignment.

## 3   Use your own map

Keep live.yaml and its referenced image together. Use a local site-scale, axis-aligned trinary map. Unknown cells are blocked. Start the simulation at the same surveyed pose as the map run. The live mapper creates a fresh map frame. This code assumes that frame coincides with the saved grid. It does not automatically localise an arbitrary new start. For another start, relocalise against your saved pose graph or establish the transform independently and verify several landmarks first.

```bash
MAP="$HOME/osr_runs/REPLACE_WITH_YOUR_RUN/live.yaml"
python3 mission.py "$MAP" my_run.json --edit --radius 0.60
python3 mission.py "$MAP" my_run.json
bash lab.sh preview "$MAP" my_run.json
```

Left-click sequential waypoints. Right-click the centre of a surveyed hazard. The radius is in metres before rover inflation. Use Backspace to undo and Enter to validate and save a new filename. Optional `--start X Y` sets the offline start in map metres. The ROS node uses live TF for its actual pose. After inspecting route.png, replace preview with drive for simulation. You can also run `bash lab.sh clear`, then use RViz Publish Point in the map frame to append new targets while stopped. Arm again. Goals are visited in input order.

## 4   Street map by API, then offline operation

Use OpenStreetMap Overpass on an internet-connected laptop to download one small extract. Enter the actual site centre from a map, not the rover's live location. This sends the chosen centre and radius to the public service. The values below are an example in Pune, unrelated to the Mars world. Do not pair a real Pune site with the Mars map.

```bash
python3 streets.py 18.5204 73.8567 100
python3 landmarks.py site.png "$MAP" pairs.csv
python3 mission.py "$MAP" street_run.json --edit --street site.png --pairs pairs.csv
python3 mission.py "$MAP" street_run.json
bash lab.sh preview "$MAP" street_run.json
```

Use a SLAM map of the same physical area. site.json is cached, so the same command works offline after download. For another site choose new --cache and --image names. In landmarks.py click the same surveyed corner first on the street view and then on the SLAM grid. Repeat across the area at least five times. The final pair is held out. Press Enter. Both the maximum fit residual and the independent error must be ≤0.25 m. Street geometry is often too imprecise to meet this target. If it fails, select directly on the surveyed map. Keep the route within the landmark region. The editor fits an affine transform and writes local metric waypoints. Verify direction, scale, clearance and access on site. OSM is a click surface. The occupancy grid defines traversability. For street-only travel block all areas beyond the surveyed permitted corridor in a copy of the trinary map, including private land and drop-offs. Use a closed test area.

OSM geometry is © OpenStreetMap contributors, ODbL. See https://www.openstreetmap.org/copyright and https://wiki.openstreetmap.org/wiki/Overpass_API/Overpass_QL . Street widths are schematic. The included Mars example needs no API key or network.

## 5   How the controller works

- planner.py uses Euclidean distance inflation of 0.64 m plus cell padding. Measure the actual swept envelope before changing this value. A* finds a shortest 8-neighbour grid route between each consecutive pair using an octile heuristic, diagonal costs and no corner cutting. This excludes unknown cells and marked circles. An optimal discrete path does not imply the shortest continuous vehicle trajectory.
- rover.py publishes /rl/global_path and /rl/local_path as nav_msgs/Path. Only the current leg is active. Latest scan points are transformed at their acquisition time. A short observation buffer changes the grid on a blocked path. A new A* plan is computed while stopped. A cleared detour may remain until the next replan. The original prior is preserved. Map saving retains the live SLAM results separately.
- CrossingGuard estimates short-term motion using cluster centres and sizes over approximately 0.68 s. It checks straight and stationary predictions over 3.5 s, then holds briefly for crossing objects. Occlusion, abrupt motion, turning and poor scan alignment can defeat the prediction. No multi-object identity tracking is claimed.
- train.py runs 52,000 seeded synthetic episodes. State combines nine route-bearing bins, three binary LiDAR sectors and three visual warning bits. Five actions are two pivots and three forward arcs. Reward favours heading correction and progress, penalises misalignment and collision, and discourages driving across sharp heading errors. Run `python3 train.py` followed by both tests to reproduce policy.npy. The node ranks actions by learned Q value, checks the 2.4 s swept centreline against the inflated grid and live points, and executes only the next command. It selects again at a nominal 10 Hz. This is a tabular policy trained on abstract transitions, without Gazebo experience or a trained image detector.
- vision.py compares the lower field of view to a stationary ground reference. Side warnings mask steering choices. A strong centre change disarms. This cue cannot distinguish shadows, holes, low rocks and surface changes. A horizontal laser may miss all low or negative obstacles. The reliable demonstration of hole avoidance here uses surveyed exclusions. Never test near real drops without independent, validated downward sensing and a physical stop.

## 6   Pi camera and next validation

pi_camera.py is a separate JPEG publisher for a Pi environment with Picamera2, Pillow and ROS 2 Python bindings working together. Check imports on the Pi before use. Run `python3 pi_camera.py` on the Pi with an isolated matching ROS_DOMAIN_ID. It publishes /mission/jpeg at a requested 640×360 and 12 Hz. Stamps use host receipt time. Synchronise host clocks and measure delay. Do not run a second JPEG publisher in Gazebo. On the base station use `python3 rover.py "$MAP" my_run.json` without --drive-sim for real-time preview only. The physical platform still needs LiDAR, IMU, calibrated TF and localisation. Preserve local raw video and timestamped bags. Wireless delivery may drop frames.

For real unknown holes and stones, collect several sites with labelled masks for clear ground, rocks, holes, shadows and ambiguous terrain. Split by site. Train and evaluate a segmentation model on the laptop, calibrate the actual camera intrinsics, pitch and height, and validate projected ground contact points with surveyed distances. Estimate false negatives by hazard size, lighting and range. Treat uncertain drop-offs as stops. Add downward range sensing before physical autonomous tests. Run an independent onboard command timeout, physical emergency stop and braking tests. The supplied node intentionally provides no real motor interface.

Before making performance claims, compare the same held-out runs under your earlier Nav2 baseline and this RL controller separately. Vary obstacle speed, crossing direction, map offset, wheel slip, packet loss and lighting. Record completion, actual distance versus A* length, stops, intervention count, collision count, minimum clearance and processing latency. A single run is a regression test. Preserve failures.

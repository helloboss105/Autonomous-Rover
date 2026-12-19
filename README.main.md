# OSR Mars field lab
**Start here • Ubuntu 22.04 • ROS 2 Humble • Gazebo Classic 11**

Use a clean terminal with ROS Humble Desktop installed. This simulation relies on the uploaded project's gazebo_ros2_control plugins. The command gz sim for Harmonic will not load them. Use an isolated Jammy installation if your existing simulator packages conflict. Keep hardware drivers disconnected. Domain 43 should be unused by other robots.

## 1. Build once
Open a terminal in the extracted OSR_Mars_WS directory. Run these commands there.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-numpy python3-yaml python3-opencv python3-pytest \
 ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-ros2-control \
 ros-humble-ros2-controllers ros-humble-xacro ros-humble-teleop-twist-keyboard \
 ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
 ros-humble-nav2-simple-commander ros-humble-cv-bridge ros-humble-rqt-image-view
python3 check.py
colcon build --packages-up-to osr_field_lab
source env.sh
ros2 launch osr_field_lab mars.launch.py mode:=manual
```

## 2. First drive
In every additional terminal, start in OSR_Mars_WS and run `source env.sh` first. Wait for Gazebo to finish loading. Check that joint_state_broadcaster, wheel_controller and servo_controller are active.

```bash
source env.sh
ros2 control list_controllers
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/teleop -p repeat_rate:=10.0 -p key_timeout:=0.4 -p speed:=0.20 -p turn:=0.35
```

Keep the terminal focused. Use i for forward, comma for reverse, u/o for arcs, j/l for pivot and k for stop. Check that positive yaw turns left and that k stops all six wheels. The motion node zeros stale commands after 0.55 wall seconds on the next simulation tick. Verify key release on your keyboard. Use k explicitly before changing windows. No hardware watchdog is provided.

Start at (0,0) facing +x. Stop before the first rock at x=4. For a gentle climb, reverse along the centre to x=−7, turn towards +y and approach the 5° ramp at y=6. The lane centres and angles are in the plan. There are no rails at the platform edges. Restart Gazebo between runs.

## 3. Check data and mapping
Use separate terminals for continuous commands. Verify rates with `ros2 topic hz /scan`, then /imu, /joint_states, /odom, /front/image_raw and /mission/jpeg. Check `ros2 run tf2_ros tf2_echo odom base_footprint`. If sensors are missing, inspect `ros2 topic list -t` and Gazebo plugin messages before driving.

Stop the previous launch with Ctrl+C. Launch only one mode at a time. For manual mapping run `ros2 launch osr_field_lab mars.launch.py mode:=map` and repeat the keyboard step. Start RViz with `rviz2 --ros-args -p use_sim_time:=true`. Set Fixed Frame to map. Add TF, LaserScan /scan (Best Effort) and Map /map. Drive a slow loop on level terrain. Confirm scans overlap on return.

While SLAM is running, save the map and graph in a fresh directory.

```bash
source env.sh
out="$HOME/osr_runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out"
ros2 run nav2_map_server map_saver_cli -t /map -f "$out/live" --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$out/graph'}"
ls -lh "$out"
```

Confirm the image, YAML, graph and data files exist before exiting.

## 4. Offline waypoint mission
Restart with `ros2 launch osr_field_lab mars.launch.py mode:=nav`. This starts live mapping and navigation together from the known origin. Keep the rover still during startup. Inspect /prior_map (Transient Local), /map, /plan, /global_costmap/costmap and /scan. Verify the scans align with known rocks. Check `ros2 lifecycle get /bt_navigator` and `ros2 lifecycle get /prior_server` for active. Check `ros2 run tf2_ros tf2_echo map base_footprint`. Use RViz Nav2 Goal or run `ros2 run osr_field_lab goals.py` for the three checkpoints. Do not send both. Cancel a goal using RViz Nav2 panel or stop the simulation. Keyboard input is ignored in nav mode.

The prior is a synthetic local grid. To transform surveyed metre coordinates, use `python3 align.py pairs.csv goals.csv > local.csv`. Supply headerless columns east,north,map_x,map_y and east,north respectively. Verify the result against an independent landmark, then edit goals.py and provide a matching prior.yaml and image before rebuilding. GPS is never consumed.

## 5. Station and recording
Run `ros2 run osr_field_lab station.py --ros-args -p use_sim_time:=true` on a graphical desktop. Start on the simulator laptop. For a second Humble computer, build the same workspace there, source env.sh, use the same LAN and domain and check that /clock, /tf, /plan, /scan and /mission/jpeg arrive. Leave ROS_LOCALHOST_ONLY unset. The camera window shows video in manual mode. During navigation add Path /suggested_arc to RViz. The experimental policy never publishes drive commands. An empty path signals missing or stale inputs. In-place turns produce overlapping points.

Record before sending goals. Stop recording with Ctrl+C before ending the launch.

```bash
ros2 bag record -o "mission_$(date +%s)" /clock /tf /tf_static /joint_states /odom /imu /scan /map /prior_map /plan /cmd_vel /rover/drive /mission/jpeg /suggested_arc
```

## 6. Debugging and scope
- If controllers fail, inspect the first gzserver error, ensure Classic is running and verify the Humble gazebo_ros2_control and controller packages. Check /clock advances. Relaunch if the simulation clock resets.
- If navigation waits, check laser timestamps, map → odom → base_footprint → laser, lifecycle states and the /imu topic. The nav gate stops for missing sensor messages, tilt above 22° or any scan return within 0.56 m. Inspect obstacles before restarting. A blocked gate can prevent Nav2 recovery.
- The adapter uses the uploaded rover's angular.y pivot convention and normal angular.z turns. Wheel odometry estimates travel from middle wheels. Slip and non-planar motion introduce error. Steering transitions and Nav2's default motion assumptions need simulation tuning.
- Original src/ROS packages are retained. osr_field_lab expands their Xacro on launch, replaces the IMU plugin, adds sensors and selects position-only steering. Temporary controller and navigation parameters are generated from the installed YAML. Rebuild after source edits. Run python3 make_world.py to regenerate the world and prior together.
- validation.txt records only offline tests. Confirm runtime behaviour before reporting results. See Rover_Project_Plan.md for milestones.

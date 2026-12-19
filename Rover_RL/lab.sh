#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
case "$1" in
 test) exec python3 check.py ;;
 demo) exec python3 mission.py demo/prior.yaml demo/mission.json ;;
esac
[[ -f ../env.sh ]] || { echo 'Put Rover_RL inside OSR_Mars_WS alongside env.sh'; exit 1; }
source ../env.sh
case "$1" in
 sim) exec ros2 launch osr_field_lab mars.launch.py mode:=map ;;
 preview|drive)
   args=()
   if [[ "$1" == drive ]]; then args+=(--drive-sim); fi
   exec python3 rover.py "${2:-demo/prior.yaml}" "${3:-demo/mission.json}" "${args[@]}" --ros-args -p use_sim_time:=true ;;
 view) exec rviz2 -d "$PWD/paths.rviz" --ros-args -p use_sim_time:=true ;;
 arm|calibrate|stop|clear) exec ros2 service call "/rl/$1" std_srvs/srv/Trigger '{}' ;;
 status) exec ros2 topic echo /rl/status ;;
 save) cd .. && exec bash Rover_RL/rover_slam.sh save ;;
 *) echo 'Options: test demo sim preview drive view calibrate arm stop status clear save'; exit 2 ;;
esac

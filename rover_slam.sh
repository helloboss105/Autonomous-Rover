#!/usr/bin/env bash
# Run from your built OSR_Mars_WS root. Each subcommand uses the same ROS domain.
set -eo pipefail
[[ -f env.sh && -f install/setup.bash ]] || { echo 'Run from your built OSR_Mars_WS folder.'; exit 1; }
source ./env.sh
case "${1:-}" in
 start)
  ros2 pkg prefix slam_toolbox >/dev/null
  exec ros2 launch osr_field_lab mars.launch.py mode:=map ;;
 drive)
  exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/teleop ;;
 view)
  cfg=$(mktemp --suffix=.rviz)
  trap 'rm -f "$cfg"' EXIT
  cat > "$cfg" <<'YAML'
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: map
    Background Color: 32; 38; 48
    Frame Rate: 30
  Displays:
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: Live map
      Alpha: 0.9
      Topic:
        Value: /map
        Reliability Policy: Reliable
        Durability Policy: Transient Local
        History Policy: Keep Last
        Depth: 1
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LiDAR
      Topic:
        Value: /scan
        Reliability Policy: Best Effort
        Durability Policy: Volatile
        History Policy: Keep Last
        Depth: 5
      Style: Points
      Size (Pixels): 4
      Color Transformer: FlatColor
      Color: 255; 70; 30
    - Class: rviz_default_plugins/Axes
      Enabled: true
      Name: Rover
      Reference Frame: base_footprint
      Length: 0.65
      Radius: 0.06
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Scale: 45
      X: 3
      Y: 0
      Angle: 0
YAML
  rviz2 -d "$cfg" --ros-args -p use_sim_time:=true ;;
 check)
  python3 - <<'PY'
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry,OccupancyGrid
from rosgraph_msgs.msg import Clock
rclpy.init()
n=rclpy.create_node('osr_mapping_check')
tf=Buffer()
listener=TransformListener(tf,n)
data={}
def receive(k,m):
    if k=='/clock':
        data.setdefault('first',m.clock)
    data[k]=m
topics={'/clock':Clock,'/scan':LaserScan,'/odom':Odometry,'/map':OccupancyGrid}
for k,typ in topics.items():
    n.create_subscription(typ,k,lambda m,key=k:receive(key,m),qos_profile_sensor_data)
from rclpy.qos import QoSProfile, DurabilityPolicy
n.create_subscription(OccupancyGrid,"/map",lambda m:receive("/map",m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+20
def assess():
    ok={k:k in data for k in topics}
    if ok['/clock']:ok['/clock']=data['first']!=data['/clock'].clock
    if ok['/scan']:ok['/scan']=len(data['/scan'].ranges)>0 and data['/scan'].header.frame_id=='laser'
    if ok['/map']:ok['/map']=any(v>=0 for v in data['/map'].data)
    for a,b in [('odom','base_footprint'),('base_footprint','laser'),('map','odom')]:
        ok[a+' -> '+b]=tf.can_transform(a,b,Time())
    return ok
while time.monotonic()<end:
    rclpy.spin_once(n,timeout_sec=.2)
    if all(assess().values()):break
checks=assess()
for k,v in checks.items(): print('PASS' if v else 'CHECK',k)
n.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if all(checks.values()) else 1)
PY
  ;;
 save)
  mkdir -p "$HOME/osr_runs"
  out=$(mktemp -d "$HOME/osr_runs/$(date +%Y%m%d_%H%M%S)_XXXXXX")
  echo "Saving in $out"
  ros2 run nav2_map_server map_saver_cli -t /map -f "$out/live" --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
  timeout 45 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$out/graph'}"
  for f in live.yaml live.pgm graph.posegraph graph.data; do
    [[ -s "$out/$f" ]] || { echo "Missing or empty $f. Keep SLAM running and check service output."; exit 1; }
  done
  echo "Four nonempty files saved in $out"
  ls -lh "$out" ;;
 *) echo "From OSR_Mars_WS run bash $0 start|check|view|drive|save"; exit 2 ;;
esac

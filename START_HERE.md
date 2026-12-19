# Phase 3 • OpenStreetMap mission planner

This add-on runs with your existing OSR_Mars_WS and Rover_RL on Ubuntu 22.04, ROS 2 Humble and Gazebo Classic. Extract OSM_Nav alongside Rover_RL, at the same level as env.sh. Keep your working controller, policy and SLAM packages. No rebuild is needed for the add-on. Use a separate ROS domain from real hardware.

## Pick a start and two stops

From OSR_Mars_WS run the following. Repeat the cd step in each terminal.

```bash
cd OSM_Nav
bash run.sh test
bash run.sh map
```

If Python dependencies are missing, install them with `sudo apt install python3-pil python3-pil.imagetk python3-scipy python3-numpy python3-yaml python3-tk`. Source ROS packages via the existing env.sh. The RViz overlay uses visualization_msgs.

1. The local address printed in the terminal opens in your browser. Keep that terminal running until export finishes. The initial centre is Uri town, 193123, approximately 34.08611, 74.03333. The postal code does not identify one forest entrance. Pan to your desired area or paste latitude, longitude and click Centre. The Uri button resets the view. Changing the view retains pins. Clear all before selecting another area.
2. Zoom in closely. Click the rover start S, then destination 1 and destination 2. For a trip between just two points, use S and 1. Drag markers to adjust. You can enter a coordinate pair and click Add coordinates as pin. A dashed line displays selection order.
3. Choose a source below. Click Create Gazebo mission. Review the solid line, distances and any snapping. The app writes a new run folder alongside run.sh. Copy the displayed commands. No ROS motion is issued by the browser.
4. Start with 20–40 m total so you can observe the full run. The planner accepts a start plus up to 49 ordered stops within a local area. The site radius including 30 m margin is capped at 500 m. The grid cap is 2.5 million cells. Split long routes into smaller tests.

| Source | Behaviour |
|---|---|
| Mapped streets and trails | Downloads a small OpenStreetMap vector extract through Overpass. Projects pins within 3 m onto eligible ways. Uses shared OSM node IDs and Dijkstra to minimise distance between each consecutive pair. Preserves your order. Disconnected routes are rejected. |
| Any pins | Builds straight local segments between the exact coordinates you click. Add points at bends. This makes a simulated course even where paths are absent. No terrain, access or real-world traversability inference is possible. |
| Local OpenStreetMap | Reads a user-supplied OSM XML file named site.osm alongside run.sh. Use an extract containing ways and referenced nodes. Coordinates must fall within the extract. Same routing rules as mapped mode. |

The geographic backdrop uses interactive OSM tiles. Normal map viewing requires internet. The browser sends tile requests for the visible area. Mapped mode sends a centre and radius to Overpass, caches the response in cache/ and uses local files thereafter. Any pins and XML support typed coordinates even if tiles fail. Leaflet is included locally. For a completely offline smoke test use `bash run.sh choose sample.json new_test` and select points along connected grey lines. The supplied example is synthetic. To reuse an earlier network offline, substitute its cached JSON for sample.json. Do not download bulk tiles.

## Run in Gazebo

Close the earlier Mars launch, keyboard teleop and other drive nodes. Use one mission folder for every process. Replace example with your printed run name for a new mission. The included example starts at (0,0) and stops at (9,11) and (19,14) metres. The controller receives seven intermediate and final targets in total.

| Terminal | Run from OSM_Nav |
|---|---|
| A | `bash run.sh sim example` |
| B | `bash run.sh route example` |
| C | `bash run.sh view example` |
| D | `bash run.sh preview example` |
| E | `bash run.sh calibrate` then `bash run.sh arm` then `bash run.sh status` |

Let the rover settle and check the camera is looking at clear ground before calibration. Check that service responses show success. In RViz use map as the fixed frame. Purple shows the complete selected centreline and orange spheres show requested stops. Blue shows the active A* leg, green the local RL motion and red live laser returns. Zoom out or pan if your stops fall outside the initial view. The live map should align with the corridor. The preview stays stationary and may disarm after the 12 s progress timeout.

For motion, press Ctrl+C in D to close preview and in E to end status monitoring. In D run `bash run.sh drive example`. In E repeat calibration and arming. Monitor status for decreasing goal count. Run `bash run.sh stop` to disarm. Pause Gazebo if ROS stops responding. `bash run.sh save` saves live SLAM through your previous rover_slam.sh. Stop all processes before changing course. The browser cannot change the mission of a moving rover.

## What gets simulated

The selected start becomes local (0,0), +x east and +y north. Latitude and longitude define the planned geometry only. SLAM plus odometry supply the simulated pose without GPS. The launch uses your OSR sensors and controller and a new world based on the previous map-mode launch. If you changed mars.launch.py locally, compare those customisations with street.launch.py. The add-on does not overwrite the original.

The generator lays a 4.2 m wide virtual corridor along selected segments with a flat floor and synthetic walls for LiDAR. No actual Uri buildings, elevations, vegetation, surface conditions or missing trails are reconstructed. The graph filters several access tags and elevated ways and supports common one-way tags. It does not model turn restrictions, live closures or public access rules. The result is a simulation exercise. A* and the learned local controller may cut corners within the corridor. At a blockage the rover can detour within the grid or stop. The program does not automatically switch to a different street outside this corridor. Narrow turns and long unfeatured walls may affect localisation.

For actual field work use a surveyed map, verified frame registration, relocalisation, permission to operate, independent hazard sensing and hardware stop controls. Never apply the artificial grid as a surveyed occupancy map. See your previous Rover_RL/README.md for landmark registration. This add-on sends commands only through the existing simulator workflow.

## Files and troubleshooting

- route.json records requested coordinates, snapped positions, route length and source. pins.csv and street.csv contain requested geographic points and local centreline respectively. selection.png is a schematic view. street.world, street.yaml, street.pgm and mission.json are matched simulation inputs.
- The planner accepts service, living_street, residential, track, unclassified, pedestrian, path, footway and cycleway geometry. A blank or disconnected network can mean incomplete mapping, unsupported tags, access filtering, failed API or no shared junction. Inspect your selected points. Use direct mode only for a hypothetical simulation.
- Run `bash run.sh check example` to check all legs. If ROS waits, source `../env.sh` and inspect `ros2 topic hz /scan`, `ros2 topic hz /mission/jpeg`, `ros2 topic hz /imu` and `ros2 run tf2_ros tf2_echo map base_footprint`. A competing /teleop publisher prevents arming.
- Offline validation used the supplied model and synthetic geometry. See validation.txt. Live browser tiles, real Overpass results, ROS, SLAM performance and physics require runtime checks.

Map data © OpenStreetMap contributors, ODbL. https://www.openstreetmap.org/copyright • https://wiki.openstreetmap.org/wiki/Overpass_API/Overpass_QL • Leaflet licensing in vendor/LICENSE.txt.

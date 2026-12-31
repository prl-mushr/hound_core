# HOUND how-to

Run each command below inside `mushr_jazzy`, unless the step says otherwise.
The config SSoT is `hound_core/config/SSoT.yaml`.

## Shell

```bash
# host
mushr_jazzy

# already sourced by bashrc_common
#   ROS_WORKSPACE=/root/colcon_ws
#   HOUND_SSOT=.../SSoT.yaml
#   RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

| Alias | Action |
|-------|--------|
| `cs` | Release `colcon build` of the workspace. Then `source install/setup.bash`. |
| `rviz` | `rviz2 -d .../hound_core/config/display_config.rviz` |
| `rviz_sim` | Same command, with `use_sim_time:=true` (bag `/clock`). |
| `hound_dora` | Start the robot, ask its health, send it commands (below). |
| `ekf_reset` | Reset the EKF (`hound_dora send ekf_reset`). |
| `clear_map` | Old ROS launch: clear the live TSDF (`/hound_mapping/map_clear`). |
| `clear_state` | Old ROS launch: reset the EKF (`/hound_fcu_control/ekf_reset`). |
| `trigger_aruco` | Old ROS launch: run ArUco once (`/aruco_registration/trigger`). |
| `reset_mesh_pf` | Old ROS launch: pause mesh_pf until the next ArUco hunt (`/mesh_pf/reset`). |
| `vlcal` | Write vlcal extrinsics into SSoT (`apply_ssot --write`). |
| `show_mesh` | Publish marker `/ply_mesh` for the low-poly map OBJ. |

Do not use the RViz Camera display on this box. A second GL view aborts the process. Use the Image display. Plain `rviz2` with no `-d` loads `/root/.rviz2/default.rviz`. That file has the old Unitree plugin and the nvblox plugin. That file can abort RViz.

Build one package:

```bash
cd /root/colcon_ws
colcon build --packages-select composite_sensing --symlink-install
source /root/colcon_ws/install/setup.bash
```

## Live robot (dora, no ROS)

One command starts everything that is enabled in `config/SSoT.yaml`. In the container:

```bash
hound_dora start --check    # only check: devices, lidar, files, settings
hound_dora start            # start; Ctrl-C ends all of it
hound_dora start --ros      # also sends the outputs as ROS topics, for RViz
```

A full run needs these blocks on: `lidar`, `stereo_composite`, `fcu_control`, `mesh_pf`, `nvblox`, `yoloe`, `nav`.
Not in the dora graph yet: HAL monitor, bag recorder, ArUco, TTS, operator page. The check names the ones that are enabled.

**The car drives by itself** as soon as all of this is true: `nav.mission_manager` has `load_on_start` and
`publish_goals` on, the particle filter has found the robot, the autopilot is armed in GUIDED, RC channel 5 is above
1800, and the throttle stick is pushed. The stick sets the speed cap: at trim the car stands. Switch channel 5 back to stop it.

From a second shell:

```bash
hound_dora health                   # what is wrong, and p50 and p95 of every part's time
hound_dora send goal 5 0            # x y [yaw] in odom; add "map" for the map frame
hound_dora send cancel              # drop the goal or mission: the car stops
hound_dora send mission             # the mission file again, from its first waypoint
hound_dora send experiment_start    # ekf_reset, map_clear, then the particle filter searches the whole map
hound_dora send ekf_reset           # also ends the hold after a lost EKF
```

The log and the generated graph go to `/root/colcon_ws/log/hound_dora/<time>/` (`run.log`). The folder holds the NTRIP
login: do not share it. To see why the car does not drive: `grep -a "hold\|hound_manager" run.log`.

`nav.replan`: `path_end` (default) plans again at the end of the path; `period` plans at `planner_hz`.

Without the robot: `hound_dora start --play RECORDING` (FCU, VESC and NTRIP links stay closed).

## Live robot (ROS launch, old)

```bash
ros2 launch hound_core hound_core.launch.py
```

SSoT `*.enabled` selects the stages. `hound_core.launch.py` starts those stages in sequence.

`robot.launch.py` is the same launch. Leave it for a shell bring-up.

The browser control is a different package and does not start with the robot:

```bash
ros2 run hound_interface hound_interface
# http://<this-host>:8770
```

`interface.stream_camera` in `SSoT.yaml` turns the camera picture on that page off (`false`) or on (`true`). The horizon and the stack controls stay. Restart the interface after changing it.

That page swaps `hound_interface/config/SSoT_<name>.yaml` presets, restarts one stage, and can save the live session. `HOUND_SSOT` / `HOUND_ONLY` are how it drives this launch. Unset, the launch file still reads `config/SSoT.yaml`.

```bash
rviz
ros2 topic hz /visual_slam/tracking/odometry
ros2 topic hz /livox/cloud
ros2 topic hz /hound_mapping/local_map
ros2 topic echo /hound_mapping/extract_timing_ms   # [integrate, bev, …, hz]
```

```bash
clear_map
clear_state
trigger_aruco
experiment_start   # clear_state, clear_map, reset mesh_pf, then ArUco hunt
```

`experiment_start` pauses mesh_pf. It then runs the ArUco hunt (`trigger_timeout_s`). mesh_pf seeds from **map←odom** and starts tracking. ArUco then releases that TF. mesh_pf then owns `map→odom`. Set `mesh_pf.enabled` and `wait_for_aruco_hunt: true`. Source `bashrc_common` again to load the alias.

## Audio / TTS

The USB speaker uses SSoT `tts.device`. The default device is `plughw:CARD=Device,DEV=0`. The speaker says the bring-up lines. It says the experiment steps. Those steps are clear state, clear map, aligning TF, and TF aligned. It says `/hal/recording`. It also says free-form text.

Piper is a neural voice. Piper works offline after one download. Set `tts.voice` to `jarvis` (British male) or `friday` (British/Scottish female). The node uses `espeak-ng` when the model is missing.

```bash
# one-time inside mushr_jazzy (alsa + Piper binary + Alan/Alba voices)
apt-get update && apt-get install -y espeak-ng alsa-utils
bash /root/colcon_ws/src/hound_core/scripts/setup_tts.sh
aplay -l   # confirm USB card "Device"

# speaker only (no ROS) — Jarvis
echo 'Hound audio ready' | \
  /root/colcon_ws/src/hound_core/share/piper/bin/piper \
  --model /root/colcon_ws/src/hound_core/share/piper/voices/en_GB-alan-medium.onnx \
  --output_file /tmp/tts.wav
aplay -D plughw:CARD=Device,DEV=0 /tmp/tts.wav

# TTS node only (SSoT tts: block; no robot stack)
ros2 launch hound_core tts.launch.py

# other shell — should hear startup, then each line
# Bool events ignore the first sample (latched idle). Prime them once:
ros2 topic pub --once /aruco_registration/hunting std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /aruco_registration/tf_aligned std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /hal/recording std_msgs/msg/Bool "{data: false}"

ros2 service call /hound/tts/test std_srvs/srv/Trigger
ros2 topic pub --once /hound/speak std_msgs/msg/String "{data: 'hello'}"
ros2 topic pub --once /hound_fcu_control/ekf_reset std_msgs/msg/Empty "{}"
ros2 topic pub --once /hound_mapping/map_clear std_msgs/msg/Empty "{}"
ros2 topic pub --once /aruco_registration/hunting std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /aruco_registration/tf_aligned std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /hal/recording std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /hal/recording std_msgs/msg/Bool "{data: false}"

speak Recording started          # alias → /hound/speak
```

Add phrases under `tts.events` in SSoT. Those topics use Bool, Empty, or String.

## Perception models only

CLIPSeg + NanoSAM + YOLO-World, no mapping, no cameras, no nav. Ignores `segmentation.enabled` and `yolo_world.enabled`. RGB comes from the bag. YOLO-World reads the front camera only. Stage timing stays off unless `segmentation.profile` / `yolo_world.profile` is set in SSoT. With `segmentation.timing_log` set, those samples also append to that file.

```bash
ros2 launch hound_core hound_seg_mapping.launch.py mapping:=false \
  bag:=/root/colcon_ws/bags_old/hound_2026_08_30-17_13_10
```

## Bag: seg + mapping

`hound_seg_mapping.launch.py` does not start cameras, lidar, the EKF, or nav. It reads bag RGB, lidar, and TF/odom. It ignores `segmentation.enabled` and `nvblox.enabled`.

The default `prefix` is empty. An empty prefix uses SSoT names (`/hound_mapping/local_map`). `prefix:=debug` writes outputs under `/debug/...`. Those outputs do not replace bag topics. Inputs stay on SSoT names.

```bash
ros2 launch hound_core hound_seg_mapping.launch.py bag:=/path/to/bag
# or split:
ros2 launch hound_core hound_seg_mapping.launch.py
ros2 bag play /path/to/bag --clock
```

Keep bag topics. Write under `/debug`:

```bash
ros2 launch hound_core hound_seg_mapping.launch.py prefix:=debug bag:=/path/to/bag
```

Wall clock (no `/clock`):

```bash
ros2 launch hound_core hound_seg_mapping.launch.py use_sim_time:=false
```

### Planner problems from a bag

The logger records LocalMap and `control_state` at 1 Hz. Ctrl+C writes the start/goal pairs. The default goal is the pose 5 s later. The logger clamps XY to that map. The default directory is `/root/colcon_ws/planning_problems/<utc_stamp>/`. The bag must contain `/hound_fcu_control/control_state`.

```bash
ros2 launch hound_core hound_seg_mapping.launch.py \
  log_problems:=true \
  problems_dir:=/root/colcon_ws/planning_problems/my_run
ros2 bag play /path/to/bag --clock
# Ctrl+C when done → snapshots/ + problems/ + problems_index.json
```

You can rebuild pairs without a bag replay. The first later pose must be at least 8 m in XY. That rule is not t+5 s. The command keeps the original `problems/` folder.

```bash
PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} python3 -m hound_nav.log_planning_problems \
  --pairs-only /root/colcon_ws/planning_problems/my_run \
  --min-dist 8 --until-min-dist --problems-subdir problems_8m
```

SSoT `nav.Planner_config` selects IGHA* or BiIGHA*. `--free-costmap` sets every cell to 255 (debug). Use the workspace package `IGHAStar`. Do not use IGHAStar_private.

```bash
PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} python3 -u \
  /root/colcon_ws/src/hound_nav/hound_nav/run_bag_playback.py \
  /root/colcon_ws/planning_problems/my_run \
  --free-costmap --exp 5000
# 8 m set:
PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} python3 -u \
  /root/colcon_ws/src/hound_nav/hound_nav/run_bag_playback.py \
  /root/colcon_ws/planning_problems/my_run \
  --free-costmap --exp 5000 --problems-subdir problems_8m
```

Plots and timing go to `results_free_cost/` or `results_free_problems_8m/`. The files are `cost_vs_expansions.png`, `success_vs_expansions.png`, and `timing_metrics.json`. Omit `--free-costmap` to use the logged cost. Pass `--config /path.yaml` when the config is not SSoT.

`--plot-only` plots the existing pickles again. `--cruise-speed 3.0` sets a different goal speed. The default goal speed is the logged `|v|` at the goal pose.

After each search, an OpenCV window draws the costmap, the path, the start box, and the goal. The window does not wait. Pass `--no-cv-viz` to disable that window.

Open one problem in Viser. The container uses the host network. The page is http://localhost:8081.

```bash
PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} python3 -u \
  /root/colcon_ws/src/hound_nav/hound_nav/run_bag_playback.py \
  /root/colcon_ws/planning_problems/my_run \
  --viser --problem 10 --free-costmap --exp 5000 --viser-port 8081
```

## Bag: mapping only

```bash
ros2 launch hound_core hound_mapping_replay.launch.py bag:=/path/to/bag prefix:=debug
# or
ros2 launch hound_core hound_mapping_replay.launch.py
ros2 bag play /path/to/bag --clock
```

## Mission manager only

`hound_mission_manager.launch.py` does not start Dora nav or the FCU. It ignores `nav.enabled` and `mission_manager.enabled`. Do not also run `hound_nav.launch.py`, or core, while mission_manager is on. Two mission_manager nodes will run.

```bash
ros2 launch hound_core hound_mission_manager.launch.py
# if install is stale:
ros2 launch /root/colcon_ws/src/hound_core/launch/hound_mission_manager.launch.py
```

### RViz map-frame mission (`mode: rviz`)

Play a bag that contains the map and TF. RViz Fixed Frame can then be `map`.

With `record: true`, the node appends each **2D Goal Pose** click (`/goal_pose`). The node latches `/hound_nav/mission/waypoints`. The node does not publish those clicks on `/goal_pose` again. That choice prevents a feedback loop.

Ctrl+C or `~/save` writes `mission_file`. The file stores x, y, z, yaw, and `frame_id: map`.

```bash
# SSoT: mode: rviz, frame_id: map, record: true, publish_goals: false
ros2 launch hound_core hound_mission_manager.launch.py
ros2 bag play /path/to/bag --clock
# RViz: Fixed Frame = map, Publish Point / 2D Goal Pose
ros2 topic echo /hound_nav/mission/waypoints
ros2 service call /mission_manager/save std_srvs/srv/Trigger {}
# undo / clear:
ros2 topic pub --once /mission_manager/undo std_msgs/msg/Empty {}
ros2 topic pub --once /mission_manager/clear std_msgs/msg/Empty {}
```

To publish a saved mission, set three keys. Set `record: false`. Set `load_on_start: true`. Set `publish_goals: true`. Start `hound_mission_manager.launch.py` again. The current waypoint is on `/goal_pose`. Advance with this command:

```bash
ros2 topic pub --once /mission_manager/advance std_msgs/msg/Empty {}
```

### GPS mode (`mode: gps`)

The FCU must already be up. A bag can supply the same topics. Inputs:

```bash
ros2 topic hz /hound_fcu_control/gps/fix
ros2 topic hz /hound_fcu_control/gps/fix_type
ros2 topic hz /hound_fcu_control/imu
ros2 topic echo /hound_fcu_control/gps/fix_type
ros2 topic echo /hound_fcu_control/mission/gps   # lat=x lon=y, frame wgs84
ros2 topic hz /hound_fcu_control/control_state   # optional (odom-align)
```

mission_manager latches the outputs. The topics stay empty until mission_manager accepts a GPS mission. Accept needs fix_type ≥ 3. Accept also needs h_acc < `max_h_acc_m`.

```bash
ros2 topic echo /goal_pose
ros2 topic echo /hound_nav/mission/waypoints
```

## Nav only

`/hound_mapping/local_map` must already be up. `/hound_fcu_control/control_state` must already be up. The source can be the live stack or a bag. Set `nav.enabled: false` in SSoT when `hound_core.launch.py` is also running.

```bash
ros2 launch hound_core hound_nav.launch.py
```

### Nav bag → MP4 (live cv_viz)

The video uses the same view as the planner OpenCV window. That view is the costmap, the path, the start box, the goal, and the diagnostics HUD. The bag must contain `/hound_mapping/local_map`. Plan, state, goal, and diagnostics are optional. The script keeps the last sample of each topic that is present.

```bash
PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} python3 \
  /root/colcon_ws/src/hound_nav/scripts/bag_nav_video.py \
  /root/colcon_ws/bags_nav/bidirectional/hound_2026_09_02-03_51_50
# writes sibling hound_2026_09_02-03_51_50_cv.mp4
# PYTHONPATH=... python3 .../bag_nav_video.py --list --bags /root/colcon_ws/bags_nav
#   -o /tmp/run.mp4 --fps 20 --map-size 480
```

### CUDA JIT cache (clean rebuild)

The planner `.so` files are on the bind mount. The MPPI `.so` files are on the bind mount. The tracking-cost `.so` files are on the bind mount. They are not in `~/.cache`.

The directory is `/root/colcon_ws/cache/torch_extensions/`. `bashrc_common` sets `TORCH_EXTENSIONS_DIR` to that path.

A new Docker image does not need a rebuild when both facts are true. The `.so` files exist. The listed `.cpp` and `.cu` files are older than those `.so` files.

Startup should print `[cuda_cache] reuse …/ighastar.so`. The same line applies to `mppi_analytical_bicycle`. The same line applies to `hound_tracking_cost`.

Rebuild when any of these is true:

- You change those source files.
- You change the nvcc flags.
- An `.so` file is corrupt.

```bash
# delete the cache, then compile all three (uses SSoT Planner_config)
rm -rf /root/colcon_ws/cache/torch_extensions
PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} \
  python3 -m hound_nav.jit_build --clean
# or after colcon install is current:
#   ros2 run hound_nav jit_build_cuda --clean
```

This command rebuilds once. It does not delete the folder first.

```bash
TORCH_EXTENSIONS_FORCE_REBUILD=1 \
  PYTHONPATH=/root/colcon_ws/src/hound_nav:${PYTHONPATH} \
  python3 -m hound_nav.jit_build
```

Skip one piece with `--skip-planner`, `--skip-dynamics`, or `--skip-cost`. The first Orin compile of IGHA* can take several minutes. The next `hound_nav.launch.py` should reuse the cache.

## mesh_pf only

`hound_mesh_pf.launch.py` ignores `mesh_pf.enabled`. The default `prefix:=debug` sets the pose topic to `/debug/localization/mesh_pose`. The node name is `/debug/mesh_pf`. The cloud stays on `/livox/cloud`, or on SSoT `cloud_topic`.

On a live robot, `wait_for_aruco_hunt` holds the node. The hold ends when `experiment_start` runs, or when the ArUco hunt ends. The node then seeds from **map←odom** ∘ **odom←base**. It tracks with **MICP-L**.

`tracking_backend: micp` means raycast correspondences plus point-to-plane. Set `tracking_backend: pf` to use the particle filter. After handover, the node latches **map←odom**. ArUco no longer publishes that TF.

If the seed TF is missing after a hunt, the node stays idle and draws no bbox. Call `~/global_localization` to scatter the PF bbox again. For a bag replay, use `rviz_sim`.

Vulkan RT (`raycast_backend: auto`) needs `libvulkan-dev` and `glslang-tools` at cmake time. `scripts/build_hound_stack.sh` installs both on a fresh box.

Startup must print `backend=vulkan`. `backend=embree` with no `Vulkan RT unavailable` line means the build used Embree only. Install those packages. Then run:

`colcon build --packages-select composite_sensing --cmake-force-configure`

```bash
ros2 launch hound_core hound_mesh_pf.launch.py prefix:=debug bag:=/path/to/bag
# or
ros2 launch hound_core hound_mesh_pf.launch.py
ros2 bag play /path/to/bag --clock
# live names:
ros2 launch hound_core hound_mesh_pf.launch.py prefix:= use_sim_time:=false
ros2 service call /debug/mesh_pf/global_localization std_srvs/srv/Empty
```

## Author lethal overlay (RViz)

`hound_author_lethal.launch.py` does not edit the LayerCake. Mapping applies the mask to the LocalMap cost with AND. Cost `0` means lethal. An empty `nvblox.lethal_map_path` means all cells are free.

`hound_author_lethal.launch.py` starts one RViz process (`author_lethal.rviz`, Fixed Frame `map`). It publishes the OBJ (`mesh_pf.map_file`) on `/ply_mesh`. It does not play a bag. **2D Pose Estimate** (`/initialpose`) adds vertices. Click within **1 m** of the first vertex to close the shape and save it. The shape needs at least 3 points.

```bash
ros2 launch hound_core hound_author_lethal.launch.py
ros2 topic pub --once /lethal_author/undo std_msgs/msg/Empty {}
ros2 service call /lethal_author/save std_srvs/srv/Trigger {}
```

Then set the SSoT path below. Restart mapping after that. The overlay loads once, at mapping startup.

```yaml
nvblox:
  lethal_map_path: "/root/colcon_ws/maps/Allen_backside_0/hound_tsdf.lethal.yaml"
```

## Save map / mesh

LayerCake is the persistent TSDF. LocalMap is a live topic. LocalMap carries elevation and cost. Latch LocalMap, then write the last grid.

```bash
# queue LayerCake write (path from nvblox.layer_cake_path)
ros2 service call /hound_mapping/save_layer_cake std_srvs/srv/Trigger
# with debug prefix:
ros2 service call /debug/hound_mapping/save_layer_cake std_srvs/srv/Trigger
# sidecar: /root/colcon_ws/maps/hound_tsdf.map_odom.yaml
```

```bash
# write the next LocalMap and exit (picks /hound_mapping or /debug/hound_mapping)
python3 /root/colcon_ws/src/hound_mapping/scripts/save_elevation.py
# keep running and write on demand:
python3 /root/colcon_ws/src/hound_mapping/scripts/save_elevation.py --serve
ros2 service call /save_elevation/save std_srvs/srv/Trigger
```

Restart mapping to load a prior map. Gap-fill reads the LayerCake at `nvblox.prior_layer_cake_path`. Gap-fill does not read the elev yaml. `prior_xyz_yaw` is T_odom_prior (xyz in m, yaw in rad). Leave identity when live odom matches the saved pose.

`nvblox.save_map_odom_tf: true` is the default. On a LayerCake save, the node writes `/tf_static` **map←odom** beside the cake. The file name is `<stem>.map_odom.yaml`.

That TF is the ArUco lock from the record session. The bag also stores it on `/tf_static`. Play the bag until mapping receives that TF. Then save. The sidecar format is the same format ArUco writes. `source: file` publishes that TF again, with no detector.

The bag already has map←odom. You do not need to remap frames.

```bash
ros2 run aruco_registration extract_bag_tf --bag /path/to/bag \
  --out /root/colcon_ws/maps/hound_tsdf.map_odom.yaml
```

Write the ArUco TF now, without a cake save:

```bash
ros2 service call /map_odom_from_aruco/save_tf std_srvs/srv/Trigger
```

```bash
# one mesh export. ros2 run does NOT read SSoT — pass nvblox.layer_cake_path.
ros2 run hound_mapping layercake_to_mesh_node --ros-args \
  -p layer_cake_path:=/root/colcon_ws/maps/Allen_backside_0/hound_tsdf.layercake \
  -p mesh_ply_path:=/root/colcon_ws/maps/Allen_backside_0/hound_tsdf_mesh.ply
```

```bash
# RViz: PointCloud2 /ply_cloud, RGB8. Turn off use_sim_time if a bag RViz is open.
python3 /root/colcon_ws/src/hound_mapping/scripts/show_ply.py /root/colcon_ws/maps/hound_tsdf_mesh.ply
# low-poly map-frame mesh for mesh_pf (voxel weld + map←odom)
python3 /root/colcon_ws/src/hound_mapping/scripts/decimate_mesh.py \
  /root/colcon_ws/maps/hound_tsdf_mesh.ply
# → hound_tsdf_mesh_pf.obj + .yaml (init_bb for mesh_pf)
# RViz Marker /ply_mesh (already in display_config). Fixed Frame: map.
python3 /root/colcon_ws/src/hound_mapping/scripts/show_mesh.py \
  /root/colcon_ws/maps/hound_tsdf_mesh_pf.obj
```

## Calib (vlcal)

Full notes are in `scripts/vlcal/README.md`.

```bash
cd /root/colcon_ws/src/hound_core/scripts/vlcal
./run_vlcal.sh calibrate camera_front    # left / right the same
./run_vlcal.sh apply_ssot                # dry-run
./run_vlcal.sh apply_ssot --write        # or alias: vlcal
```

## Record a bag

RC on the interface toggles `/hal/record` (channel 4 in `SSoT.yaml`). For a manual record, run:

```bash
ros2 bag record -a -o /root/colcon_ws/bags/run_$(date +%Y_%m_%d-%H_%M_%S)
```

vlcal bag notes are in `scripts/vlcal/README.md` (`/root/colcon_ws/calib/vlcal/...`).

# HOUND: set up a new Jetson

You clone one repo, `hound_core`, on branch `dora`. Its scripts get and build the rest. The robot runs in one dora graph, without ROS nodes; ROS stays in the container for its libraries and for RViz.

Needs: a Jetson Orin with the JetPack of the robot (Ubuntu 24.04, L4T R39.2), about 120 GB of free disk (the docker image is a 33 GB download and takes 89 GB), and a GitHub login that may read the private repos `Inertial_nav_shim`, `nav_filter`, `inertial_nav_ros2`, `hound_rviz_plugins` and `hound_interface`.

## 1. Clone (on the host)

```bash
mkdir -p ~/colcon_ws/src && cd ~/colcon_ws/src
git clone -b dora https://github.com/prl-mushr/hound_core.git
bash hound_core/scripts/clone_hound_stack.sh
```

The list of repos, branches and fixed versions is at the top of that script. Run it again to update all of them.

## 2. Container (on the host)

```bash
sudo apt-get install -y docker-compose-plugin nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
sudo usermod -aG docker "$USER"     # then log out and in again
docker pull mushr/lab_wide:aarch64
docker tag mushr/lab_wide:aarch64 dbzfan2012/mushr-jazzy:aarch64   # the name that the compose files use
sed "s#/home/hound#$HOME#" ~/colcon_ws/src/mushr/mushr_utils/install/mushr_jazzy | sudo tee /usr/local/bin/mushr_jazzy >/dev/null
sudo chmod +x /usr/local/bin/mushr_jazzy
```

`mushr_jazzy` starts the container, or opens another shell in it. `~/colcon_ws` is `/root/colcon_ws` inside.

Several nodes share the GPU. CUDA MPS lets them run at the same time:

```bash
sudo cp ~/colcon_ws/src/hound_core/config/cuda-mps.service /etc/systemd/system/ && sudo systemctl enable --now cuda-mps
```

## 3. Build (in the container)

```bash
bash /root/colcon_ws/src/hound_core/scripts/build_hound_stack.sh
```

It installs the packages, builds the Livox SDK, dora's C++ library and the colcon workspace, downloads the YOLOE weights and builds the TensorRT engines. Run it again after an error or an update: it skips what is done. The engines work only on the Jetson that built them, so never copy them.

## 4. This robot's values

In `config/SSoT.yaml`:

| Setting | Value |
|---|---|
| `stereo_composite.cameras.*.serial_number` | from `rs-enumerate-devices` |
| camera and lidar `xyz`, `rpy` | measure, or calibrate with `scripts/vlcal/` |
| `lidar.lidar_ip`, `lidar.local_ip` | the lidar, and this Jetson's address on its cable |
| `fcu_control.fcu_url`, `fcu_control.vesc.port`, `fcu_control.gcs_url` | flight controller, motor controller, ground station |
| `mesh_pf.map_file`, `nvblox.lethal_map_path`, `nvblox.prior_layer_cake_path` | the place's map. Maps are not in the repos. Without one: `mesh_pf.enabled: false` and empty paths |
| `lidar`, `stereo_composite`, `fcu_control`, `mesh_pf`, `nvblox`, `yoloe`, `nav`: `enabled` | what this robot has |

## 5. Start (in a new shell in the container)

```bash
hound_dora start --check    # names everything that is missing or set wrong
hound_dora start
```

`HOWTO.md` has the daily commands and when the car drives by itself.

## Known limits

- cuVSLAM can lose its orientation in a big motion and go on in a wrong frame with high confidence. The EKF therefore takes the pose from FAST-LIO.
- Colour projected into the TSDF often looks wrong. The cause is not known.
- The old ROS launch (`ros2 launch hound_core hound_core.launch.py`) is still here for the parts that dora does not have yet: HAL monitor, bag recorder, ArUco, TTS and the operator page.

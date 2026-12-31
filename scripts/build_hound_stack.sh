#!/usr/bin/env bash
# Builds everything that clone_hound_stack.sh cloned. Run it in the container (mushr_jazzy). Run it again after an error or an
# update: finished parts are skipped, colcon builds only what changed.
#   bash hound_core/scripts/build_hound_stack.sh
set -eo pipefail  # no -u: the ROS setup files use unset variables

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS="$(dirname "${SRC}")"
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo "No ROS here: run this in the container (mushr_jazzy)."; exit 1; }
source /opt/ros/jazzy/setup.bash
export CMAKE_POLICY_VERSION_MINIMUM=3.5  # the image's CMake 4 refuses the older CMakeLists (Livox SDK) without it
step() { echo -e "\n=== $*"; }

fetch() {  # url file sha256
  if [[ ! -f "$2" ]]; then
    mkdir -p "$(dirname "$2")"
    curl -fL --retry 3 -o "$2.part" "$1"
    echo "$3  $2.part" | sha256sum -c -
    mv "$2.part" "$2"
  fi
}

step "Python and apt packages"
bash "${SRC}/composite_sensing/scripts/install_deps.sh"
bash "${SRC}/perception_models/scripts/install_deps.sh"

step "Livox SDK"
if ! ls "${SRC}"/Livox-SDK2/build/sdk_core/liblivox* >/dev/null 2>&1; then
  cmake -S "${SRC}/Livox-SDK2" -B "${SRC}/Livox-SDK2/build"
  cmake --build "${SRC}/Livox-SDK2/build" -j"$(nproc)"
fi

step "dora's C++ library (Rust)"
DORA="${WS}/third_party/dora-0.5.0"  # the version of the dora-rs Python package
if [[ ! -f "${DORA}/target/release/libdora_node_api_cxx.a" ]]; then
  fetch https://github.com/dora-rs/dora/archive/refs/tags/v0.5.0.tar.gz "${WS}/third_party/dora-dl/dora-0.5.0.tar.gz" \
    e31b9b8fb3fb442407a7ef4b258249bc41d100fd872d5417ebd5fecce6ea7748
  tar -xzf "${WS}/third_party/dora-dl/dora-0.5.0.tar.gz" -C "${WS}/third_party"
  export RUSTUP_HOME="${WS}/toolchains/rustup" CARGO_HOME="${WS}/toolchains/cargo"
  if [[ ! -x "${CARGO_HOME}/bin/cargo" ]]; then
    curl -fsSL https://sh.rustup.rs | sh -s -- -y --no-modify-path --profile minimal --default-toolchain 1.100.1
  fi
  (cd "${DORA}" && "${CARGO_HOME}/bin/cargo" build -p dora-node-api-cxx --release)
fi

step "colcon"
cd "${WS}"
[[ -d "${SRC}/vesc" ]] && touch "${SRC}/vesc/COLCON_IGNORE"  # mushr_install.bash clones it: the same packages as vesc_ros2
# On its own: only fast_gicp may see these CUDA flags (sm_87 = Orin).
colcon build --base-paths src --packages-select fast_gicp --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_VGICP_CUDA=ON -DBUILD_apps=OFF \
  -DCUDA_NVCC_FLAGS=-arch=sm_87 -DCMAKE_CXX_FLAGS=-I/usr/local/cuda/include/cccl
source install/setup.bash
colcon build --base-paths src --packages-skip fast_gicp --packages-up-to composite_sensing hound_mapping perception_models hound_nav hound_core \
  hound_rviz_plugins --cmake-args -DCMAKE_BUILD_TYPE=Release -DHOUND_DORA_ROOT="${DORA}" \
  -DHOUND_ARROW_DIR="$(python3 -c 'import os, pyarrow; print(os.path.dirname(pyarrow.__file__))')"

step "YOLOE: weights and TensorRT engines (an engine runs only on the Jetson that built it)"
W="${SRC}/perception_models/data/weights"
fetch https://github.com/ultralytics/assets/releases/download/v8.4.0/yoloe-26l-seg.pt "${W}/yoloe-26l-seg.pt" \
  a612d2d505f24e14d87ec82d688b823b6cb600646664f16125ce6c84ce360da9
fetch https://github.com/ultralytics/assets/releases/download/v8.4.0/mobileclip2_b.ts "${W}/mobileclip2_b.ts" \
  35d7f213e4d75f38514e4656ad3cb91158bd33e3805d8ac349f23b186f66982f
if [[ ! -f "${SRC}/perception_models/data/bench26n/yoloe26l_top8inst_b3_decoder_k64_fp16.engine" ]]; then
  # ultralytics looks for the text encoder in the working directory
  (cd "${W}" && bash "${SRC}/perception_models/scripts/build_yoloe_soft_engines.sh" yoloe-26l-seg.pt)
fi

echo -e "\nBuilt. Set this robot's values in hound_core/config/SSoT.yaml (docs/context.md), open a new shell, then: hound_dora start --check"

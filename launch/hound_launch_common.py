"""Shared launch helpers for hound_core sensors + mission bring-up."""

from __future__ import annotations

import math
import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

PACKAGE_NAME = "hound_core"


def lidar_uses_composite(lidar: dict) -> bool:
    comp = lidar.get("composite") or {}
    backend = str(lidar.get("backend", "unitree")).lower()
    return bool(comp.get("enabled", False)) or backend in ("livox", "ouster")


def lidar_composite_deskew_enabled(lidar: dict) -> bool:
    """True when lidar composite runs in-process deskew (default on)."""
    if not lidar_uses_composite(lidar):
        return False
    comp = lidar.get("composite") or {}
    deskew = dict(comp.get("deskew") or lidar.get("deskew") or {})
    return bool(deskew.get("enabled", deskew.get("enable", True)))


def flatten_params(data: dict, prefix: str = "") -> dict:
    flat = {}
    for key, value in data.items():
        name = f"{prefix}.{key}" if prefix else str(key)
        if isinstance(value, dict):
            flat.update(flatten_params(value, name))
        else:
            flat[name] = value
    return flat


def dump_temp_yaml(data: dict, prefix: str) -> str:
    tf = tempfile.NamedTemporaryFile(
        mode="w", delete=False, prefix=prefix, suffix=".yaml"
    )
    yaml.safe_dump(data, tf, default_flow_style=False)
    tf.close()
    return tf.name


def prefix_ros_topic(topic: str, prefix: str) -> str:
    """Prepend ``/{prefix}`` to an absolute topic or ``/{name}/...`` template."""
    p = str(prefix or "").strip().strip("/")
    t = str(topic or "").strip()
    if not p or not t:
        return t
    if not t.startswith("/"):
        t = "/" + t
    return f"/{p}{t}"


def flatten_prompts(prompts):
    if isinstance(prompts, dict):
        names = list(prompts.keys())
        flat, gids = [], []
        for gi, name in enumerate(names):
            for s in (prompts[name] or []):
                flat.append(str(s))
                gids.append(gi)
        return flat, names, gids
    flat = [str(p) for p in (prompts or ["a person"])]
    return flat, flat, list(range(len(flat)))


def apply_output_topic_prefix(seg: dict, nvblox: dict, prefix: str) -> None:
    """Rewrite seg/nvblox *output* topics so bag recordings are not overwritten.

    Camera / lidar / TF subscriptions are left on SSoT names (bag inputs).
    """
    p = str(prefix or "").strip().strip("/")
    if not p:
        return
    for key in (
        "labels_topic",
        "overlay_topic",
        "coarse_traversability_topic",
        "coarse_people_mask_topic",
        "sam_traversability_topic",
        "sam_people_mask_topic",
        "sam_overlay_topic",
    ):
        if key in seg and seg[key]:
            seg[key] = prefix_ros_topic(str(seg[key]), p)
    for key in (
        "people_mask_topic",
        "color_topic",
        "color_topic_template",
        "color_info_topic_template",
    ):
        raw = nvblox.get(key)
        if not raw:
            continue
        s = str(raw)
        if key == "people_mask_topic" or "segmentation" in s:
            nvblox[key] = prefix_ros_topic(s, p)
    cameras = nvblox.get("cameras")
    if isinstance(cameras, dict):
        for key in (
            "color_template",
            "info_template",
            "color_info_template",
            "color_topic_template",
            "color_info_topic_template",
        ):
            raw = cameras.get(key)
            if not raw:
                continue
            s = str(raw)
            if "segmentation" in s:
                cameras[key] = prefix_ros_topic(s, p)


_NVBLOX_CAM_META_KEYS = frozenset(
    {
        "color_template",
        "info_template",
        "depth_template",
        "depth_info_template",
        "color_topic_template",
        "color_info_template",
        "color_info_topic_template",
        "depth_topic_template",
        "depth_info_topic_template",
    }
)


def validate_image_roi(sensor_name: str, roi: dict) -> None:
    """ROI fractions must be in [0, 1] and left+right / top+bottom ≤ 1."""
    roi = roi or {}
    left = float(roi.get("left", 0.0) or 0.0)
    right = float(roi.get("right", 0.0) or 0.0)
    top = float(roi.get("top", 0.0) or 0.0)
    bottom = float(roi.get("bottom", 0.0) or 0.0)
    for label, value in (
        ("left", left),
        ("right", right),
        ("top", top),
        ("bottom", bottom),
    ):
        if value < 0.0 or value > 1.0:
            raise RuntimeError(
                f"nvblox camera '{sensor_name}' roi.{label}={value} "
                "must be in [0, 1]"
            )
    if left + right > 1.0 + 1e-6:
        raise RuntimeError(
            f"nvblox camera '{sensor_name}' roi: left+right="
            f"{left + right:.3f} > 1"
        )
    if top + bottom > 1.0 + 1e-6:
        raise RuntimeError(
            f"nvblox camera '{sensor_name}' roi: top+bottom="
            f"{top + bottom:.3f} > 1"
        )


def _flatten_projective_params(pip: dict, prefix: str, params: dict) -> None:
    if not isinstance(pip, dict):
        return
    int_keys = {
        "ray_subsampling_factor",
        "sphere_tracing_ray_subsampling_factor",
    }
    for key, value in pip.items():
        if value is None:
            continue
        name = f"{prefix}.{key}"
        if key in int_keys:
            params[name] = int(value)
        elif key == "weighting_mode":
            params[name] = str(value)
        elif isinstance(value, bool):
            params[name] = value
        elif isinstance(value, (int, float)):
            params[name] = float(value)
        else:
            params[name] = value


def apply_nvblox_per_sensor_params(nvblox: dict, params: dict) -> None:
    """Flatten SSoT ``nvblox.cameras`` / ``nvblox.lidars`` for mapping_node.

    Per-sensor projective settings win over the global
    ``projective_integrator_*`` keys. Missing camera blocks still use those
    globals as C++ defaults.
    """
    cameras = nvblox.get("cameras")
    if isinstance(cameras, dict):
        color_tmpl = cameras.get("color_template") or cameras.get(
            "color_topic_template"
        )
        info_tmpl = (
            cameras.get("info_template")
            or cameras.get("color_info_template")
            or cameras.get("color_info_topic_template")
        )
        depth_tmpl = cameras.get("depth_template") or cameras.get(
            "depth_topic_template"
        )
        depth_info_tmpl = cameras.get("depth_info_template") or cameras.get(
            "depth_info_topic_template"
        )
        if color_tmpl:
            params["color_topic_template"] = str(color_tmpl)
        if info_tmpl:
            params["color_info_topic_template"] = str(info_tmpl)
        if depth_tmpl:
            params["depth_topic_template"] = str(depth_tmpl)
        if depth_info_tmpl:
            params["depth_info_topic_template"] = str(depth_info_tmpl)

        named: list[str] = []
        for key, val in cameras.items():
            if key in _NVBLOX_CAM_META_KEYS or not isinstance(val, dict):
                continue
            name = str(val.get("name") or key)
            named.append(name)
            roi = val.get("roi") or {}
            validate_image_roi(name, roi)
            pfx = f"camera.{name}"
            params[f"{pfx}.use_depth"] = bool(
                val.get("use_depth", params.get("use_depth", True))
            )
            params[f"{pfx}.use_color"] = bool(
                val.get("use_color", params.get("use_color", True))
            )
            params[f"{pfx}.roi.left"] = float(roi.get("left", 0.0) or 0.0)
            params[f"{pfx}.roi.right"] = float(roi.get("right", 0.0) or 0.0)
            params[f"{pfx}.roi.top"] = float(roi.get("top", 0.0) or 0.0)
            params[f"{pfx}.roi.bottom"] = float(roi.get("bottom", 0.0) or 0.0)
            _flatten_projective_params(
                val.get("projective_integration_parameters") or {},
                f"{pfx}.projective",
                params,
            )

        existing = [str(x) for x in (params.get("camera_names") or [])]
        if existing:
            extra = [n for n in named if n not in existing]
            params["camera_names"] = existing + extra
        elif named:
            params["camera_names"] = named

        if named:
            depth_flags = []
            color_flags = []
            for n in params.get("camera_names", named):
                cfg = cameras.get(n)
                if not isinstance(cfg, dict):
                    continue
                depth_flags.append(bool(cfg.get("use_depth", True)))
                color_flags.append(bool(cfg.get("use_color", True)))
            if depth_flags:
                params["use_depth"] = any(depth_flags)
            if color_flags:
                params["use_color"] = any(color_flags)

    lidars = nvblox.get("lidars")
    if not isinstance(lidars, dict):
        return
    lidar_cfg = lidars.get("lidar") if isinstance(lidars.get("lidar"), dict) else None
    if lidar_cfg is None:
        for _key, val in lidars.items():
            if isinstance(val, dict):
                lidar_cfg = val
                break
    if not isinstance(lidar_cfg, dict):
        return

    if "use_lidar" in lidar_cfg:
        params["use_lidar"] = bool(lidar_cfg["use_lidar"])
    topic = str(lidar_cfg.get("topic") or "").strip()
    if topic:
        if not topic.startswith("/"):
            topic = "/" + topic
        params["lidar_topic"] = topic
    for src, dst, caster in (
        ("width", "lidar_width", int),
        ("height", "lidar_height", int),
        ("elevation_below_deg", "lidar_elevation_below_deg", float),
        ("elevation_above_deg", "lidar_elevation_above_deg", float),
        ("vertical_fov_rad", "lidar_vertical_fov_rad", float),
        ("min_valid_range_m", "lidar_min_valid_range_m", float),
        ("use_lidar_motion_compensation", "use_lidar_motion_compensation", bool),
    ):
        if src in lidar_cfg and lidar_cfg[src] is not None:
            params[dst] = caster(lidar_cfg[src])

    pfx = "lidar.lidar"
    params[f"{pfx}.use_lidar"] = bool(
        lidar_cfg.get("use_lidar", params.get("use_lidar", True))
    )
    if topic:
        params[f"{pfx}.topic"] = topic
    for src in (
        "width",
        "height",
        "elevation_below_deg",
        "elevation_above_deg",
        "vertical_fov_rad",
        "min_valid_range_m",
        "use_lidar_motion_compensation",
    ):
        if src in lidar_cfg and lidar_cfg[src] is not None:
            params[f"{pfx}.{src}"] = params.get(
                {
                    "width": "lidar_width",
                    "height": "lidar_height",
                    "elevation_below_deg": "lidar_elevation_below_deg",
                    "elevation_above_deg": "lidar_elevation_above_deg",
                    "vertical_fov_rad": "lidar_vertical_fov_rad",
                    "min_valid_range_m": "lidar_min_valid_range_m",
                    "use_lidar_motion_compensation": "use_lidar_motion_compensation",
                }[src],
                lidar_cfg[src],
            )
    _flatten_projective_params(
        lidar_cfg.get("projective_integration_parameters") or {},
        f"{pfx}.projective",
        params,
    )


def build_segmentation_dora_actions(seg: dict) -> list:
    """Start dora segmentation: rgb_source -> clipseg_encoder -> seg_refine."""
    import json

    from ament_index_python.packages import get_package_prefix

    prompts_flat, group_names, group_ids = flatten_prompts(
        seg.get("prompts", ["a person"])
    )
    pos_names = [str(x) for x in seg.get("positive_groups", [])]
    neg_names = [str(x) for x in seg.get("negative_groups", [])]
    pos_idx = [i for i, n in enumerate(group_names) if n in pos_names]
    neg_idx = [i for i, n in enumerate(group_names) if n in neg_names]
    people_idx = [
        i for i, n in enumerate(group_names) if n not in pos_names and n not in neg_names
    ]

    queue_size = max(2, int(seg.get("pipeline_queue_size", 3)))
    cfg = {
        "model_name": str(seg.get("model", "CIDAS/clipseg-rd16")),
        "prompts": prompts_flat,
        "group_names": group_names,
        "group_ids": group_ids,
        "suppress_prompts": [str(x) for x in seg.get("suppress_prompts", []) if str(x)],
        "aggregate": str(seg.get("aggregate", "max")),
        "clipseg_vision_engine": str(seg.get("clipseg_vision_engine", "") or ""),
        "clipseg_film_engine": str(seg.get("clipseg_film_engine", "") or ""),
        "input_res": int(seg.get("input_res", 224)),
        "threshold": float(seg.get("threshold", 0.3)),
        "compile_mode": str(seg.get("compile_mode", "reduce-overhead")),
        "color_topic": str(seg.get("color_topic", "/camera/color/image_raw")),
        "color_topics": [str(t) for t in (seg.get("color_topics") or [])],
        "camera_names": [str(t) for t in (seg.get("camera_names") or [])],
        "dora_rgb_input": bool(seg.get("dora_rgb_input", True)),
        "ros_io": bool(seg.get("ros_io", True)),
        "use_ros_edge": bool(seg.get("use_ros_edge", True)),
        "fanout_identical": bool(seg.get("fanout_identical", False)),
        "input_hz": float(seg.get("input_hz", 0) or 0),
        "clipseg_batch_n": int(seg.get("clipseg_batch_n", 1)),
        "rgb_sync_slop_s": float(seg.get("rgb_sync_slop_s", 0.05) or 0.05),
        "rgb_sync_mode": str(seg.get("rgb_sync_mode", "latest") or "latest"),
        "rgb_sync_diag": bool(seg.get("rgb_sync_diag", True)),
        "rgb_sync_diag_every_s": float(seg.get("rgb_sync_diag_every_s", 5.0) or 5.0),
        "e2e_log": bool(seg.get("e2e_log", True)),
        "e2e_log_every_s": float(seg.get("e2e_log_every_s", 60.0) or 60.0),
        "labels_topic": str(seg.get("labels_topic", "/segmentation/labels")),
        "viz_overlay": bool(seg.get("viz_overlay", False)),
        "overlay_topic": str(seg.get("overlay_topic", "/segmentation/overlay")),
        "overlay_alpha": float(seg.get("overlay_alpha", 0.5)),
        "profile": bool(seg.get("profile", False)),
        "profile_every": int(seg.get("profile_every", 30)),
        "pipeline_queue_size": queue_size,
        "use_cuda_streams": bool(seg.get("use_cuda_streams", True)),
        "publish_coarse_traversability": bool(
            seg.get("publish_coarse_traversability", True)
        ),
        "coarse_traversability_topic": str(
            seg.get(
                "coarse_traversability_topic",
                "/segmentation/coarse_traversability",
            )
        ),
        "coarse_people_mask_topic": str(
            seg.get(
                "coarse_people_mask_topic",
                "/segmentation/coarse_people_mask",
            )
        ),
        "sam_node": bool(seg.get("sam_node", False)),
        "sam_min_area": float(seg.get("sam_min_area", 0.002)),
        "sam_max_boxes": int(seg.get("sam_max_boxes", 6)),
        "sam_max_boxes_manip": int(
            seg.get("sam_max_boxes_manip", seg.get("sam_max_boxes", 6))
        ),
        "positive_groups": pos_idx or [0],
        "negative_groups": neg_idx or [1],
        "people_groups": people_idx or [2],
        "traversability_colors": dict(seg.get("traversability_colors") or {}),
        "traversability_pack_threshold": float(
            seg.get("traversability_pack_threshold", seg.get("threshold", 0.3))
        ),
        "sam_image_encoder": str(
            seg.get(
                "sam_image_encoder",
                "/root/colcon_ws/src/perception_models/data/resnet18_image_encoder_512.engine",
            )
        ),
        "sam_mask_decoder": str(
            seg.get(
                "sam_mask_decoder",
                "/root/colcon_ws/src/perception_models/data/mobile_sam_mask_decoder_batched_512.engine",
            )
        ),
        "sam_image_size": int(seg.get("sam_image_size", 512)),
        "sam_traversability_topic": str(
            seg.get("sam_traversability_topic", "/segmentation/refined_traversability")
        ),
        "sam_people_mask_topic": str(
            seg.get("sam_people_mask_topic", "/segmentation/refined_people_mask")
        ),
        "sam_overlay": bool(seg.get("sam_overlay", False)),
        "sam_overlay_topic": str(
            seg.get("sam_overlay_topic", "/segmentation/refined_overlay")
        ),
        "yolo_owns_people": bool(seg.get("yolo_owns_people", False)),
        "yolo_detections_topic": str(
            seg.get("yolo_detections_topic", "/yolo_world/detections")
        ),
        "yolo_object_group_idx": seg.get("yolo_object_group_idx", None),
    }

    if cfg["yolo_owns_people"] and not people_idx:
        cfg["people_groups"] = []

    cfg_tf = tempfile.NamedTemporaryFile(
        mode="w", delete=False, prefix="hound_seg_", suffix=".json"
    )
    json.dump(cfg, cfg_tf, indent=2)
    cfg_tf.close()
    cfg_path = cfg_tf.name

    share = get_package_share_directory("perception_models")
    pkg_prefix = get_package_prefix("perception_models")
    lib = os.path.join(pkg_prefix, "lib", "perception_models")
    src_root = Path("/root/colcon_ws/src/perception_models")
    if not src_root.is_dir():
        src_root = Path("/home/hound/colcon_ws/src/perception_models")
    src_scripts = src_root / "scripts"
    src_df = src_root / "dora" / "segmentation_dataflow.yml"
    template = src_df if src_df.is_file() else (Path(share) / "dora" / "segmentation_dataflow.yml")
    text = template.read_text(encoding="utf-8")

    def _node_py(name: str) -> str:
        cand = src_scripts / name
        return str(cand) if cand.is_file() else os.path.join(lib, name)

    text = (
        text.replace("__SOURCE_PY__", _node_py("dora_rgb_source"))
        .replace("__ENCODER_PY__", _node_py("dora_clipseg_encoder"))
        .replace("__REFINE_PY__", _node_py("dora_seg_refine"))
        .replace("__VIZ_PY__", _node_py("dora_seg_viz"))
        .replace("__QUEUE__", str(queue_size))
    )
    df_tf = tempfile.NamedTemporaryFile(
        mode="w", delete=False, prefix="hound_seg_df_", suffix=".yml"
    )
    df_tf.write(text)
    df_tf.close()
    dataflow_path = df_tf.name

    print(
        f"[hound_core] segmentation ENABLED (dora streams): model={cfg['model_name']} "
        f"res={cfg['input_res']} "
        f"vision={'trt' if cfg.get('clipseg_vision_engine') else 'torch'} "
        f"film={'trt' if cfg.get('clipseg_film_engine') else 'torch'} "
        f"groups={group_names} "
        f"({len(prompts_flat)} sub-prompts) sam={cfg['sam_node']} "
        f"coarse_trav={cfg['publish_coarse_traversability']} "
        f"streams={cfg['use_cuda_streams']} queue={queue_size} "
        f"rgb_sync={cfg.get('rgb_sync_mode', 'latest')}/"
        f"{cfg.get('rgb_sync_slop_s', 0.05)}s "
        f"dora_rgb_input={cfg.get('dora_rgb_input', True)}"
    )
    seg_env = {"HOUND_SEG_CONFIG": cfg_path}
    if src_root.is_dir():
        prev = os.environ.get("PYTHONPATH", "")
        seg_env["PYTHONPATH"] = f"{src_root}:{prev}" if prev else str(src_root)
    return [
        ExecuteProcess(
            cmd=["dora", "run", dataflow_path],
            additional_env=seg_env,
            output="screen",
            name="hound_seg_dora",
        )
    ]


def find_ssot() -> str:
    candidates = []
    workspace_root = os.getenv("ROS_WORKSPACE")
    if workspace_root:
        candidates.append(
            os.path.join(workspace_root, "src", PACKAGE_NAME, "config", "SSoT.yaml")
        )
    candidates.append(
        os.path.join(get_package_share_directory(PACKAGE_NAME), "config", "SSoT.yaml")
    )
    for candidate in candidates:
        if os.path.exists(candidate):
            return candidate
    raise RuntimeError("Could not find SSoT.yaml. Looked in: " + ", ".join(candidates))


def realsense_streams_for_stack(
    cam: dict,
    *,
    vslam_enabled: bool,
    nvblox_enabled: bool,
    seg_enabled: bool,
) -> dict:
    """Pick RealSense streams from enabled consumers (avoids idle IR/depth load)."""
    # Explicit SSoT flags still win when no consumer needs a stream.
    need_infra = vslam_enabled
    need_depth = nvblox_enabled or bool(cam.get("enable_depth", False))
    need_color = (
        seg_enabled
        or nvblox_enabled
        or bool(cam.get("enable_color", False))
    )
    return {
        "enable_infra1": need_infra,
        "enable_infra2": need_infra,
        "enable_depth": need_depth,
        "enable_color": need_color,
    }


def realsense_camera_params(
    cam: dict,
    *,
    force_color: bool = False,
    streams: dict | None = None,
) -> dict:
    """Parameters for realsense2_camera (node or composable).

    D455 depth + IR share one depth module — same resolution and FPS.
    Color is a separate RGB sensor and may run at a different rate (e.g. 30 Hz).
    """
    stream_sel = streams or {}
    infra_w = int(cam["infra_width"])
    infra_h = int(cam["infra_height"])
    infra_fps = int(cam["fps"])
    enable_imu = bool(cam.get("enable_imu", False))
    enable_infra1 = bool(stream_sel.get("enable_infra1", True))
    enable_infra2 = bool(stream_sel.get("enable_infra2", True))
    enable_color = bool(stream_sel.get("enable_color", cam.get("enable_color", False)))
    enable_color = enable_color or force_color
    enable_depth = bool(stream_sel.get("enable_depth", cam.get("enable_depth", False)))
    color_fps = int(cam.get("color_fps", 30))
    color_profile = (
        f"{cam.get('color_width', 640)},{cam.get('color_height', 480)},"
        f"{color_fps}"
    )
    depth_w = int(cam.get("depth_width", infra_w))
    depth_h = int(cam.get("depth_height", infra_h))
    depth_fps = int(cam.get("depth_fps", cam["fps"]))

    # One profile for the shared depth module (IR streams + depth).
    need_depth_module = enable_depth or enable_infra1 or enable_infra2
    if need_depth_module:
        module_w, module_h = infra_w, infra_h
        module_fps = infra_fps
        if enable_depth:
            module_w, module_h = depth_w, depth_h
            module_fps = depth_fps
            if (enable_infra1 or enable_infra2) and (
                (infra_w, infra_h, infra_fps) != (depth_w, depth_h, depth_fps)
            ):
                print(
                    f"[hound_core] RealSense: IR {infra_w}x{infra_h}@{infra_fps} "
                    f"!= depth {depth_w}x{depth_h}@{depth_fps}; "
                    f"forcing shared depth-module profile "
                    f"{module_w}x{module_h}@{module_fps}"
                )
        module_profile = f"{module_w},{module_h},{module_fps}"
    else:
        module_profile = f"{infra_w},{infra_h},{infra_fps}"

    align_depth = bool(cam.get("align_depth", enable_depth and enable_color))

    # Inter-stream hardware sync needs matching rates; keep off for 60 vs 30.
    if "enable_sync" in cam:
        enable_sync = bool(cam.get("enable_sync"))
    else:
        enable_sync = False
    if enable_sync and enable_color and need_depth_module:
        module_fps = int(module_profile.split(",")[2])
        if color_fps != module_fps:
            print(
                f"[hound_core] RealSense: enable_sync=true but color_fps={color_fps} "
                f"!= depth-module fps={module_fps}; forcing enable_sync=false"
            )
            enable_sync = False

    params = {
        "serial_no": str(cam["serial_number"]),
        "enable_infra1": enable_infra1,
        "enable_infra2": enable_infra2,
        "enable_color": enable_color,
        "enable_depth": enable_depth,
        "depth_module.emitter_enabled": int(cam.get("emitter_enabled", 0)),
        # Match realsense2_camera initial_reset (USB hardware reset on open).
        "initial_reset": bool(cam.get("initial_reset", False)),
        # realsense2_camera ≥4.55: depth_profile (not legacy "profile").
        "depth_module.infra_profile": module_profile,
        "depth_module.depth_profile": module_profile,
        "align_depth.enable": align_depth,
        "enable_sync": enable_sync,
        "enable_gyro": enable_imu,
        "enable_accel": enable_imu,
        "gyro_fps": int(cam.get("gyro_fps", 200)),
        "accel_fps": int(cam.get("accel_fps", 200)),
        "unite_imu_method": 2,
        "infra1_qos": "SENSOR_DATA",
        "infra2_qos": "SENSOR_DATA",
        "infra1_info_qos": "SYSTEM_DEFAULT",
        "infra2_info_qos": "SYSTEM_DEFAULT",
    }
    if enable_depth:
        params["depth_qos"] = "SENSOR_DATA"
        params["depth_info_qos"] = "SYSTEM_DEFAULT"
        if "visual_preset" in cam:
            params["depth_module.visual_preset"] = int(cam["visual_preset"])
        if "clip_distance" in cam:
            params["clip_distance"] = float(cam["clip_distance"])
    if enable_color:
        params["rgb_camera.color_profile"] = color_profile
        params["color_qos"] = "SENSOR_DATA"
        params["color_info_qos"] = "SYSTEM_DEFAULT"
    if enable_imu:
        params["gyro_qos"] = "SENSOR_DATA"
        params["accel_qos"] = "SENSOR_DATA"

    print(
        f"[hound_core] RealSense profiles: depth_module={module_profile} "
        f"(infra1={enable_infra1} infra2={enable_infra2} depth={enable_depth}) "
        f"color={'on ' + color_profile if enable_color else 'off'} "
        f"align={align_depth} sync={enable_sync}"
    )
    return params


def build_realsense_composable(
    cam: dict, *, force_color: bool = False, streams: dict | None = None
) -> ComposableNode:
    camera_name = str(cam.get("camera_name", "camera"))
    params = realsense_camera_params(cam, force_color=force_color, streams=streams)
    print(
        f"[hound_core] RealSense composable: serial={params['serial_no']} "
        f"infra={params['depth_module.infra_profile']} "
        f"depth={'on ' + params['depth_module.depth_profile'] if params['enable_depth'] else 'off'} "
        f"align={params.get('align_depth.enable', False)} "
        f"imu={'on' if params['enable_gyro'] else 'off'} "
        f"qos=SENSOR_DATA"
    )
    return ComposableNode(
        name=camera_name,
        namespace="",
        package="realsense2_camera",
        plugin="realsense2_camera::RealSenseNodeFactory",
        parameters=[params],
        extra_arguments=[{"use_intra_process_comms": True}],
    )


def build_vslam_composable(cam: dict, vslam: dict) -> ComposableNode:
    """cuVSLAM composable for RealSense infra1/infra2 (nitros-compat transport)."""
    camera_name = str(cam.get("camera_name", "camera"))
    enable_imu = bool(cam.get("enable_imu", False))
    base_frame = f"{camera_name}_link"
    imu_frame = f"{camera_name}_gyro_optical_frame"
    # Relative remaps (match isaac_ros_visual_slam_realsense.launch.py).
    left_image = f"{camera_name}/infra1/image_rect_raw"
    right_image = f"{camera_name}/infra2/image_rect_raw"
    left_info = f"{camera_name}/infra1/camera_info"
    right_info = f"{camera_name}/infra2/camera_info"
    camera_optical_frames = [
        f"{camera_name}_infra1_optical_frame",
        f"{camera_name}_infra2_optical_frame",
    ]
    default_tracking = 1 if enable_imu else 0
    tracking_mode = int(vslam.get("tracking_mode", default_tracking))
    transport = "nitros-compat"  # ManagedNitrosSubscriber + SENSOR_DATA QoS

    vslam_remappings = [
        ("visual_slam/image_0", left_image),
        ("visual_slam/camera_info_0", left_info),
        ("visual_slam/image_1", right_image),
        ("visual_slam/camera_info_1", right_info),
    ]
    if enable_imu and tracking_mode == 1:
        vslam_remappings.append(("visual_slam/imu", f"{camera_name}/imu"))

    print(
        f"[hound_core] cuVSLAM composable: transport={transport} "
        f"tracking_mode={tracking_mode} "
        f"imu={'on' if enable_imu and tracking_mode == 1 else 'off'} "
        f"image_qos=SENSOR_DATA"
    )

    return ComposableNode(
        name="visual_slam_node",
        package="isaac_ros_visual_slam",
        plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
        parameters=[{
            "enable_image_denoising": bool(vslam.get("enable_image_denoising", False)),
            "rectified_images": bool(vslam.get("rectified_images", True)),
            "num_cameras": len(camera_optical_frames),
            "tracking_mode": tracking_mode,
            "gyro_noise_density": float(vslam.get("gyro_noise_density", 0.000244)),
            "gyro_random_walk": float(vslam.get("gyro_random_walk", 0.000019393)),
            "accel_noise_density": float(vslam.get("accel_noise_density", 0.001862)),
            "accel_random_walk": float(vslam.get("accel_random_walk", 0.003)),
            "calibration_frequency": float(vslam.get("calibration_frequency", 200.0)),
            "image_jitter_threshold_ms": float(
                vslam.get("image_jitter_threshold_ms", 22.0)
            ),
            "publish_map_to_odom_tf": bool(vslam.get("publish_map_to_odom_tf", False)),
            "publish_odom_to_base_tf": bool(vslam.get("publish_odom_to_base_tf", False)),
            "base_frame": base_frame,
            "imu_frame": imu_frame,
            "enable_slam_visualization": bool(
                vslam.get("enable_slam_visualization", True)
            ),
            "enable_landmarks_view": bool(vslam.get("enable_landmarks_view", True)),
            "enable_observations_view": bool(
                vslam.get("enable_observations_view", True)
            ),
            "camera_optical_frames": camera_optical_frames,
            # Isaac default is SENSOR_DATA; set explicitly for RealSense BEST_EFFORT.
            "image_qos": str(vslam.get("image_qos", "SENSOR_DATA")),
            "imu_qos": str(vslam.get("imu_qos", "SENSOR_DATA")),
        }],
        remappings=vslam_remappings,
    )


def build_vslam_container(cam: dict, vslam: dict) -> ComposableNodeContainer:
    """cuVSLAM-only container for RealSense infra streams."""
    visual_slam_node = build_vslam_composable(cam, vslam)
    return ComposableNodeContainer(
        name="visual_slam_launch_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[visual_slam_node],
        output="screen",
    )


def build_realsense_vslam_container(
    cam: dict, vslam: dict, *, force_color: bool = False
) -> ComposableNodeContainer:
    """RealSense + cuVSLAM in one MT container (NVIDIA-style co-location).

    Stock Intel realsense2_camera is not a NITROS publisher; ManagedNitrosSubscriber
    still converts sensor_msgs/Image. Co-location + SENSOR_DATA QoS matches the
    official isaac_ros_visual_slam_realsense pattern more closely than split processes.
    """
    camera_node = build_realsense_composable(cam, force_color=force_color)
    vslam_node = build_vslam_composable(cam, vslam)
    print(
        "[hound_core] RealSense+cuVSLAM co-located in visual_slam_launch_container "
        "(component_container_mt, SENSOR_DATA QoS)"
    )
    return ComposableNodeContainer(
        name="visual_slam_launch_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[camera_node, vslam_node],
        output="screen",
    )


def build_nvblox_node(
    nvblox: dict, cam: dict, seg: dict, lidar: dict | None = None
) -> Node:
    """nvblox: optional depth + color/seg RGB (+ people mask) and optional lidar.

    Geometry can come from depth and/or lidar. Color alone does not build TSDF.
    People mask applies to the depth path only (not lidar).
    """
    camera_name = str(cam.get("camera_name", "camera"))
    lidar = lidar or {}
    voxel_size = float(nvblox.get("voxel_size", 0.05))
    use_people_mask = bool(nvblox.get("use_people_mask", True))
    use_lidar = bool(nvblox.get("use_lidar", False))
    # Depth is optional: RGB + lidar is a valid geometry path.
    if "use_depth" in nvblox:
        use_depth = bool(nvblox.get("use_depth"))
    else:
        use_depth = bool(cam.get("enable_depth", False))
    use_color = bool(nvblox.get("use_color", True))
    global_frame = str(nvblox.get("global_frame", "odom"))
    map_clearing_frame = str(nvblox.get("map_clearing_frame_id", f"{camera_name}_link"))

    if use_people_mask and not use_depth:
        print(
            "[hound_core] nvblox use_people_mask=true but use_depth=false — "
            "people mask has no depth path; disabling people mask"
        )
        use_people_mask = False
    if not use_depth and not use_lidar:
        print(
            "[hound_core] nvblox WARNING: use_depth=false and use_lidar=false — "
            "no geometry source (color alone will not build a TSDF)"
        )

    align = bool(cam.get("align_depth", False))
    if align:
        depth_image = f"/{camera_name}/aligned_depth_to_color/image_raw"
        depth_info = f"/{camera_name}/aligned_depth_to_color/camera_info"
    else:
        depth_image = f"/{camera_name}/depth/image_rect_raw"
        depth_info = f"/{camera_name}/depth/camera_info"

    default_color = f"/{camera_name}/color/image_raw"
    color_info = f"/{camera_name}/color/camera_info"
    color_image = str(nvblox.get("color_topic") or "").strip() or default_color
    if color_image and not color_image.startswith("/"):
        color_image = "/" + color_image
    # Allow pointing at segmentation.sam_traversability_topic by name alias.
    if color_image in ("sam_traversability", "traversability"):
        color_image = str(
            seg.get("sam_traversability_topic", "/segmentation/refined_traversability")
        )
        if not color_image.startswith("/"):
            color_image = "/" + color_image

    people_mask = str(
        nvblox.get("people_mask_topic")
        or seg.get("sam_people_mask_topic")
        or "/segmentation/refined_people_mask"
    )
    if people_mask and not people_mask.startswith("/"):
        people_mask = "/" + people_mask

    # Prefer deskewed cloud: composite in-process deskew publishes on cloud_topic;
    # legacy unitree path may use a separate deskewer output topic.
    deskew = lidar.get("deskewer") or {}
    default_lidar_topic = str(lidar.get("cloud_topic", "/unilidar/cloud"))
    if not default_lidar_topic.startswith("/"):
        default_lidar_topic = "/" + default_lidar_topic
    if lidar_composite_deskew_enabled(lidar):
        pass  # canonical cloud_topic is already deskewed
    elif bool(deskew.get("enabled", False)):
        default_lidar_topic = str(
            deskew.get("output_topic", "/unilidar/cloud_deskewed")
        )
        if not default_lidar_topic.startswith("/"):
            default_lidar_topic = "/" + default_lidar_topic
    lidar_topic = str(nvblox.get("lidar_topic") or default_lidar_topic)
    if lidar_topic and not lidar_topic.startswith("/"):
        lidar_topic = "/" + lidar_topic

    params_file = os.path.join(
        get_package_share_directory(PACKAGE_NAME),
        "config",
        "nvblox_hound.yaml",
    )
    overrides = {
        "voxel_size": voxel_size,
        "global_frame": global_frame,
        "map_clearing_frame_id": map_clearing_frame,
        "map_clearing_radius_m": float(nvblox.get("map_clearing_radius_m", 25.0)),
        "layer_visualization_exclusion_radius_m": float(
            nvblox.get("layer_visualization_exclusion_radius_m", 25.0)
        ),
        "layer_visualization_exclusion_height_m": float(
            nvblox.get("layer_visualization_exclusion_height_m", 3.0)
        ),
        "max_back_projection_distance": float(
            nvblox.get("max_back_projection_distance", 25.0)
        ),
        "esdf_slice_bounds_visualization_attachment_frame_id": map_clearing_frame,
        "use_depth": use_depth,
        "use_color": use_color,
        "use_lidar": use_lidar,
        "use_segmentation": use_people_mask,
        "mapping_type": (
            "human_with_static_tsdf" if use_people_mask else "static_tsdf"
        ),
        "input_qos": "SENSOR_DATA",
        "integrate_depth_rate_hz": float(
            nvblox.get("integrate_depth_rate_hz", 20.0)
        ),
        "integrate_color_rate_hz": float(
            nvblox.get("integrate_color_rate_hz", 5.0)
        ),
        "update_esdf_rate_hz": float(nvblox.get("update_esdf_rate_hz", 10.0)),
        "update_mesh_rate_hz": float(nvblox.get("update_mesh_rate_hz", 5.0)),
        "publish_layer_rate_hz": float(
            nvblox.get("publish_layer_rate_hz", 5.0)
        ),
        "static_mapper": {
            "esdf_slice_height": float(nvblox.get("esdf_slice_height", 0.0)),
            "esdf_slice_min_height": float(nvblox.get("esdf_slice_min_height", -0.1)),
            "esdf_slice_max_height": float(nvblox.get("esdf_slice_max_height", 0.3)),
        },
        "dynamic_mapper": {
            "esdf_slice_height": float(nvblox.get("esdf_slice_height", 0.0)),
            "esdf_slice_min_height": float(nvblox.get("esdf_slice_min_height", -0.1)),
            "esdf_slice_max_height": float(nvblox.get("esdf_slice_max_height", 0.3)),
        },
    }
    # Projective max: set both camera and lidar keys (flat dotted names so YAML
    # nested static_mapper is not wiped / left at the old 5 m depth default).
    integ_max = float(
        nvblox.get(
            "projective_integrator_max_integration_distance_m",
            nvblox.get("lidar_projective_integrator_max_integration_distance_m", 15.0),
        )
    )
    lidar_integ_max = float(
        nvblox.get("lidar_projective_integrator_max_integration_distance_m", integ_max)
    )
    overrides["static_mapper.projective_integrator_max_integration_distance_m"] = (
        integ_max
    )
    overrides[
        "static_mapper.lidar_projective_integrator_max_integration_distance_m"
    ] = lidar_integ_max
    overrides["dynamic_mapper.projective_integrator_max_integration_distance_m"] = (
        integ_max
    )
    overrides[
        "dynamic_mapper.lidar_projective_integrator_max_integration_distance_m"
    ] = lidar_integ_max
    # View-based TSDF decay needs a camera depth view. With lidar-only geometry
    # it spams "Last view not set… Decaying all voxels" and clears the map.
    if not use_depth:
        overrides["decay_tsdf_rate_hz"] = float(
            nvblox.get("decay_tsdf_rate_hz", 0.0)
        )
    elif "decay_tsdf_rate_hz" in nvblox:
        overrides["decay_tsdf_rate_hz"] = float(nvblox["decay_tsdf_rate_hz"])
    if use_lidar:
        # Prefer nvblox overrides; else mirror lidar organizer model.
        lidar_w = int(nvblox.get("lidar_width", lidar.get("lidar_width", 360)))
        lidar_h = int(nvblox.get("lidar_height", lidar.get("lidar_height", 90)))
        lidar_vfov = float(
            nvblox.get(
                "lidar_vertical_fov_rad",
                lidar.get("lidar_vertical_fov_rad", 2.094395),
            )
        )
        overrides.update({
            "lidar_width": lidar_w,
            "lidar_height": lidar_h,
            "lidar_vertical_fov_rad": lidar_vfov,
            "lidar_min_valid_range_m": float(
                nvblox.get("lidar_min_valid_range_m", 0.1)
            ),
            "use_non_equal_vertical_fov_lidar_params": bool(
                nvblox.get("use_non_equal_vertical_fov_lidar_params", False)
            ),
            "use_lidar_motion_compensation": (
                False
                if lidar_composite_deskew_enabled(lidar)
                else bool(nvblox.get("use_lidar_motion_compensation", False))
            ),
            "pointcloud2_timestamps_are_relative": bool(
                nvblox.get("pointcloud2_timestamps_are_relative", False)
            ),
            "integrate_lidar_rate_hz": float(
                nvblox.get("integrate_lidar_rate_hz", 10.0)
            ),
        })
        if lidar_composite_deskew_enabled(lidar) and bool(
            nvblox.get("use_lidar_motion_compensation", False)
        ):
            print(
                "[hound_core] nvblox: forcing use_lidar_motion_compensation=false "
                "(lidar composite in-process deskew)"
            )

    remappings = [
        ("camera_0/color/image", color_image),
        ("camera_0/color/camera_info", color_info),
    ]
    if use_depth:
        remappings.extend([
            ("camera_0/depth/image", depth_image),
            ("camera_0/depth/camera_info", depth_info),
        ])
    if use_people_mask:
        remappings.extend([
            ("camera_0/mask/image", people_mask),
            ("camera_0/mask/camera_info", color_info),
        ])
    if use_lidar:
        remappings.append(("pointcloud", lidar_topic))

    print(
        f"[hound_core] nvblox ENABLED: voxel_size={voxel_size} m "
        f"use_depth={use_depth} use_lidar={use_lidar} use_color={use_color} "
        f"color={color_image} "
        f"people_mask={'on -> ' + people_mask if use_people_mask else 'off'} "
        f"lidar={'on -> ' + lidar_topic if use_lidar else 'off'} "
        f"depth={depth_image if use_depth else 'off'} "
        f"global_frame={global_frame} "
        f"clear_radius={overrides['map_clearing_radius_m']} m "
        f"viz_radius={overrides['layer_visualization_exclusion_radius_m']} m"
    )
    if use_lidar and use_people_mask:
        print(
            "[hound_core] nvblox NOTE: people mask applies to depth only; "
            "lidar integrates as static geometry (NVIDIA examples often avoid "
            "combining lidar + people mode — watch for map ghosts on people)"
        )
    if use_lidar:
        print(
            f"[hound_core] nvblox lidar model: "
            f"{overrides['lidar_width']}x{overrides['lidar_height']} "
            f"vfov={overrides['lidar_vertical_fov_rad']:.3f} rad "
            f"integrate_max={lidar_integ_max} m "
            f"(projective_max={integ_max} m) — "
            "cloud must be organized (width*height == point count)"
        )

    return Node(
        package="nvblox_ros",
        executable="nvblox_node",
        name="nvblox_node",
        output="screen",
        parameters=[params_file, overrides],
        remappings=remappings,
    )


def build_hound_mapping_node(
    nvblox: dict, cam: dict, seg: dict, lidar: dict | None = None
) -> Node:
    """In-house nvblox mapping: LocalMap elev/cost."""
    camera_name = str(cam.get("camera_name", "camera"))
    lidar = lidar or {}
    use_people_mask = bool(nvblox.get("use_people_mask", False))
    use_lidar = bool(nvblox.get("use_lidar", False))
    if "use_depth" in nvblox:
        use_depth = bool(nvblox.get("use_depth"))
    else:
        use_depth = bool(cam.get("enable_depth", False))
    use_color = bool(nvblox.get("use_color", True))
    trav_colors = dict(seg.get("traversability_colors") or {})
    none_rgb = trav_colors.get("none") or [0, 0, 255]
    if not isinstance(none_rgb, (list, tuple)) or len(none_rgb) < 3:
        none_rgb = [0, 0, 255]
    none_r, none_g, none_b = (int(none_rgb[0]), int(none_rgb[1]), int(none_rgb[2]))
    ntrav_rgb = trav_colors.get("non_traversable") or [0, 0, 0]
    if (
        isinstance(ntrav_rgb, (list, tuple))
        and len(ntrav_rgb) >= 3
        and [int(ntrav_rgb[0]), int(ntrav_rgb[1]), int(ntrav_rgb[2])]
        == [none_r, none_g, none_b]
        and bool(nvblox.get("skip_semantic_none", True))
    ):
        print(
            "[hound_core] WARN: traversability_colors.none == non_traversable; "
            "mapper skip_semantic_none would also drop obstacle color. "
            "Use a distinct none RGB (e.g. [0, 0, 255])."
        )
    global_frame = str(nvblox.get("global_frame", "odom"))
    map_clearing_frame = str(nvblox.get("map_clearing_frame_id", f"{camera_name}_link"))

    if use_people_mask and not use_depth:
        use_people_mask = False

    align = bool(cam.get("align_depth", False))
    if align:
        depth_image = f"/{camera_name}/aligned_depth_to_color/image_raw"
        depth_info = f"/{camera_name}/aligned_depth_to_color/camera_info"
    else:
        depth_image = f"/{camera_name}/depth/image_rect_raw"
        depth_info = f"/{camera_name}/depth/camera_info"

    default_color = f"/{camera_name}/color/image_raw"
    color_info = f"/{camera_name}/color/camera_info"
    color_image = str(nvblox.get("color_topic") or "").strip() or default_color
    if color_image and not color_image.startswith("/"):
        color_image = "/" + color_image
    if color_image in ("sam_traversability", "traversability"):
        color_image = str(
            seg.get("sam_traversability_topic", "/segmentation/refined_traversability")
        )
        if not color_image.startswith("/"):
            color_image = "/" + color_image

    people_mask = str(
        nvblox.get("people_mask_topic")
        or seg.get("sam_people_mask_topic")
        or "/segmentation/refined_people_mask"
    )
    if people_mask and not people_mask.startswith("/"):
        people_mask = "/" + people_mask

    deskew = lidar.get("deskewer") or {}
    default_lidar_topic = str(lidar.get("cloud_topic", "/unilidar/cloud"))
    if not default_lidar_topic.startswith("/"):
        default_lidar_topic = "/" + default_lidar_topic
    if lidar_composite_deskew_enabled(lidar):
        pass
    elif bool(deskew.get("enabled", False)):
        default_lidar_topic = str(
            deskew.get("output_topic", "/unilidar/cloud_deskewed")
        )
        if not default_lidar_topic.startswith("/"):
            default_lidar_topic = "/" + default_lidar_topic
    lidar_topic = str(nvblox.get("lidar_topic") or default_lidar_topic)
    if lidar_topic and not lidar_topic.startswith("/"):
        lidar_topic = "/" + lidar_topic

    integ_max = float(
        nvblox.get(
            "projective_integrator_max_integration_distance_m",
            nvblox.get("lidar_projective_integrator_max_integration_distance_m", 15.0),
        )
    )
    lidar_integ_max = float(
        nvblox.get("lidar_projective_integrator_max_integration_distance_m", integ_max)
    )
    bag_replay = bool(nvblox.get("bag_replay_mode", False))

    params = {
        "global_frame": global_frame,
        "map_clearing_frame_id": map_clearing_frame,
        "voxel_size": float(nvblox.get("voxel_size", 0.05)),
        "elevation_resolution": float(
            nvblox.get("elevation_resolution", nvblox.get("voxel_size", 0.05))
        ),
        "map_clearing_radius_m": float(nvblox.get("map_clearing_radius_m", 32.0)),
        "local_map_size_m": float(nvblox.get("local_map_size_m", 0.0)),
        "max_integration_distance_m": integ_max,
        "lidar_max_integration_distance_m": lidar_integ_max,
        "truncation_distance_vox": float(
            nvblox.get("projective_integrator_truncation_distance_vox", 4.0)
        ),
        "projective_max_weight": float(
            nvblox.get("projective_integrator_max_weight", 5.0)
        ),
        "weighting_mode": str(
            nvblox.get("projective_integrator_weighting_mode", "inverse_square")
        ),
        "invalid_depth_decay_factor": float(
            nvblox.get(
                "projective_tsdf_integrator_invalid_depth_decay_factor", -1.0
            )
        ),
        "raycast_subsampling_factor": int(
            nvblox.get("raycast_subsampling_factor", 4)
        ),
        "color_max_integration_distance_m": float(
            nvblox.get("color_integrator_max_integration_distance_m", integ_max)
        ),
        "color_sphere_tracer_max_ray_length_m": float(
            nvblox.get(
                "color_integrator_sphere_tracer_max_ray_length_m",
                nvblox.get("color_integrator_max_integration_distance_m", integ_max),
            )
        ),
        "color_sphere_tracing_ray_subsampling_factor": int(
            nvblox.get(
                "color_integrator_sphere_tracing_ray_subsampling_factor", 4
            )
        ),
        "color_measurement_weight": float(
            nvblox.get("color_integrator_measurement_weight", 0.8)
        ),
        "lethal_slope_deg": float(nvblox.get("lethal_slope_deg", 60.0)),
        "do_inpaint": bool(nvblox.get("do_inpaint", True)),
        "inpaint_resolution_m": float(nvblox.get("inpaint_resolution_m", 0.25)),
        "inpaint_radius": int(nvblox.get("inpaint_radius", 3)),
        "elev_median_ksize": int(nvblox.get("elev_median_ksize", 5)),
        "unobserved_luminance": float(nvblox.get("unobserved_luminance", 128.0)),
        "tsdf_weight_min": float(nvblox.get("tsdf_weight_min", 0.001)),
        "color_weight_min": float(nvblox.get("color_weight_min", 0.001)),
        "color_z_search_half_band_m": float(
            nvblox.get("color_z_search_half_band_m", 0.0)
        ),
        "color_z_column_above_m": float(
            nvblox.get("color_z_column_above_m", 0.0)
        ),
        "bev_occ_tsdf_max_m": float(nvblox.get("bev_occ_tsdf_max_m", 0.0)),
        "robot_height_m": float(nvblox.get("robot_height_m", 0.4)),
        "elev_z_min_rel": float(nvblox.get("elev_z_min_rel", -5.0)),
        "elev_z_max_rel": float(nvblox.get("elev_z_max_rel", 2.0)),
        "use_depth": use_depth,
        "use_color": use_color,
        "use_lidar": use_lidar,
        "debug_semantic_all_traversable": bool(
            nvblox.get("debug_semantic_all_traversable", False)
        ),
        "skip_semantic_none": bool(nvblox.get("skip_semantic_none", True)),
        "semantic_none_r": none_r,
        "semantic_none_g": none_g,
        "semantic_none_b": none_b,
        "use_people_mask": use_people_mask,
        "depth_ignore_bottom_fraction": float(
            nvblox.get("depth_ignore_bottom_fraction", 0.0)
        ),
        "depth_topic": depth_image,
        "depth_info_topic": depth_info,
        "color_topic": color_image,
        "color_info_topic": color_info,
        "lidar_topic": lidar_topic,
        "people_mask_topic": people_mask,
        "color_topic_template": str(nvblox.get("color_topic_template", "")),
        "color_info_topic_template": str(
            nvblox.get("color_info_topic_template", "")
        ),
        "lidar_width": int(nvblox.get("lidar_width", lidar.get("lidar_width", 360))),
        "lidar_height": int(nvblox.get("lidar_height", lidar.get("lidar_height", 90))),
        "lidar_vertical_fov_rad": float(
            nvblox.get(
                "lidar_vertical_fov_rad",
                lidar.get("lidar_vertical_fov_rad", 2.094395),
            )
        ),
        # Mid-360 asymmetric FoV (deg). Prefer over symmetric vertical_fov.
        "lidar_elevation_below_deg": float(
            nvblox.get(
                "lidar_elevation_below_deg",
                lidar.get("lidar_elevation_below_deg", 0.0),
            )
        ),
        "lidar_elevation_above_deg": float(
            nvblox.get(
                "lidar_elevation_above_deg",
                lidar.get("lidar_elevation_above_deg", 0.0),
            )
        ),
        "lidar_min_valid_range_m": float(nvblox.get("lidar_min_valid_range_m", 0.3)),
        "use_lidar_motion_compensation": (
            False
            if lidar_composite_deskew_enabled(lidar)
            else bool(nvblox.get("use_lidar_motion_compensation", False))
        ),
        "map_clear_rate_hz": float(nvblox.get("map_clear_rate_hz", 20.0)),
        "map_clear_topic": str(nvblox.get("map_clear_topic", "~/map_clear")),
        "mapper_rate_hz": float(
            nvblox.get(
                "mapper_rate_hz",
                nvblox.get("publish_map_rate_hz", 20.0),
            )
        ),
        "publish_map_rate_hz": float(nvblox.get("publish_map_rate_hz", 20.0)),
        "extract_on_depth": bool(nvblox.get("extract_on_depth", False)),
        "dump_elev_dir": str(nvblox.get("dump_elev_dir", "") or ""),
        "dump_elev_rate_hz": float(nvblox.get("dump_elev_rate_hz", 20.0)),
        "dump_elev_n_frames": int(nvblox.get("dump_elev_n_frames", 0)),
        "layer_cake_path": str(
            nvblox.get(
                "layer_cake_path",
                "/root/colcon_ws/maps/hound_tsdf.layercake",
            )
            or "/root/colcon_ws/maps/hound_tsdf.layercake"
        ),
        "prior_layer_cake_path": str(
            nvblox.get("prior_layer_cake_path", "") or ""
        ),
        "prior_xyz_yaw": [
            float(x)
            for x in (nvblox.get("prior_xyz_yaw") or [0.0, 0.0, 0.0, 0.0])
        ],
        "prior_fill_enabled": bool(nvblox.get("prior_fill_enabled", True)),
        "lethal_map_path": str(nvblox.get("lethal_map_path", "") or ""),
        "map_frame": str(nvblox.get("map_frame", "map")),
        "save_map_odom_tf": bool(nvblox.get("save_map_odom_tf", True)),
        "publish_tsdf_color_mesh": bool(
            nvblox.get("publish_tsdf_color_mesh", False)
        ),
        "tsdf_color_mesh_rate_hz": float(
            nvblox.get("tsdf_color_mesh_rate_hz", 1.0)
        ),
        "tsdf_color_mesh_max_triangles": int(
            nvblox.get("tsdf_color_mesh_max_triangles", 500000)
        ),
        "publish_tsdf_voxels": bool(nvblox.get("publish_tsdf_voxels", False)),
        "tsdf_voxel_rate_hz": float(nvblox.get("tsdf_voxel_rate_hz", 1.0)),
        "tsdf_voxel_min_weight": float(
            nvblox.get("tsdf_voxel_min_weight", 0.1)
        ),
        "tsdf_voxel_max_distance_m": float(
            nvblox.get("tsdf_voxel_max_distance_m", 0.0)
        ),
        "tsdf_voxel_max_points": int(
            nvblox.get("tsdf_voxel_max_points", 400000)
        ),
        "publish_lidar_depth_image": bool(
            nvblox.get("publish_lidar_depth_image", False)
        ),
        "publish_lidar_tsdf_probe": bool(
            nvblox.get("publish_lidar_tsdf_probe", False)
        ),
        "lidar_tsdf_probe_max_points": int(
            nvblox.get("lidar_tsdf_probe_max_points", 4000)
        ),
        "tf_lookup_timeout_s": float(
            nvblox.get(
                "tf_lookup_timeout_s",
                0.2 if bag_replay else 0.1,
            )
        ),
        # Lidar scan-start stamps are often tens of ms behind newest odom TF;
        # fall back to latest instead of dropping the cloud.
        "tf_fallback_to_latest": bool(
            nvblox.get("tf_fallback_to_latest", True)
        ),
        "odom_topic": str(
            nvblox.get("odom_topic")
            or ((lidar.get("composite") or {}).get("deskew") or {}).get(
                "odom_topic"
            )
            or (lidar.get("deskew") or {}).get("odom_topic")
            or "/ekf/odometry"
        ),
        "pose_buffer_s": float(
            nvblox.get(
                "pose_buffer_s",
                ((lidar.get("composite") or {}).get("deskew") or {}).get(
                    "pose_buffer_s", 1.0
                ),
            )
        ),
        "base_frame": str(nvblox.get("base_frame", "base_link")),
    }
    # launch_ros rejects empty list for array params.
    if len(params["prior_xyz_yaw"]) < 4:
        params["prior_xyz_yaw"] = [0.0, 0.0, 0.0, 0.0]
    # launch_ros rejects empty list/tuple for array params ("got '()'").
    camera_names = [str(x) for x in (nvblox.get("camera_names") or [])]
    if camera_names:
        params["camera_names"] = camera_names
        # Multi-cam depth must match stereo_composite align_depth (people-mask
        # path forces aligned_depth_to_color — native image_rect_raw goes quiet).
        if align:
            params["depth_topic_template"] = (
                "/{name}/aligned_depth_to_color/image_raw"
            )
            params["depth_info_topic_template"] = (
                "/{name}/aligned_depth_to_color/camera_info"
            )
        else:
            params["depth_topic_template"] = "/{name}/depth/image_rect_raw"
            params["depth_info_topic_template"] = "/{name}/depth/camera_info"

    apply_nvblox_per_sensor_params(nvblox, params)
    camera_names = [str(x) for x in (params.get("camera_names") or [])]
    use_depth = bool(params.get("use_depth", use_depth))
    use_color = bool(params.get("use_color", use_color))
    use_lidar = bool(params.get("use_lidar", use_lidar))

    print(
        f"[hound_core] hound_mapping ENABLED: voxel={params['voxel_size']} "
        f"depth={use_depth} lidar={use_lidar} color={use_color} "
        f"cams={camera_names or ['(legacy single)']} "
        f"depth_tmpl={params.get('depth_topic_template') or params['depth_topic']} "
        f"color_tmpl={params.get('color_topic_template') or '(per-cam RGB)'} "
        f"mapper_hz={params['mapper_rate_hz']} "
        f"~/local_map, clear_r={params['map_clearing_radius_m']}"
    )

    extra: dict = {}
    if bag_replay:
        # Namespace moves ~/ pubs (local_map, mesh, voxels, …) under
        # /debug/hound_mapping/*. Sensor params stay absolute, so bag inputs
        # are unchanged.
        prefix = str(nvblox.get("bag_replay_topic_prefix", "debug") or "debug").strip(
            "/"
        )
        extra["namespace"] = prefix
        params["use_sim_time"] = True
        print(
            f"[hound_core] hound_mapping bag_replay_mode: use_sim_time=true, "
            f"outputs → /{prefix}/hound_mapping/{{local_map,...}}"
        )

    return Node(
        package="hound_mapping",
        executable="mapping_node",
        name="hound_mapping",
        output="screen",
        parameters=[params],
        **extra,
    )


def build_nav_dora_actions(nav: dict) -> list:
    """Manager / planner / controller via ``dora run`` (HOUND_NAV_CONFIG JSON).

    Embeds the full SSoT ``nav:`` stack (MPPI / Dynamics / Cost / Planner / …)
    so nodes do not load a separate YAML.
    """
    import copy
    import json
    from pathlib import Path

    from ament_index_python.packages import get_package_prefix
    from launch.actions import ExecuteProcess

    ctrl_hz = float(nav.get("control_rate_hz", 20.0))
    planner_hz = float(nav.get("planner_hz", 5.0))
    tick_hz = ctrl_hz
    tick_ms = max(10, int(round(1000.0 / max(tick_hz, 1.0))))
    stack_keys = (
        "MPPI_config",
        "Map_config",
        "Dynamics_config",
        "Sampling_config",
        "Cost_config",
        "Planner_config",
        "lookahead",
        "wp_radius",
    )
    missing = [k for k in stack_keys if k not in nav]
    if missing:
        raise RuntimeError(
            "SSoT nav: missing stack keys "
            + ", ".join(missing)
            + " (MPPI/planner params must live under nav: in SSoT.yaml)"
        )
    cfg = {
        "local_map_topic": str(
            nav.get("local_map_topic", "/hound_mapping/local_map")
        ),
        "state_topic": str(
            nav.get("state_topic", "/hound_fcu_control/control_state")
        ),
        "path_topic": str(nav.get("path_topic", "/mission/path")),
        "goal_topic": str(nav.get("goal_topic", "/goal_pose")),
        "plan_frame": str(nav.get("plan_frame", "odom")),
        "cmd_topic": str(nav.get("cmd_topic", "/hound_nav/cmd_ackermann")),
        "plan_topic": str(nav.get("plan_topic", "/hound_nav/local_plan")),
        "plan_markers_topic": str(
            nav.get("plan_markers_topic", "/hound_nav/local_plan_arrows")
        ),
        "plan_diagnostics_topic": str(
            nav.get("plan_diagnostics_topic", "/hound_nav/planner_diagnostics")
        ),
        "control_rate_hz": ctrl_hz,
        "planner_hz": planner_hz,
        "cruise_speed_mps": float(nav.get("cruise_speed_mps", 10.0)),
        "control_state_dims": int(nav.get("control_state_dims", 17)),
        "track_ref_metric": str(nav.get("track_ref_metric", "screw")),
        "screw_length_m": float(nav.get("screw_length_m", 1.0)),
        "planner_cv_viz": bool(nav.get("planner_cv_viz", True)),
        "planner_cv_viz_window": str(
            nav.get("planner_cv_viz_window", "hound_planner_vis")
        ),
        "planner_cv_viz_size": int(nav.get("planner_cv_viz_size", 480)),
    }
    for k in stack_keys:
        cfg[k] = copy.deepcopy(nav[k])
    cfg_tf = tempfile.NamedTemporaryFile(
        mode="w", delete=False, prefix="hound_nav_", suffix=".json"
    )
    json.dump(cfg, cfg_tf, indent=2)
    cfg_tf.close()

    share = get_package_share_directory("hound_nav")
    prefix = get_package_prefix("hound_nav")
    lib = os.path.join(prefix, "lib", "hound_nav")
    src_root = Path("/home/hound/colcon_ws/src/hound_nav")
    if not src_root.is_dir():
        src_root = Path("/root/colcon_ws/src/hound_nav")
    src_mod = src_root / "hound_nav"
    src_df = src_root / "dora" / "nav_dataflow.yml"
    template = src_df if src_df.is_file() else (Path(share) / "dora" / "nav_dataflow.yml")

    def _node_py(mod_name: str, exe_name: str) -> str:
        cand = src_mod / mod_name
        return str(cand) if cand.is_file() else os.path.join(lib, exe_name)

    text = (
        template.read_text(encoding="utf-8")
        .replace("__MANAGER_PY__", _node_py("manager_dora_node.py", "nav_manager"))
        .replace("__PLANNER_PY__", _node_py("planner_dora_node.py", "nav_planner"))
        .replace("__CONTROLLER_PY__", _node_py("controller_dora_node.py", "nav_controller"))
        .replace("__CTRL_TICK_MS__", str(tick_ms))
    )
    df_tf = tempfile.NamedTemporaryFile(
        mode="w", delete=False, prefix="hound_nav_df_", suffix=".yml"
    )
    df_tf.write(text)
    df_tf.close()

    py_path = os.environ.get("PYTHONPATH", "")
    ws = os.environ.get("ROS_WORKSPACE", "/root/colcon_ws")
    torch_ext = os.environ.get(
        "TORCH_EXTENSIONS_DIR", os.path.join(ws, "cache", "torch_extensions")
    )
    Path(torch_ext).mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["HOUND_NAV_CONFIG"] = cfg_tf.name
    env["PYTHONPATH"] = str(src_root) + (os.pathsep + py_path if py_path else "")
    env["TORCH_EXTENSIONS_DIR"] = torch_ext
    env["TORCH_CUDA_ARCH_LIST"] = os.environ.get("TORCH_CUDA_ARCH_LIST", "8.7")
    env["ROS_WORKSPACE"] = ws
    print(
        f"[hound_core] nav ENABLED (dora): map={cfg['local_map_topic']} "
        f"state={cfg['state_topic']} cmd={cfg['cmd_topic']} "
        f"planner_hz={planner_hz} tick={tick_ms}ms "
        f"cv_viz={cfg['planner_cv_viz']} wp_radius={float(cfg['wp_radius']):.2f}m "
        f"jit={torch_ext} (stack from SSoT nav:)"
    )
    acts = [
        ExecuteProcess(
            cmd=["dora", "run", df_tf.name],
            additional_env=env,
            output="screen",
            name="hound_nav_dora",
        )
    ]
    mm = dict(nav.get("mission_manager") or {})
    if bool(mm.get("enabled", True)):
        acts.append(build_mission_manager_node(nav, mm))
    return acts


def build_mission_manager_node(nav: dict, mm: dict) -> Node:
    goal_topic = str(mm.get("goal_topic", nav.get("goal_topic", "/goal_pose")))
    params = {
        "mode": str(mm.get("mode", "gps")),
        "gps_topic": str(mm.get("gps_topic", "/hound_fcu_control/gps/fix")),
        "gps_fix_type_topic": str(
            mm.get("gps_fix_type_topic", "/hound_fcu_control/gps/fix_type")
        ),
        "imu_topic": str(mm.get("imu_topic", "/hound_fcu_control/imu")),
        "gps_waypoints_topic": str(
            mm.get("gps_waypoints_topic", "/hound_fcu_control/mission/gps")
        ),
        "goal_topic": goal_topic,
        "path_viz_topic": str(
            mm.get("path_viz_topic", "/hound_nav/mission/waypoints")
        ),
        "state_topic": str(
            mm.get("state_topic", nav.get("state_topic", "/hound_fcu_control/control_state"))
        ),
        "frame_id": str(mm.get("frame_id", "odom")),
        "goal_frame_id": str(mm.get("goal_frame_id", "odom")),
        "min_fix_type": int(mm.get("min_fix_type", 3)),
        "max_h_acc_m": float(mm.get("max_h_acc_m", 2.5)),
        "update_wp_local_from_gps": bool(mm.get("update_wp_local_from_gps", False)),
        "wp_radius": float(mm.get("wp_radius", 3.0)),
        "publish_hz": float(mm.get("publish_hz", 0.25)),
        "mission_file": str(mm.get("mission_file", "")),
        "record": bool(mm.get("record", True)),
        "load_on_start": bool(mm.get("load_on_start", False)),
        "save_on_shutdown": bool(mm.get("save_on_shutdown", True)),
        "publish_goals": bool(mm.get("publish_goals", False)),
        "min_separation_m": float(mm.get("min_separation_m", 0.3)),
        "waypoint_topic": str(mm.get("waypoint_topic", "/goal_pose")),
        "path_interp": str(mm.get("path_interp", "none")),
        "bezier_samples": int(mm.get("bezier_samples", 40)),
        "lookahead": float(mm.get("lookahead", nav.get("lookahead", 8.0))),
    }
    print(
        f"[hound_core] mission_manager: mode={params['mode']} "
        f"wps={params['gps_waypoints_topic']} → {goal_topic} "
        f"file={params['mission_file'] or '-'} "
        f"wp_radius={params['wp_radius']:.2f}m "
        f"(nav wp_radius={float(nav.get('wp_radius', 2.0)):.2f}m)"
    )
    return Node(
        package="hound_nav",
        executable="mission_manager",
        name="mission_manager",
        output="screen",
        parameters=[params],
    )


def build_nav_node(nav: dict):
    """Backward-compatible alias — nav is the 3-node Dora graph."""
    acts = build_nav_dora_actions(nav)
    return acts[0] if acts else None


def build_viz_node(viz: dict) -> Node:
    """Viser whole-stack browser viz (subscribe-only)."""
    params = {
        "host": str(viz.get("host", "0.0.0.0")),
        "port": int(viz.get("port", 8080)),
        "global_frame": str(viz.get("global_frame", "odom")),
        "base_frame": str(viz.get("base_frame", "base_link")),
        "local_map_topic": str(
            viz.get("local_map_topic", "/hound_mapping/local_map")
        ),
        "odom_topic": str(
            viz.get("odom_topic", "/visual_slam/tracking/odometry")
        ),
        "lidar_topic": str(viz.get("lidar_topic", "/unilidar/cloud")),
        "camera_topic": str(viz.get("camera_topic", "/camera/color/image_raw")),
        "path_topic": str(viz.get("path_topic", "/mission/path")),
        "mesh_pose_topic": str(
            viz.get("mesh_pose_topic", "/localization/mesh_pose")
        ),
        "use_local_map": bool(viz.get("use_local_map", True)),
        "use_odom": bool(viz.get("use_odom", True)),
        "use_lidar": bool(viz.get("use_lidar", True)),
        "use_camera": bool(viz.get("use_camera", True)),
        "use_path": bool(viz.get("use_path", True)),
        "use_mesh_pose": bool(viz.get("use_mesh_pose", True)),
        "lidar_max_points": int(viz.get("lidar_max_points", 20000)),
        "lidar_min_period_s": float(viz.get("lidar_min_period_s", 0.2)),
        "camera_min_period_s": float(viz.get("camera_min_period_s", 0.2)),
        "map_min_period_s": float(viz.get("map_min_period_s", 1.0)),
        "map_mesh_stride": int(viz.get("map_mesh_stride", 2)),
        "map_z_exaggeration": float(viz.get("map_z_exaggeration", 1.0)),
    }
    print(
        f"[hound_core] viz ENABLED: Viser http://<host>:{params['port']}/ "
        f"map={params['local_map_topic']}"
    )
    return Node(
        package="hound_viz",
        executable="viz_node",
        name="hound_viz",
        output="screen",
        parameters=[params],
    )


def build_ekf_node(ekf: dict) -> Node:
    preset = str(ekf.get("preset", "realsense_vslam"))
    params_file = os.path.join(
        get_package_share_directory("inertial_nav_ros2"),
        "config",
        f"ekf_{preset}.yaml",
    )
    if not os.path.exists(params_file):
        raise RuntimeError(f"EKF preset not found: {params_file}")
    print(f"[hound_core] ekf ENABLED: preset={preset} params={params_file}")
    return Node(
        package="inertial_nav_ros2",
        executable="ekf_ins_node",
        name="nav_filter_ekf",
        output="screen",
        parameters=[params_file],
    )


def apply_hal_camera_defaults(hal: dict, cam: dict) -> dict:
    """Return HAL params with stereo_composite camera monitor topics/frames."""
    params = flatten_params({k: v for k, v in hal.items() if k != "enabled"})
    camera_name = str(cam.get("camera_name", "camera"))
    params.setdefault("camera.depth_frame", f"{camera_name}_link")
    params.setdefault(
        "camera.depth_optical_frame",
        f"{camera_name}_color_optical_frame",
    )
    params.setdefault(
        "camera.monitor_topic",
        f"/{camera_name}/color/image_raw",
    )
    params.setdefault("camera.expected_fps", float(cam.get("fps", 15.0)))

    fcu_cfg = hal.get("fcu") or hal.get("mavros") or {}
    params.setdefault(
        "fcu.monitor_enabled",
        bool(fcu_cfg.get("monitor_enabled", True)),
    )
    return params


def build_lidar_mesh_composite_node(lidar: dict) -> Node:
    """In-process lidar SDK + static TF + optional deskew (composite_sensing)."""
    comp = dict(lidar.get("composite") or {})
    deskew = dict(comp.get("deskew") or lidar.get("deskew") or {})
    xyz = lidar.get("xyz") or [0.0, 0.0, 0.1]
    rpy = lidar.get("rpy") or [180.0, -15.0, 0.0]
    cloud_frame = str(lidar.get("cloud_frame", "unilidar_lidar"))
    # Nested ROS params: deskew.enable / deskew.motion_frame / ...
    deskew_enable = bool(deskew.get("enabled", deskew.get("enable", True)))
    motion_frame = str(
        deskew.get(
            "motion_frame",
            deskew.get("target_frame", "odom"),  # legacy alias
        )
    )
    if motion_frame == cloud_frame:
        print(
            f"[hound_core] WARN: deskew.motion_frame={motion_frame!r} equals "
            "cloud_frame — deskew will no-op; use odom"
        )
        motion_frame = "odom"
    params = {
        "lidar_backend": str(lidar.get("backend", "unitree")),
        "port": str(lidar.get("port", "/dev/ttyUSB0")),
        "lidar_ip": str(lidar.get("lidar_ip", "")),
        "local_ip": str(lidar.get("local_ip", "")),
        "lidar_port": int(lidar.get("lidar_port", 0) or 0),
        "local_port": int(lidar.get("local_port", 0) or 0),
        "config_path": str(lidar.get("config_path", "") or ""),
        "frame_time_ms": int(lidar.get("frame_time_ms", 100)),
        "lidar_frame": cloud_frame,
        "base_frame": str(comp.get("base_frame", "base_link")),
        "parent_frame": str(
            comp.get("base_frame", lidar.get("parent_frame", "base_link"))
        ),
        "xyz.x": float(xyz[0]),
        "xyz.y": float(xyz[1]),
        "xyz.z": float(xyz[2]),
        "rpy.roll": float(rpy[0]),
        "rpy.pitch": float(rpy[1]),
        "rpy.yaw": float(rpy[2]),
        "range_min": float(lidar.get("range_min", 0.4)),
        "range_max": float(lidar.get("range_max", 50.0)),
        "cloud_scan_num": int(lidar.get("cloud_scan_num", 18)),
        "publish_cloud": bool(comp.get("publish_cloud", True)),
        "cloud_topic": str(lidar.get("cloud_topic", "/unilidar/cloud")),
        "publish_raw_cloud": bool(
            deskew.get("publish_raw_cloud", comp.get("publish_raw_cloud", False))
        ),
        "raw_cloud_topic": str(
            deskew.get("raw_cloud_topic", comp.get("raw_cloud_topic", "/livox/cloud_raw"))
        ),
        "core_temp_topic": str(lidar.get("core_temp_topic", "/livox/core_temp")),
        "environment_temp_topic": str(
            lidar.get("environment_temp_topic", "")
        ),
        "temp_query_period_s": float(lidar.get("temp_query_period_s", 2.0)),
        "core_temp_warn_c": float(lidar.get("core_temp_warn_c", 55.0)),
        "cloud_stale_warn_s": float(lidar.get("cloud_stale_warn_s", 5.0)),
        "status_log_period_s": float(lidar.get("status_log_period_s", 60.0)),
        "enable_imu": bool(lidar.get("enable_imu", False)),
        "imu_frame": str(lidar.get("imu_frame", "livox_imu")),
        "imu_topic": str(lidar.get("imu_topic", "/livox/imu")),
        "imu_xyz.x": float((lidar.get("imu_xyz") or [0.011, 0.02329, -0.04412])[0]),
        "imu_xyz.y": float((lidar.get("imu_xyz") or [0.011, 0.02329, -0.04412])[1]),
        "imu_xyz.z": float((lidar.get("imu_xyz") or [0.011, 0.02329, -0.04412])[2]),
        "imu_rpy.roll": float((lidar.get("imu_rpy") or [0.0, 0.0, 0.0])[0]),
        "imu_rpy.pitch": float((lidar.get("imu_rpy") or [0.0, 0.0, 0.0])[1]),
        "imu_rpy.yaw": float((lidar.get("imu_rpy") or [0.0, 0.0, 0.0])[2]),
        "deskew.enable": deskew_enable,
        "deskew.motion_frame": motion_frame,
        "deskew.odom_topic": str(deskew.get("odom_topic", "/ekf/odometry")),
        "deskew.pose_buffer_s": float(deskew.get("pose_buffer_s", 1.0)),
        "deskew.reference": str(
            deskew.get("reference", deskew.get("deskew_reference", "end"))
        ),
        "deskew.warn_ms": float(deskew.get("warn_ms", 40.0)),
        "deskew.wire_latency_ms": float(deskew.get("wire_latency_ms", 20.0)),
    }
    print(
        f"[hound_core] lidar_mesh_composite ENABLED: backend={params['lidar_backend']} "
        f"lidar_ip={params['lidar_ip'] or '(n/a)'} "
        f"cloud={params['cloud_topic']} imu={'on -> ' + params['imu_topic'] if params['enable_imu'] else 'off'} "
        f"deskew={'on' if deskew_enable else 'off'} "
        f"odom={params['deskew.odom_topic']} motion={motion_frame}"
    )
    return Node(
        package="composite_sensing",
        executable="lidar_mesh_composite_node",
        name="lidar_mesh_composite",
        output="screen",
        parameters=[params],
    )


def _sidecar_from_layercake(cake_path: str) -> str:
    from pathlib import Path

    p = Path(str(cake_path or "").strip() or "/root/colcon_ws/maps/hound_tsdf.layercake")
    return str(p.with_name(p.stem + ".map_odom.yaml"))


def build_aruco_registration_nodes(
    cfg: dict, nvblox: dict = None, ssot_file: str = ""
) -> list:
    """ArUco detector (record) + held map←odom static TF.

    ``source=aruco``: lock from detections (bag records /tf_static).
    ``source=file``: republish sidecar YAML only (no detector; bag already has TF).
    """
    nvblox = nvblox or {}
    camera = str(cfg.get("camera_name", "camera_front"))
    pose_topic = str(cfg.get("pose_topic", "/aruco_registration/marker_pose"))
    source = str(cfg.get("source", "aruco")).strip().lower()
    cake = str(
        nvblox.get("layer_cake_path")
        or "/root/colcon_ws/maps/hound_tsdf.layercake"
    )
    tf_file = str(cfg.get("tf_file") or "").strip() or _sidecar_from_layercake(cake)
    params_det = {
        "image_topic": str(cfg.get("image_topic", f"/{camera}/color/image_raw")),
        "camera_info_topic": str(
            cfg.get("camera_info_topic", f"/{camera}/color/camera_info")
        ),
        "pose_topic": pose_topic,
        "overlay_topic": str(cfg.get("overlay_topic", "/aruco_registration/overlay")),
        "publish_overlay": bool(cfg.get("publish_overlay", False)),
        "publish_detect_tf": bool(cfg.get("publish_detect_tf", False)),
        "detected_frame": str(cfg.get("detected_frame", "aruco_detected")),
        "dictionary": str(cfg.get("dictionary", "DICT_4X4_50")),
        "marker_id": int(cfg.get("marker_id", 0)),
        "marker_size_m": float(cfg.get("marker_size_m", 0.16)),
        "min_side_px": float(cfg.get("min_side_px", 12.0)),
        "corner_refine": str(cfg.get("corner_refine", "apriltag")),
        "corner_refine_win_size": int(cfg.get("corner_refine_win_size", 5)),
        "corner_refine_max_iter": int(cfg.get("corner_refine_max_iter", 30)),
        "corner_refine_min_accuracy": float(
            cfg.get("corner_refine_min_accuracy", 0.1)
        ),
        "dense_refine": str(cfg.get("dense_refine", "off")),
        "dense_refine_optimize": str(cfg.get("dense_refine_optimize", "both")),
        "dense_refine_draw": bool(cfg.get("dense_refine_draw", True)),
        "trigger_topic": str(
            cfg.get("trigger_topic", "/aruco_registration/trigger")
        ),
        "hunting_topic": str(
            cfg.get("hunting_topic", "/aruco_registration/hunting")
        ),
        "trigger_timeout_s": float(cfg.get("trigger_timeout_s", 8.0)),
        "ssot_file": ssot_file,
    }
    params_reg = {
        "source": source,
        "tf_file": tf_file,
        "pose_topic": pose_topic,
        "map_odom_pose_topic": str(
            cfg.get("map_odom_pose_topic", "/aruco_registration/map_odom")
        ),
        "map_frame": str(cfg.get("map_frame", "map")),
        "odom_frame": str(cfg.get("odom_frame", "odom")),
        "marker_frame": str(cfg.get("marker_frame", "aruco_marker")),
        "marker_xyz": [float(v) for v in (cfg.get("marker_xyz") or [0.0, 0.0, 0.0])],
        "marker_rpy": [float(v) for v in (cfg.get("marker_rpy") or [0.0, 0.0, 0.0])],
        "tf_publish_hz": float(cfg.get("tf_publish_hz", 10.0)),
        "tf_timeout_s": float(cfg.get("tf_timeout_s", 0.15)),
        "ema_alpha": float(cfg.get("ema_alpha", 0.25)),
        "trigger_topic": str(
            cfg.get("trigger_topic", "/aruco_registration/trigger")
        ),
        "hunting_topic": str(
            cfg.get("hunting_topic", "/aruco_registration/hunting")
        ),
        "tf_aligned_topic": str(
            cfg.get("tf_aligned_topic", "/aruco_registration/tf_aligned")
        ),
        "lock_once": bool(cfg.get("lock_once", False)),
        "ssot_file": ssot_file,
    }
    print(
        f"[hound_core] aruco_registration ENABLED: source={source} "
        f"tf_file={tf_file} map={params_reg['map_frame']}←{params_reg['odom_frame']}"
        + (
            f" image={params_det['image_topic']} id={params_det['marker_id']}"
            if source != "file"
            else ""
        )
    )
    nodes = [
        Node(
            package="aruco_registration",
            executable="map_odom_from_aruco",
            name="map_odom_from_aruco",
            output="screen",
            parameters=[params_reg],
        ),
    ]
    if source != "file":
        nodes.insert(
            0,
            Node(
                package="aruco_registration",
                executable="aruco_detector",
                name="aruco_detector",
                output="screen",
                parameters=[params_det],
            ),
        )
    return nodes


def _mesh_pf_init_bb(mesh_pf: dict) -> dict:
    """init_bb from SSoT override, else sidecar next to map_file (*.yaml)."""
    override = mesh_pf.get("init_bb")
    if isinstance(override, dict) and override:
        return dict(override)
    path = str(mesh_pf.get("init_bb_file") or "").strip()
    if not path:
        map_file = Path(str(mesh_pf.get("map_file") or "").strip())
        if map_file.suffix:
            path = str(map_file.with_suffix(".yaml"))
    if path and Path(path).is_file():
        with open(path, encoding="utf-8") as handle:
            doc = yaml.safe_load(handle) or {}
        bb = doc.get("init_bb") or doc.get("bbox") or {}
        if isinstance(bb, dict) and bb:
            print(f"[hound_core] mesh_pf init_bb from {path}")
            return dict(bb)
    return {}


def _mesh_pf_rpy_range_rad(mesh_pf: dict, key: str, default_deg: list) -> tuple:
    """SSoT init_roll/pitch/yaw are degrees; ROS params are radians."""
    raw = mesh_pf.get(key, default_deg)
    if isinstance(raw, (list, tuple)) and len(raw) >= 2:
        lo, hi = float(raw[0]), float(raw[1])
    else:
        lo, hi = float(default_deg[0]), float(default_deg[1])
    return math.radians(lo), math.radians(hi)


def build_mesh_pf_node(
    mesh_pf: dict, lidar: dict = None, *, prefix: str = ""
) -> Node:
    """Standalone constant-twist mesh particle filter (Vulkan RT / Embree).

    ``prefix`` namespaces the node and the pose pub (cloud stays on SSoT name).
    """
    lidar = lidar or {}
    xyz = mesh_pf.get("xyz") or lidar.get("xyz") or [0.0, 0.0, 0.1]
    rpy = mesh_pf.get("rpy") or lidar.get("rpy") or [180.0, -15.0, 0.0]
    bb = _mesh_pf_init_bb(mesh_pf)
    roll_rng = _mesh_pf_rpy_range_rad(mesh_pf, "init_roll", [-45.0, 45.0])
    pitch_rng = _mesh_pf_rpy_range_rad(mesh_pf, "init_pitch", [-45.0, 45.0])
    yaw_rng = _mesh_pf_rpy_range_rad(mesh_pf, "init_yaw", [-180.0, 180.0])
    params = {
        "cloud_topic": str(mesh_pf.get("cloud_topic", lidar.get("cloud_topic", "/livox/cloud"))),
        "pose_topic": str(mesh_pf.get("pose_topic", "/localization/mesh_pose")),
        "map_file": str(mesh_pf.get("map_file", "")),
        "map_frame": str(mesh_pf.get("map_frame", "map")),
        "odom_frame": str(mesh_pf.get("odom_frame", "odom")),
        "base_frame": str(mesh_pf.get("base_frame", "base_link")),
        "publish_tf": bool(mesh_pf.get("publish_tf", True)),
        "init_from_tf": bool(mesh_pf.get("init_from_tf", False)),
        "wait_for_aruco_hunt": bool(mesh_pf.get("wait_for_aruco_hunt", False)),
        "trigger_topic": str(
            mesh_pf.get("trigger_topic", "/aruco_registration/trigger")
        ),
        "hunting_topic": str(
            mesh_pf.get("hunting_topic", "/aruco_registration/hunting")
        ),
        "map_odom_pose_topic": str(
            mesh_pf.get("map_odom_pose_topic", "/aruco_registration/map_odom")
        ),
        "init_tf_parent": str(mesh_pf.get("init_tf_parent", "map")),
        "init_tf_child": str(mesh_pf.get("init_tf_child", mesh_pf.get("odom_frame", "odom"))),
        "init_tf_trans_std_m": float(mesh_pf.get("init_tf_trans_std_m", 0.2)),
        "init_tf_rot_std_deg": float(mesh_pf.get("init_tf_rot_std_deg", 3.0)),
        "init_tf_timeout_s": float(mesh_pf.get("init_tf_timeout_s", 10.0)),
        "tracking_use_odom_tf": bool(mesh_pf.get("tracking_use_odom_tf", True)),
        "tracking_motion": str(mesh_pf.get("tracking_motion", "")),
        "tracking_backend": str(mesh_pf.get("tracking_backend", "micp")),
        "micp_iterations": int(mesh_pf.get("micp_iterations", 5)),
        "micp_samples": int(mesh_pf.get("micp_samples", 1024)),
        "micp_max_dist_m": float(mesh_pf.get("micp_max_dist_m", 0.5)),
        "micp_adaptive_max_dist_min_m": float(
            mesh_pf.get("micp_adaptive_max_dist_min_m", 0.05)
        ),
        "debug_odom_drift": bool(mesh_pf.get("debug_odom_drift", False)),
        "debug_odom_drift_trans_std_m": float(
            mesh_pf.get("debug_odom_drift_trans_std_m", 0.005)
        ),
        "debug_odom_drift_z_std_m": float(
            mesh_pf.get("debug_odom_drift_z_std_m", 0.001)
        ),
        "debug_odom_drift_rot_std_deg": float(
            mesh_pf.get("debug_odom_drift_rot_std_deg", 0.05)
        ),
        "still_trans_noise_m": float(mesh_pf.get("still_trans_noise_m", 0.05)),
        "still_rot_noise_deg": float(mesh_pf.get("still_rot_noise_deg", 3.0)),
        "still_rp_noise_deg": float(
            mesh_pf.get(
                "still_rp_noise_deg", mesh_pf.get("still_rot_noise_deg", 3.0)
            )
        ),
        "still_yaw_noise_deg": float(
            mesh_pf.get(
                "still_yaw_noise_deg", mesh_pf.get("still_rot_noise_deg", 3.0)
            )
        ),
        "dist_noise_gain": float(mesh_pf.get("dist_noise_gain", 0.1)),
        "rot_noise_gain": float(mesh_pf.get("rot_noise_gain", 0.2)),
        "rot_rp_noise_gain": float(
            mesh_pf.get("rot_rp_noise_gain", mesh_pf.get("rot_noise_gain", 0.2))
        ),
        "rot_yaw_noise_gain": float(
            mesh_pf.get("rot_yaw_noise_gain", mesh_pf.get("rot_noise_gain", 0.2))
        ),
        "tracking_still_trans_noise_m": float(mesh_pf.get("tracking_still_trans_noise_m", 0.01)),
        "tracking_still_rot_noise_deg": float(mesh_pf.get("tracking_still_rot_noise_deg", 0.5)),
        "tracking_still_rp_noise_deg": float(
            mesh_pf.get(
                "tracking_still_rp_noise_deg",
                mesh_pf.get("tracking_still_rot_noise_deg", 0.5),
            )
        ),
        "tracking_still_yaw_noise_deg": float(
            mesh_pf.get(
                "tracking_still_yaw_noise_deg",
                mesh_pf.get("tracking_still_rot_noise_deg", 0.5),
            )
        ),
        "tracking_dist_noise_gain": float(mesh_pf.get("tracking_dist_noise_gain", 0.02)),
        "tracking_rot_noise_gain": float(mesh_pf.get("tracking_rot_noise_gain", 0.05)),
        "tracking_rot_rp_noise_gain": float(
            mesh_pf.get(
                "tracking_rot_rp_noise_gain",
                mesh_pf.get("tracking_rot_noise_gain", 0.05),
            )
        ),
        "tracking_rot_yaw_noise_gain": float(
            mesh_pf.get(
                "tracking_rot_yaw_noise_gain",
                mesh_pf.get("tracking_rot_noise_gain", 0.05),
            )
        ),
        "xyz.x": float(xyz[0]),
        "xyz.y": float(xyz[1]),
        "xyz.z": float(xyz[2]),
        "rpy.roll": float(rpy[0]),
        "rpy.pitch": float(rpy[1]),
        "rpy.yaw": float(rpy[2]),
        "localize_hz": float(mesh_pf.get("localize_hz", 10.0)),
        "num_particles": int(mesh_pf.get("num_particles", 100000)),
        "tracking_particles": int(mesh_pf.get("tracking_particles", 10000)),
        "beam_samples": int(mesh_pf.get("beam_samples", 64)),
        "global_init_on_start": bool(mesh_pf.get("global_init_on_start", True)),
        "raycast_backend": str(mesh_pf.get("raycast_backend", "auto")),
        "init_bb.xmin": float(bb.get("xmin", -20.0)),
        "init_bb.ymin": float(bb.get("ymin", -20.0)),
        "init_bb.zmin": float(bb.get("zmin", 0.0)),
        "init_bb.xmax": float(bb.get("xmax", 20.0)),
        "init_bb.ymax": float(bb.get("ymax", 20.0)),
        "init_bb.zmax": float(bb.get("zmax", 2.0)),
        "init_roll.min": roll_rng[0],
        "init_roll.max": roll_rng[1],
        "init_pitch.min": pitch_rng[0],
        "init_pitch.max": pitch_rng[1],
        "init_yaw.min": yaw_rng[0],
        "init_yaw.max": yaw_rng[1],
    }
    extra: dict = {}
    prefix = str(prefix or "").strip().strip("/")
    if prefix:
        extra["namespace"] = prefix
        pose = params["pose_topic"]
        if not pose.startswith("/"):
            pose = "/" + pose
        params["pose_topic"] = f"/{prefix}{pose}"
        params["use_sim_time"] = True
    print(
        f"[hound_core] mesh_pf ENABLED: cloud={params['cloud_topic']} "
        f"map={params['map_file'] or '(missing)'} pose={params['pose_topic']} "
        f"particles={params['num_particles']}"
        + (
            f" tracking={params['tracking_particles']}"
            if int(params.get("tracking_particles", 0) or 0)
            else ""
        )
        + (
            f" seed={params['init_tf_parent']}←{params['init_tf_child']}"
            if params.get("init_from_tf")
            else ""
        )
        + (f" ns=/{prefix}" if prefix else "")
    )
    return Node(
        package="composite_sensing",
        executable="mesh_pf_node",
        name="mesh_pf",
        output="screen",
        parameters=[params],
        **extra,
    )


def build_tts_node(tts: dict) -> Node:
    events = tts.get("events") or []
    events_yaml = yaml.safe_dump(events, default_flow_style=False) if events else ""
    params = {
        "speak_topic": str(tts.get("speak_topic", "/hound/speak")),
        "test_service": str(tts.get("test_service", "/hound/tts/test")),
        "device": str(tts.get("device", "")),
        "engine": str(tts.get("engine", "piper")),
        "voice": str(tts.get("voice", "jarvis")),
        "rate_wpm": int(tts.get("rate_wpm", 175)),
        "amplitude": int(tts.get("amplitude", 140)),
        "length_scale": float(tts.get("length_scale", 0.0)),
        "piper_dir": str(
            tts.get("piper_dir", "/root/colcon_ws/src/hound_core/share/piper")
        ),
        "piper_bin": str(tts.get("piper_bin", "")),
        "startup_phrase": str(tts.get("startup_phrase", "Hound audio ready")),
        "events_yaml": events_yaml,
        "max_queue": int(tts.get("max_queue", 16)),
    }
    device_log = params["device"] or "auto USB-Audio"
    print(
        f"[hound_core] tts ENABLED: device={device_log} "
        f"engine={params['engine']} voice={params['voice']} "
        f"speak={params['speak_topic']} events={len(events)}"
    )
    return Node(
        package="hound_core",
        executable="tts_node",
        name="tts",
        output="screen",
        parameters=[params],
    )


def build_bag_recorder_node(bag: dict) -> Node:
    record_nav_only = bool(bag.get("record_nav_only", False))
    record_nav_topics_file = str(
        bag.get(
            "record_nav_topics_file",
            "/root/colcon_ws/src/hound_core/config/rosbag_record_nav_topics.txt",
        )
    )
    params = {
        "bagdir": str(bag.get("bagdir", "/root/colcon_ws/bags/")),
        "bagdir_nav": str(bag.get("bagdir_nav", "/root/colcon_ws/bags_nav/")),
        "ssot_path": str(bag.get("ssot_path", find_ssot())),
        "record_all_topics": bool(bag.get("record_all_topics", True)),
        "record_nav_only": record_nav_only,
        "record_nav_topics_file": record_nav_topics_file,
        "record_topics_file": str(
            bag.get(
                "record_topics_file",
                "/root/colcon_ws/src/hound_core/config/rosbag_record_topics.txt",
            )
        ),
        "record_split_duration_min": int(bag.get("record_split_duration_min", 5)),
        "record_topic": str(bag.get("record_topic", "/hal/record")),
        "recording_status_topic": str(
            bag.get("recording_status_topic", "/hal/recording")
        ),
        "notification_topic": str(
            bag.get("notification_topic", "/hound_fcu_control/play_tune")
        ),
    }
    if record_nav_only:
        mode = f"nav I/O ({record_nav_topics_file}) → {params['bagdir_nav']}{{bidirectional|unidirectional}}/"
        bagdir_log = params["bagdir_nav"]
    elif params["record_all_topics"]:
        mode = "all (-a)"
        bagdir_log = params["bagdir"]
    else:
        mode = "topics file"
        bagdir_log = params["bagdir"]
    print(
        f"[hound_core] bag_recorder ENABLED: trigger={params['record_topic']} "
        f"bagdir={bagdir_log} mode={mode}"
    )
    return Node(
        package="hound_core",
        executable="bag_recorder",
        name="bag_recorder",
        output="screen",
        parameters=[params],
    )


def build_unitree_lidar_actions(lidar: dict) -> list:
    """Unitree UniLidar serial driver (+ optional static TF / deskewer)."""
    port = str(lidar.get("port", "/dev/ttyUSB0"))
    cloud_frame = str(lidar.get("cloud_frame", "unilidar_lidar"))
    cloud_topic = str(lidar.get("cloud_topic", "unilidar/cloud"))
    imu_frame = str(lidar.get("imu_frame", "unilidar_imu"))
    imu_topic = str(lidar.get("imu_topic", "unilidar/imu"))

    params = {
        "port": port,
        "rotate_yaw_bias": float(lidar.get("rotate_yaw_bias", 0.0)),
        "range_scale": float(lidar.get("range_scale", 0.001)),
        "range_bias": float(lidar.get("range_bias", 0.0)),
        "range_max": float(lidar.get("range_max", 50.0)),
        "range_min": float(lidar.get("range_min", 0.0)),
        "cloud_frame": cloud_frame,
        "cloud_topic": cloud_topic,
        "cloud_scan_num": int(lidar.get("cloud_scan_num", 18)),
        "organize_cloud": bool(lidar.get("organize_cloud", True)),
        # Prefer explicit lidar_* ; fall back to legacy points_per_ring naming.
        "lidar_width": int(
            lidar.get("lidar_width", lidar.get("points_per_ring", 360))
        ),
        "lidar_height": int(lidar.get("lidar_height", 90)),
        "lidar_vertical_fov_rad": float(
            lidar.get("lidar_vertical_fov_rad", 2.094395)
        ),
        "imu_frame": imu_frame,
        "imu_topic": imu_topic,
        "enable_imu": bool(lidar.get("enable_imu", True)),
    }
    enable_imu = bool(params["enable_imu"])
    print(
        f"[hound_core] lidar ENABLED (unitree): port={port} "
        f"cloud={cloud_topic} ({cloud_frame}) "
        f"organize={params['organize_cloud']} "
        f"{params['lidar_width']}x{params['lidar_height']} "
        f"vfov={params['lidar_vertical_fov_rad']:.3f} "
        f"imu={'on -> ' + imu_topic if enable_imu else 'off'}"
    )
    actions = [
        Node(
            package="unitree_lidar_ros2",
            executable="unitree_lidar_ros2_node",
            name="unitree_lidar_ros2_node",
            output="screen",
            parameters=[params],
            respawn=bool(lidar.get("respawn", True)),
            respawn_delay=float(lidar.get("respawn_delay_s", 2.0)),
        )
    ]

    if bool(lidar.get("publish_static_tf", True)):
        parent = str(lidar.get("parent_frame", "camera_link"))
        xyz = lidar.get("xyz") or [0.0, 0.0, 0.0]
        # SSoT rpy / imu_rpy are degrees; static_transform_publisher wants radians.
        rpy_deg = lidar.get("rpy") or [0.0, 0.0, 0.0]
        rpy = [math.radians(float(v)) for v in rpy_deg]
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="unilidar_static_tf",
                output="screen",
                arguments=[
                    "--x", str(float(xyz[0])),
                    "--y", str(float(xyz[1])),
                    "--z", str(float(xyz[2])),
                    "--roll", str(rpy[0]),
                    "--pitch", str(rpy[1]),
                    "--yaw", str(rpy[2]),
                    "--frame-id", parent,
                    "--child-frame-id", cloud_frame,
                ],
            )
        )
        # IMU frame relative to lidar (only if IMU is enabled).
        imu_xyz = lidar.get("imu_xyz") or [0.0, 0.0, 0.0]
        imu_rpy_deg = lidar.get("imu_rpy") or [0.0, 0.0, 0.0]
        imu_rpy = [math.radians(float(v)) for v in imu_rpy_deg]
        if enable_imu and imu_frame != cloud_frame:
            actions.append(
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name="unilidar_imu_static_tf",
                    output="screen",
                    arguments=[
                        "--x", str(float(imu_xyz[0])),
                        "--y", str(float(imu_xyz[1])),
                        "--z", str(float(imu_xyz[2])),
                        "--roll", str(imu_rpy[0]),
                        "--pitch", str(imu_rpy[1]),
                        "--yaw", str(imu_rpy[2]),
                        "--frame-id", cloud_frame,
                        "--child-frame-id", imu_frame,
                    ],
                )
            )
        print(
            f"[hound_core] lidar static TF: {parent} → {cloud_frame} "
            f"(xyz={list(xyz)} rpy_deg={list(rpy_deg)})"
        )

    deskew = lidar.get("deskewer") or {}
    if bool(deskew.get("enabled", False)):
        deskew_params = {
            "input_topic": str(deskew.get("input_topic", f"/{cloud_topic.lstrip('/')}")),
            "output_topic": str(deskew.get("output_topic", "/unilidar/cloud_deskewed")),
            "target_frame": str(deskew.get("target_frame", cloud_frame)),
            "timestamp_field": str(deskew.get("timestamp_field", "time")),
            "timestamp_unit": str(deskew.get("timestamp_unit", "seconds")),
            "deskew_reference": str(deskew.get("deskew_reference", "end")),
            "tf_buffer_duration": float(deskew.get("tf_buffer_duration", 10.0)),
            "tf_lookup_timeout": float(deskew.get("tf_lookup_timeout", 0.0)),
        }
        # Normalize topics to absolute paths for the deskewer node.
        if not deskew_params["input_topic"].startswith("/"):
            deskew_params["input_topic"] = "/" + deskew_params["input_topic"]
        print(
            f"[hound_core] lidar deskewer: {deskew_params['input_topic']} → "
            f"{deskew_params['output_topic']}"
        )
        actions.append(
            Node(
                package="pointcloud_deskewer",
                executable="deskewer",
                name="unilidar_deskewer",
                output="screen",
                parameters=[deskew_params],
            )
        )

    return actions


def build_hal_monitor_node(hal: dict, cam: dict) -> Node:
    params = apply_hal_camera_defaults(hal, cam)
    print(
        f"[hound_core] hal_monitor ENABLED: bagdir={hal.get('bagdir')} "
        f"camera_topic={params.get('camera.monitor_topic')}"
    )
    return Node(
        package="hound_core",
        executable="hal_monitor_node",
        name="HAL_9000",
        output="screen",
        parameters=[params],
    )

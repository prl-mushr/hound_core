"""scripts/hound_dora: what the SSoT becomes, what a replay must not touch, the operator's commands. Needs the ROS environment."""
import copy
import importlib.util
from importlib.machinery import SourceFileLoader
from pathlib import Path

import pytest
import yaml

CORE = Path(__file__).resolve().parent.parent
loader = SourceFileLoader("hound_dora", str(CORE / "scripts" / "hound_dora"))
hd = importlib.util.module_from_spec(importlib.util.spec_from_loader("hound_dora", loader))
loader.exec_module(hd)
SSOT = yaml.safe_load((CORE / "config" / "SSoT.yaml").read_text())
PARTS = ("stereo_composite", "lidar", "fcu_control", "mesh_pf", "nvblox", "nav", "yoloe")


def ssot(*enabled):
    s = copy.deepcopy(SSOT)
    for k in PARTS:
        s[k]["enabled"] = k in enabled
    return s


def test_everything_on():
    s = ssot(*PARTS)
    s["fcu_control"]["ntrip"]["enabled"] = True
    s["mesh_pf"].update(wait_for_aruco_hunt=True, init_from_tf=True, global_init_on_start=False)
    cfg = hd.config(s, "/map")
    n = cfg["nodes"]
    assert [k for k in n if n[k]["kind"] == "camera"] == ["camera_front", "camera_left", "camera_right"]
    assert cfg["mounts"]["camera_front_link"]["parent"] == "base_link"
    assert cfg["mounts"]["camera_left_link"]["parent"] == "camera_front_link"
    pf = n["mesh_pf"]["params"]
    assert pf["global_init_on_start"] and not pf["wait_for_aruco_hunt"] and not pf["init_from_tf"]
    assert n["mapping"]["params"]["use_mask_maps"] and n["mapping"]["params"]["dyn.enabled"]
    assert not n["mapping"]["params"]["use_lidar_motion_compensation"]
    assert len(n["yoloe"]["params"]["prompts"]) == 64 and n["yoloe"]["params"]["prompts"][37] == "person"
    assert n["fcu"]["params"]["vesc_enabled"] and n["fcu"]["params"]["lio_odom_topic"]
    hd.play_only(cfg, "/rec")
    fcu = n["fcu"]["params"]
    assert not fcu["vesc_enabled"] and not fcu["ntrip_enabled"] and not fcu["gcs_url"]
    assert n["lidar"]["params"]["fast_lio.map_dir"] == ""


def test_parts_that_are_off_stay_off():
    n = hd.config(ssot("stereo_composite", "fcu_control", "nvblox"), "/map")["nodes"]
    assert set(n) == {"camera_front", "camera_left", "camera_right", "fcu", "mapping", "commands"}
    assert not n["mapping"]["params"].get("use_mask_maps")
    assert n["fcu"]["params"]["ll.lidar_timeout_s"] == 0.0  # or the car never drives without a lidar


def test_mapper_gets_settings_the_old_launch_does_not_know():
    s = ssot("stereo_composite", "fcu_control", "nvblox")
    s["nvblox"].update(prior_columns_path="/no/columns", prior_sigma_z_m=0.2, dyn={"max_coast_s": 2.0})
    cfg = hd.config(s, "/map")
    params = cfg["nodes"]["mapping"]["params"]
    assert params["prior_columns_path"] == "/no/columns" and params["prior_sigma_z_m"] == 0.2 and params["dyn.max_coast_s"] == 2.0
    assert "nvblox.prior_columns_path: /no/columns" in "\n".join(hd.problems(s, cfg))


def test_problems_are_named():
    s = ssot("stereo_composite", "nav", "yoloe")
    s["stereo_composite"]["cameras"].pop("camera_left")
    s["nav"]["mission_manager"]["mission_file"] = "/nowhere.yaml"
    text = "\n".join(hd.problems(s, hd.config(s, "/map") | {"play": {"path": "/no/rec"}}))
    for part in ("nav needs", "3 cameras", "/nowhere.yaml", "/no/rec"):
        assert part in text


def test_commands():
    assert hd.message(["goal", "-1.5", "2", "map"]) == [(0, "goal", "goal", {"action": "goal", "pose": [-1.5, 2.0], "frame": "map"})]
    assert [m[1] for m in hd.message(["experiment_start"])] == ["ekf_reset", "map_clear", "global_localization"]
    for bad in (["goal", "1"], ["goal", "nan", "1"], ["goal", "a", "b"], ["fly"], ["cancel", "now"], ["tune"]):
        with pytest.raises(ValueError):
            hd.message(bad)


def test_health_names_silent_nodes_and_lists_times():
    s = {"message": "ok", "values": [{"key": "time loop 1", "value": "p50 48.100 p95 70.250 n 600"}]}
    text = "\n".join(hd.health_lines({"mapping": s | {"time": 100.0}, "lidar": s | {"time": 90.0, "values": []}}, 101.0))
    assert "SILENT for 11 s" in text and text.count("SILENT") == 1
    assert "loop 1" in text and "48.10" in text and "70.25" in text


def test_missing_cameras_are_named():
    cfg = hd.config(ssot("stereo_composite"), "/map")
    serials = [str(c["serial_number"]) for c in SSOT["stereo_composite"]["cameras"].values()]
    assert hd.missing_cameras(cfg, "Intel RealSense D455  " + "  5.17\n".join(serials)) == []
    assert hd.missing_cameras(cfg, serials[0]) == [f"camera_left (serial {serials[1]})", f"camera_right (serial {serials[2]})"]

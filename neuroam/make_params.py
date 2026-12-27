#!/usr/bin/env python3
"""Per-robot NeuROAM parameters for SB-SLAM, Kimera-Multi, D2SLAM and Swarm-SLAM.

None of the systems ships a NeuROAM configuration. Each gets its GRACO ground configuration (also a
pair of ~23 cm stereo cameras with a separate IMU, on ground robots) with NeuROAM's calibration, which
differs per robot. Nothing is tuned on NeuROAM. What changes:
  - cameras: published intrinsics, distortion, extrinsics (prepare_neuroam.py's calibration/<robot>.yaml)
  - IMU: published noise and random walk, 200 Hz. D2SLAM's GRACO configs use 10 x GRACO's published
    values, so NeuROAM's are multiplied by 10 there too.
  - stereo depth range (SB-SLAM, Kimera-Multi): from MIN_DEPTH instead of 2 m, because NeuROAM is
    mostly indoors. (D2SLAM's depth limits are already for indoor use.)
  - SB-SLAM's loop closure: focal length and image size.
  - image size: SB-SLAM and Swarm-SLAM full resolution; Kimera-Multi half (612x512), as on GRACO;
    D2SLAM 608x512, the nearest half size SuperPoint can take (multiples of 8), with fx, cx and
    fy, cy scaled separately.

Outputs: sb-slam/vio_params/NeuROAM_<robot>/ (links to the image's files where unchanged),
sb-slam/loop_closure_params/visual_loopclosure_NeuROAM.yaml, kimera-multi/neuroam/params/<robot>/,
d2slam/config/NeuROAM/<robot>{,_calib}.yaml. Swarm-SLAM's launch file reads calibration/<robot>.yaml.
The base files come from the agent images.

usage: make_params.py <calibration dir> <robot>...
"""
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parents[1]
MIN_DEPTH = 0.5
SB_WS = "/workspaces/sb_slam_ros2_ws/"
SB_VIO = SB_WS + "src/Kimera-VIO-ROS2/kimera_vio_ros/param/GrAcoGndStereoXfeatJistDsNoAugNoLg"
SB_LCD = SB_WS + "install/kimera_distributed/share/kimera_distributed/params/visual_loopclosure_GrAcoStereoJist08.yaml"
D2_BASE = "/root/swarm_ws/src/D2SLAM/config/GRACO/GRACO_single_gnd.yaml"
FLAGS = ("Mesher", "RegularVioBackend", "VioBackend", "Visualizer3D", "stereoVIOEuroc")
IMU_KEYS = ("accelerometer_noise_density", "accelerometer_random_walk",
            "gyroscope_noise_density", "gyroscope_random_walk")


def image_file(image, path):
    return subprocess.run(["docker", "run", "--rm", "--entrypoint", "cat", image, path],
                          check=True, capture_output=True, text=True).stdout


def set_keys(text, values, note="NeuROAM"):
    for key, value in values.items():
        text, n = re.subn(rf"^{key}:.*$", f"{key}: {value}  # {note}", text, flags=re.M)
        assert n == 1, (key, n)
    return text


def matrix(m):
    return np.array(m["data"], float).reshape(m["rows"], m["cols"])


def scaled(cam, size):
    """[fu, fv, cu, cv] of the image resized to size (pixel centres at integer coordinates)."""
    (fu, fv, cu, cv), (w, h) = cam["intrinsics"], cam["resolution"]
    sx, sy = size[0] / w, size[1] / h
    return [fu * sx, fv * sy, (cu + 0.5) * sx - 0.5, (cv + 0.5) * sy - 0.5]


def numbers(v):
    return "[" + ", ".join(f"{x:.9g}" for x in v) + "]"


def kimera_camera(cal, k, size, robot):
    cam, T = cal[f"cam{k}"], matrix(cal[f"T_Imu_cam{k}"])
    rows = ",\n         ".join(", ".join(f"{v: .9f}" for v in r) for r in T)
    return f"""%YAML:1.0
# NeuROAM {robot}, published {cam['published_as']} (make_params.py); body = VectorNav IMU
camera_id: {'left_cam' if k == 0 else 'right_cam'}
T_BS:
  cols: 4
  rows: 4
  data: [{rows}]
rate_hz: {cam['rate_hz']}
resolution: [{size[0]}, {size[1]}]  # [width, height]
camera_model: pinhole
intrinsics: {numbers(scaled(cam, size))}  # [fu, fv, cu, cv]
distortion_model: radtan
distortion_coefficients: {numbers(cam['distortion_coeffs'])}  # k1, k2, p1, p2
"""


def kimera_files(dst, cal, robot, size, imu_text, frontend_text):
    imu = cal["imu"]
    for k, name in ((0, "Left"), (1, "Right")):
        (dst / f"{name}CameraParams.yaml").write_text(kimera_camera(cal, k, size, robot))
    (dst / "ImuParams.yaml").write_text(
        set_keys(imu_text, {"rate_hz": imu["rate_hz"], **{k: f"{imu[k]:.8e}" for k in IMU_KEYS}}).rstrip() + "\n")
    (dst / "FrontendParams.yaml").write_text(set_keys(
        frontend_text, {"minPointDist": MIN_DEPTH, "nominalBaseline": f"{cal['baseline_m']:.3f}"}))


def fresh(path):
    if path.exists():
        shutil.rmtree(path)
    path.mkdir(parents=True)
    return path


def sb_slam(cal, robot):
    dst = fresh(HERE / "sb-slam" / "vio_params" / f"NeuROAM_{robot}")
    text = {f: image_file("agent-sb-slam:latest", f"{SB_VIO}/{f}.yaml") for f in ("ImuParams", "FrontendParams")}
    kimera_files(dst, cal, robot, cal["cam0"]["resolution"], text["ImuParams"], text["FrontendParams"])
    for f in ("BackendParams", "DisplayParams", "ExternalOdometryParams", "LcdParams", "PipelineParams"):
        os.symlink(f"{SB_VIO}/{f}.yaml", dst / f"{f}.yaml")
    (dst / "flags").mkdir()
    for f in FLAGS:
        os.symlink(f"{SB_VIO}/flags/{f}.flags", dst / "flags" / f"{f}.flags")


def sb_slam_loops(cals):
    focal = np.mean([c[f"cam{k}"]["intrinsics"][:2] for c in cals for k in (0, 1)])
    w, h = cals[0]["cam0"]["resolution"]
    text = set_keys(image_file("agent-sb-slam:latest", SB_LCD),
                    {"avg_focal_length": f"{focal:.1f}", "image_width": w, "image_height": h})
    (HERE / "sb-slam/loop_closure_params/visual_loopclosure_NeuROAM.yaml").write_text(text)


def kimera_multi(cal, robot):
    dst = HERE / "kimera-multi" / "neuroam" / "params" / robot
    base = HERE / "kimera-multi" / "graco" / "params" / "ground"
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(base, dst)
    size = [v // 2 for v in cal["cam0"]["resolution"]]
    kimera_files(dst, cal, robot, size, (base / "ImuParams.yaml").read_text(),
                 (base / "FrontendParams.yaml").read_text())


def d2slam(cal, robot, size=(608, 512)):
    dst = HERE / "d2slam" / "config" / "NeuROAM"
    dst.mkdir(parents=True, exist_ok=True)
    imu = cal["imu"]
    text = set_keys(image_file("agent-d2slam:latest", D2_BASE), {
        "imu_freq": imu["rate_hz"], "image_width": size[0], "image_height": size[1],
        "calib_file_path": f'"{robot}_calib.yaml"',
        "acc_n": f"{10 * imu['accelerometer_noise_density']:.7e}",
        "gyr_n": f"{10 * imu['gyroscope_noise_density']:.7e}",
        "acc_w": f"{10 * imu['accelerometer_random_walk']:.7e}",
        "gyr_w": f"{10 * imu['gyroscope_random_walk']:.7e}"})
    (dst / f"{robot}.yaml").write_text(text.rstrip() + "\n")
    out = f"# NeuROAM {robot} at {size[0]}x{size[1]} (make_params.py). As in D2SLAM's GRACO files, T_cam_imu holds T_imu_cam.\n"
    for k in (0, 1):
        cam = cal[f"cam{k}"]
        rows = "\n".join(f"    - {numbers(r)}" for r in matrix(cal[f"T_Imu_cam{k}"]))
        out += (f"cam{k}:\n  rostopic: /camera_{'left' if k == 0 else 'right'}/image_raw\n  rate_hz: {cam['rate_hz']}\n"
                f"  camera_model: pinhole\n  distortion_model: radtan\n  intrinsics: {numbers(scaled(cam, size))}\n"
                f"  distortion_coeffs: {numbers(cam['distortion_coeffs'])}\n  resolution: [{size[0]}, {size[1]}]\n"
                f"  T_cam_imu:\n{rows}\n")
    (dst / f"{robot}_calib.yaml").write_text(out)


def main():
    cals = {r: yaml.safe_load((Path(sys.argv[1]) / f"{r}.yaml").read_text()) for r in sys.argv[2:]}
    for robot, cal in cals.items():
        sb_slam(cal, robot)
        kimera_multi(cal, robot)
        d2slam(cal, robot)
    sb_slam_loops(list(cals.values()))


if __name__ == "__main__":
    main()

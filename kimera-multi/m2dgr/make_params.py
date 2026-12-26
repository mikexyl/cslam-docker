#!/usr/bin/env python3
"""Build the Kimera-VIO parameter folder for M2DGR, monocular color camera + Handsfree IMU (params/).

Sensors (SB-SLAM's own M2DGR setup, "M2DGRRS"): the RealSense D435i color camera
(M2DGR's "Cam-pinhole-color", /camera/color/image_raw/compressed, 640x480, ~15 Hz; the bags have
no depth) and /handsfree/imu. Kimera's body frame is the Handsfree IMU.

Base: Kimera-Multi's own D455 folder (the one upstream's campus example uses). Changes:
  - PipelineParams, BackendParams, ImuParams: SB-SLAM's tuned Kimera-VIO M2DGR files
    (sb_slam_ros2 Kimera-VIO-ROS2 param/M2DGRRSXfeatJistDsNoAugLgWindow100), copied unchanged into
    sbslam/. PipelineParams selects the monocular frontend (frontend_type 0 = kMonoImu in this
    Kimera-VIO) and VioBackend; D455's are stereo. SB-SLAM's three M2DGR variants differ only in
    the smoother window (nr_states 40 or 100); this one uses 100, like the GRACO backend files.
    Same choice as for GRACO (user, 2026-12-09: "use the tuned params").
  - LeftCameraParams: SB-SLAM's color-camera file, checked here against M2DGR's official
    calibration (m2dgr_calibration_results.txt, "Cam-pinhole-color realsense d435i"): intrinsics,
    radtan distortion, and T_BS = T_lidar_handsfree^-1 * T_lidar_color.
    RightCameraParams: SB-SLAM's file, unused by the monocular pipeline (Kimera reads it anyway).
  - ImuParams noise is checked against the official Handsfree values.
  - FrontendParams: D455's, with the monocular settings of upstream's own monocular example
    (kimera_vio/params/EurocMono/FrontendParams.yaml, copied to upstream/): the keys in MONO_KEYS,
    the only ones where EurocMono differs from D455 apart from stereo baseline/depth range.
    useStereoTracking and use_3d3d_tracking must be 0 in a mono pipeline (Kimera aborts with
    D455's 1: "useStereoTracking is set to true, but this is a mono pipeline!").
Everything else (frontend tracking, LCD, flags) is D455 as shipped. The D455 frontend is tuned
for a 640x480 RealSense image, the same size as M2DGR's color camera, so no resize is needed.
SB-SLAM's own M2DGR frontend files use its XFeat detector (feature_detector_type 4), which
Kimera-Multi's Kimera-VIO does not have.

usage: make_params.py <D455 dir> <out params dir>
"""
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent

# M2DGR official calibration (m2dgr_calibration_results.txt), extrinsics "to LIDAR".
T_LIDAR_COLOR = np.array([[0, 0, 1, 0.30456], [-1, 0, 0, 0.00065], [0, -1, 0, 0.65376], [0, 0, 0, 1.0]])
T_LIDAR_HANDSFREE = np.array([[1, 0, 0, -0.27255], [0, 1, 0, 0.00053], [0, 0, 1, -0.17954], [0, 0, 0, 1.0]])
COLOR_K = [617.971050917033, 616.445131524790, 327.710279392468, 253.976983707814]
COLOR_D = [0.148000794688248, -0.217835187249065, 0, 0]
HANDSFREE_NOISE = {"gyroscope_noise_density": 2.3417543020438883e-03,
                   "gyroscope_random_walk": 1.4428407712885209e-05,
                   "accelerometer_noise_density": 3.7686306102624571e-02,
                   "accelerometer_random_walk": 1.1416642385952368e-03}


MONO_KEYS = ["ransac_threshold_stereo", "ransac_use_1point_stereo", "ransac_use_2point_mono",
             "ransac_max_iterations", "max_intra_keyframe_time", "max_disparity_since_lkf",
             "useStereoTracking", "optical_flow_predictor_type", "use_3d3d_tracking", "min_pnp_inliers"]


def set_keys(path, values):
    import re
    txt = Path(path).read_text()
    for k, v in values.items():
        txt, n = re.subn(rf"^{k}:[ \t]*[^#\n]*", f"{k}: {v} ", txt, flags=re.M)
        assert n == 1, k
    Path(path).write_text(txt)


def load(p):
    txt = Path(p).read_text().replace("%YAML:1.0", "")
    return yaml.safe_load(txt)


def main():
    d455, out = Path(sys.argv[1]), Path(sys.argv[2])
    sb = HERE / "sbslam"
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(d455, out)
    for f in ("PipelineParams.yaml", "BackendParams.yaml", "ImuParams.yaml",
              "LeftCameraParams.yaml", "RightCameraParams.yaml"):
        shutil.copy(sb / f, out / f)

    mono = load(HERE / "upstream" / "EurocMono_FrontendParams.yaml")
    set_keys(out / "FrontendParams.yaml", {k: mono[k] for k in MONO_KEYS})

    left = load(sb / "LeftCameraParams.yaml")
    T_bs = np.array(left["T_BS"]["data"]).reshape(4, 4)
    T_off = np.linalg.inv(T_LIDAR_HANDSFREE) @ T_LIDAR_COLOR
    assert np.allclose(T_bs, T_off, atol=1e-6), (T_bs, T_off)
    assert np.allclose(left["intrinsics"], COLOR_K) and np.allclose(left["distortion_coefficients"], COLOR_D)
    assert left["resolution"] == [640, 480] and left["camera_model"] == "pinhole"
    assert left["distortion_model"] == "radtan"
    imu = load(sb / "ImuParams.yaml")
    for k, v in HANDSFREE_NOISE.items():
        assert np.isclose(imu[k], v), k
    pipe = load(sb / "PipelineParams.yaml")
    assert pipe["frontend_type"] == 0, "expected the monocular frontend"
    print(f"params -> {out}: color camera T_BS t = {T_bs[:3, 3]} (official), "
          f"backend nr_states {load(sb / 'BackendParams.yaml')['nr_states']}, frontend_type 0 (mono)")


if __name__ == "__main__":
    main()

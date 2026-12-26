#!/usr/bin/env python3
"""Build Kimera-VIO parameter folders for GRACO (params/ground, params/aerial).

Base: Kimera-Multi's own D455 folder (Kimera-Multi/params/D455, the one upstream's campus
example uses), unchanged except for the sensor:
  - LeftCameraParams/RightCameraParams: stereo intrinsics/distortion/resolution/rate from STEREO[platform]:
    ground = GRACO's official <platform>-calibration/stereo.yaml; aerial = the refined calibration
    calib/aerial-ba-fulls/stereo.yaml (stereo BA, Kalibr format; converted from orb.yaml.source,
    whose camera-IMU transform equals the official one). T_BS (Kimera's body frame is the IMU):
    left = official stereo-imu.yaml T_Imu_cam0, right = T_Imu_cam0 * T_cam0_cam1 of that stereo file.
  - BackendParams and ImuParams: SB-SLAM's own tuned Kimera-VIO GrAco files, copied unchanged
    into sbslam/<platform>/ (sb_slam_ros2 Kimera-VIO-ROS2 param/GrAcoGndStereoXfeat for ground,
    GrAcoStereoXfeat for aerial; their IMU noise is GRACO's official imu.yaml). Chosen by the
    user on 2026-12-09 so that Kimera-Multi and SB-SLAM run the same VIO backend tuning. With
    D455's backend/IMU files, ground-01 VIO diverged after ~130 s (half resolution); with these
    it held (1.8 m ATE over the first 200 s, 247 m; aerial-07: 0.8 m vs 3.7 m with D455's).
  - FrontendParams: the stereo depth range (minPointDist, maxPointDist) for GRACO's
    stereo rigs: the same values as SB-SLAM's own Kimera-VIO GrAco configs
    (sb_slam_ros2 Kimera-VIO-ROS2 param/GrAcoGndStereoXfeat and GrAcoStereoXfeat).
    D455's 0.2-7 m is a 9.5 cm-baseline indoor camera range; GRACO's baselines are 23 cm
    (ground) and 43 cm (aerial). nominalBaseline is set to the calibrated baseline (Kimera
    only reads it into its parameter struct).
  - Images are used at half resolution (800x550; kimera_vio_graco.launch resizes them with
    image_proc/resize, area interpolation), so the camera files carry the calibration scaled by
    SCALE (f*s, (c+0.5)*s-0.5; distortion unchanged). Kimera's pixel-domain parameters (smart
    factor noise and outlier threshold, KLT window, stereo template, RANSAC px thresholds) are
    tuned for D455's 640x480. At GRACO's native 1600x1100 the same errors are 2.5x more pixels:
    in a test on ground-01 most smart factors were rejected as outliers and VIO diverged after
    ~55 s. Half resolution is needed with the tuned backend too (full resolution still diverged).
Everything else (frontend tracking, LCD, pipeline, flags) is D455 as shipped.

usage: make_params.py <D455 dir> <graco dir with {ground,aerial}-calibration> <out params dir>
"""
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

RANGE = {"ground": (2.0, 40.0), "aerial": (3.0, 30.0)}  # minPointDist, maxPointDist [m]
SCALE = 0.5  # image downsampling factor, must match kimera_vio_graco.launch
HERE = Path(__file__).resolve().parent
STEREO = {"ground": None, "aerial": HERE / "calib" / "aerial-ba-fulls" / "stereo.yaml"}  # None = official


def mat(d):
    return np.array(d["data"], float).reshape(d["rows"], d["cols"])


def fmt_T(T):
    rows = [", ".join(f"{v: .8f}" for v in r) for r in T]
    return "[" + ",\n          ".join(rows) + "]"


def camera_yaml(cam_id, cam, T, src):
    assert cam["camera_model"] == "pinhole" and cam["distortion_model"] == "radial-tangential"
    tbs = "T_Imu_cam0" if cam_id == "left_cam" else "T_Imu_cam0 * T_cam0_cam1"
    fu, fv, cu, cv = (float(v) for v in cam["intrinsics"])
    k = [fu * SCALE, fv * SCALE, (cu + 0.5) * SCALE - 0.5, (cv + 0.5) * SCALE - 0.5]
    w, h = (int(round(v * SCALE)) for v in cam["resolution"])
    return f"""%YAML:1.0
# GRACO {cam['sensor_type']}: intrinsics from {src} scaled by {SCALE} (images resized
# from {cam['resolution'][0]}x{cam['resolution'][1]}); T_BS = {tbs} (body = IMU)
camera_id: {cam_id}
T_BS:
  cols: 4
  rows: 4
  data:  {fmt_T(T)}
rate_hz: {cam['rate_hz']}
resolution: [{w}, {h}]  # [width, height]
camera_model: pinhole
intrinsics: [{', '.join(f"{v:.6f}" for v in k)}]  # [fu, fv, cu, cv]
distortion_model: radtan
distortion_coefficients: [{', '.join(repr(float(v)) for v in cam['distortion_coeffs'])}]  # k1, k2, p1, p2
"""


def set_key(text, key, value, comment):
    new, n = re.subn(rf"^{key}:.*$", f"{key}: {value}  # GRACO: {comment}", text, flags=re.M)
    assert n == 1, key
    return new


def main():
    d455, graco, out = (Path(p) for p in sys.argv[1:4])
    for platform in ("ground", "aerial"):
        cal = graco / f"{platform}-calibration"
        stereo_file = STEREO[platform] or cal / "stereo.yaml"
        stereo = yaml.safe_load(open(stereo_file))
        stereo["cam0"].setdefault("sensor_type", "Flir-BFS-U3-16S7C")
        stereo["cam1"].setdefault("sensor_type", "Flir-BFS-U3-16S7C")
        sim = yaml.safe_load(open(cal / "stereo-imu.yaml"))
        imu = yaml.safe_load(open(cal / "imu.yaml"))
        dst = out / platform
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(d455, dst)
        T0 = mat(sim["T_Imu_cam0"])
        T1 = T0 @ mat(stereo["T_cam0_cam1"])
        src = f"{stereo_file.parent.name}/{stereo_file.name}"
        (dst / "LeftCameraParams.yaml").write_text(camera_yaml("left_cam", stereo["cam0"], T0, src))
        (dst / "RightCameraParams.yaml").write_text(camera_yaml("right_cam", stereo["cam1"], T1, src))
        baseline = float(np.linalg.norm(mat(stereo["T_cam0_cam1"])[:3, 3]))
        # how far the stereo file's right camera is from the official stereo-imu.yaml T_Imu_cam1
        T1o = mat(sim["T_Imu_cam1"])
        dR = np.degrees(np.arccos(np.clip((np.trace(T1o[:3, :3].T @ T1[:3, :3]) - 1) / 2, -1, 1)))
        print(f"{platform}: stereo from {src}, baseline {baseline:.4f} m; right T_BS vs official "
              f"T_Imu_cam1: {dR:.3f} deg, {np.linalg.norm(T1o[:3, 3] - T1[:3, 3]) * 1000:.1f} mm")

        for f in ("BackendParams.yaml", "ImuParams.yaml"):
            shutil.copy(HERE / "sbslam" / platform / f, dst / f)
        t = (dst / "ImuParams.yaml").read_text()
        for k in ("rate_hz", "gyroscope_noise_density", "gyroscope_random_walk",
                  "accelerometer_noise_density", "accelerometer_random_walk"):
            v = float(re.search(rf"^{k}:\s*([-+0-9.eE]+)", t, flags=re.M)[1])
            assert np.isclose(v, float(imu[k]), rtol=1e-6), (platform, k, v, imu[k])

        t = (dst / "FrontendParams.yaml").read_text()
        lo, hi = RANGE[platform]
        t = set_key(t, "nominalBaseline", f"{baseline:.3f}", "calibrated baseline")
        t = set_key(t, "minPointDist", lo, "stereo range as in SB-SLAM's Kimera-VIO GrAco config")
        t = set_key(t, "maxPointDist", hi, "stereo range as in SB-SLAM's Kimera-VIO GrAco config")
        (dst / "FrontendParams.yaml").write_text(t)


if __name__ == "__main__":
    main()

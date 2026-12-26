#!/bin/bash
# 2026-12-21: run the Swarm-SLAM campus and GrAco launches on simulated time.
# Patches the installed cslam_experiments launch files inside a running container (idempotent):
#  - bag_campus.launch.py: ros2 bag play publishes /clock (100 Hz)
#  - campus_realsense.launch.py: global use_sim_time:=true for every node it starts
#  - graco_{ground,aerial}_stereo.launch.py: the same (their bag player already publishes /clock)
# Called from the MAES launch command before `ros2 launch` (system swarm-slam-campus-rec-simtime).
set -e
D=/ros2_ws/install/cslam_experiments/share/cslam_experiments/launch
python3 - "$D" <<'EOF'
import sys
d = sys.argv[1]
p = f"{d}/sensors/bag_campus.launch.py"
s = open(p).read()
if '"--clock"' not in s:
    old = '"-r",\n                LaunchConfiguration("rate"),'
    assert old in s, "bag play args not found"
    s = s.replace(old, old + '\n                "--clock",\n                "100",')
    open(p, "w").write(s)
p = f"{d}/datasets_experiments/campus_realsense.launch.py"
s = open(p).read()
if "SetParameter" not in s:
    s = s.replace("import launch_testing\n", "import launch_testing\nfrom launch_ros.actions import SetParameter\n", 1)
    assert "    schedule = []\n" in s, "schedule not found"
    s = s.replace("    schedule = []\n", '    schedule = [SetParameter(name="use_sim_time", value=True)]\n', 1)
    open(p, "w").write(s)
# GrAco: bag_graco.launch.py already plays with --clock; use sim time in the dataset launches.
for name in ("graco_ground_stereo.launch.py", "graco_aerial_stereo.launch.py"):
    p = f"{d}/datasets_experiments/{name}"
    s = open(p).read()
    if "SetParameter" not in s:
        s = s.replace("from launch_ros.actions import Node\n", "from launch_ros.actions import Node, SetParameter\n", 1)
        assert "    schedule = []\n" in s and "SetParameter" in s, f"patch point not found in {name}"
        s = s.replace("    schedule = []\n", '    schedule = [SetParameter(name="use_sim_time", value=True)]\n', 1)
        open(p, "w").write(s)
print("simtime patch applied")
EOF

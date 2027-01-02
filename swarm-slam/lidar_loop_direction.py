"""Add the SWARM_SLAM_FIX_LIDAR_LOOPS=1 switch to cslam's icp_utils.py (see Dockerfile.lidar)."""
import sys

OLD = "    transform = to_transform_msg(translation, rotation)\n"
NEW = """    if os.environ.get("SWARM_SLAM_FIX_LIDAR_LOOPS") == "1":
        rotation = np.array(rotation).T
        translation = -rotation @ np.array(translation)
"""

path = sys.argv[1]
text = open(path).read()
assert text.count(OLD) == 1, "icp_utils.py is not the expected version"
open(path, "w").write("import os\n" + text.replace(OLD, NEW + OLD))

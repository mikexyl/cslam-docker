#!/usr/bin/env python3
"""Count the inter-robot traffic one Kimera-Multi robot sends (shared-ROS-master setup).

Every robot runs on one ROS master, so robot N's messages to the others are its topics that
have subscriber nodes in another campus robot's namespace (/<robot name>/...).
Campus copy of graco/comm_counter.py: only the remote-namespace test differs. Every POLL_S this node reads
the master's graph, subscribes (rospy.AnyMsg) to each such topic published by a node in its
own namespace, and adds up the serialized size of every message:
  bytes      = sum of message sizes (each message counted once, like the "data sent" of a
               broadcast transport such as upstream's multi-master reliable UDP)
  wire_bytes = bytes x remote subscriber nodes at that time (TCPROS sends one copy per subscriber)
Categories follow upstream's list of topics sent to other robots
(kimera_distributed/params/rtm_input_topics_robot.yaml): LCD = BoW queries, VLC
requests/responses and loop closure exchange; DPGO = dpgo_ros + pose corrector.

usage: comm_counter.py <robot_ns> <out_dir>
writes <out_dir>/comm_topics.csv (per topic, rewritten every POLL_S) and comm_timeseries.csv
"""
import os
import sys
import threading
import time

import rosgraph
import rospy

POLL_S = 10
ROBOTS = ("acl_jackal", "acl_jackal2", "sparkal1", "sparkal2", "hathor", "thoth")
LCD = ("kimera_vio_ros/bow_query", "bow_requests", "vlc_requests", "vlc_responses",
       "kimera_distributed/loop_closures", "loop_ack")
DPGO = ("dpgo_ros_node/lifting_matrix", "dpgo_ros_node/status", "dpgo_ros_node/command",
        "dpgo_ros_node/anchor", "dpgo_ros_node/public_poses", "dpgo_ros_node/public_measurements",
        "dpgo_ros_node/measurement_weights", "pose_corrector")


def category(topic):
    if any(topic.endswith(s) for s in LCD):
        return "LCD"
    if any(topic.endswith(s) for s in DPGO):
        return "DPGO"
    return "other"


def main():
    ns, out = sys.argv[1].strip("/"), sys.argv[2]
    os.makedirs(out, exist_ok=True)
    rospy.init_node(f"comm_counter_{ns}", anonymous=False)
    master = rosgraph.Master(rospy.get_name())
    lock = threading.Lock()
    stats = {}  # topic -> [msgs, bytes, wire_bytes, remote_subs]
    subs = {}

    def cb(msg, topic):
        n = len(msg._buff)
        with lock:
            s = stats[topic]
            s[0] += 1
            s[1] += n
            s[2] += n * s[3]

    t0 = time.time()
    ts = open(os.path.join(out, "comm_timeseries.csv"), "w")
    ts.write("unix_t,t_s,lcd_bytes,dpgo_bytes,other_bytes,lcd_wire,dpgo_wire,other_wire\n")
    while not rospy.is_shutdown():
        try:
            pubs, sbs, _ = master.getSystemState()
        except Exception as e:  # master busy or going down
            rospy.logwarn(f"getSystemState failed: {e}")
            time.sleep(POLL_S)
            continue
        mine = {t for t, nodes in pubs if any(n.startswith(f"/{ns}/") for n in nodes)}
        for t, nodes in sbs:
            if t not in mine:
                continue
            remote = sum(1 for n in nodes if n.split("/")[1] in ROBOTS and n.split("/")[1] != ns)
            with lock:
                if t in stats:
                    stats[t][3] = remote
                elif remote:
                    stats[t] = [0, 0, 0, remote]
                    subs[t] = rospy.Subscriber(t, rospy.AnyMsg, cb, callback_args=t, queue_size=200,
                                               buff_size=1 << 24)
        with lock:
            rows = sorted(stats.items())
        tot = {"LCD": [0, 0], "DPGO": [0, 0], "other": [0, 0]}
        tmp = os.path.join(out, "comm_topics.csv.tmp")
        with open(tmp, "w") as f:
            f.write("topic,category,msgs,bytes,wire_bytes,remote_subs\n")
            for t, (m, b, w, r) in rows:
                c = category(t)
                tot[c][0] += b
                tot[c][1] += w
                f.write(f"{t},{c},{m},{b},{w},{r}\n")
        os.replace(tmp, os.path.join(out, "comm_topics.csv"))
        now = time.time()
        ts.write(f"{now:.1f},{now - t0:.1f},{tot['LCD'][0]},{tot['DPGO'][0]},{tot['other'][0]},"
                 f"{tot['LCD'][1]},{tot['DPGO'][1]},{tot['other'][1]}\n")
        ts.flush()
        time.sleep(POLL_S)


if __name__ == "__main__":
    main()

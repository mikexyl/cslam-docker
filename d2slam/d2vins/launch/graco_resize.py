#!/usr/bin/env python3
"""MAES helper for D2SLAM on GRACO.

The GRACO bags carry raw mono8 1600x1100 stereo images on /camera_{left,right}/image_raw.
D2SLAM's own GRACO configs (config/GRACO/GRACO_single*.yaml, intrinsics scaled by 0.4 in
GRACO_calib*.yaml) read 640x440 JPEG images from /camera_{left,right}/image_raw_resize
(is_compressed_images: 1). This node does that resize and JPEG encode, keeping each
image's header (stamp), so D2SLAM's configs can be used unchanged. ~width and ~height set another
size (neuroam_maes.launch).
"""
import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage, Image

JPEG_QUALITY = 95


def relay(side, size):
    pub = rospy.Publisher(
        f"/camera_{side}/image_raw_resize/compressed", CompressedImage, queue_size=50
    )

    def callback(msg):
        if msg.encoding not in ("mono8", "8UC1"):
            rospy.logerr_throttle(10, f"graco_resize: unexpected encoding {msg.encoding}")
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        small = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            pub.publish(
                CompressedImage(
                    header=msg.header, format="mono8; jpeg compressed mono8", data=buf.tobytes()
                )
            )

    # Large buff_size: rospy's default (64 KB) makes it drop 1.76 MB images under load.
    return rospy.Subscriber(
        f"/camera_{side}/image_raw",
        Image,
        callback,
        queue_size=50,
        buff_size=1 << 26,
        tcp_nodelay=True,
    )


if __name__ == "__main__":
    rospy.init_node("graco_resize")
    size = (rospy.get_param("~width", 640), rospy.get_param("~height", 440))
    subs = [relay("left", size), relay("right", size)]
    rospy.spin()

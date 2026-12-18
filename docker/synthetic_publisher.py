#!/usr/bin/env python
"""Publish synthetic robot sensor streams for the RoboTrace demo.

Streams (rates loosely follow the TIAGo / Scout topics of the paper):
  /camera/image_raw  sensor_msgs/Image        640x480 rgb8, 15 Hz (matched by the encryption pipeline)
  /scan_cloud        sensor_msgs/PointCloud2  16384 points xyz float32, 10 Hz
  /imu               sensor_msgs/Imu          100 Hz
  /tf                tf2_msgs/TFMessage       50 Hz
The image payload is a fixed byte pattern, so the checker can tell whether the stored
data field was encrypted. Per-topic publish counts are written as JSON to --counts.
"""
import argparse
import json
import struct

import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, Imu, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

WIDTH, HEIGHT = 640, 480
N_POINTS = 16384


def image_pattern():
    return bytes(bytearray((i * 7) % 251 for i in range(WIDTH * HEIGHT * 3)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--counts", required=True)
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("synthetic_publisher")
    pubs = {
        "/camera/image_raw": rospy.Publisher("/camera/image_raw", Image, queue_size=100),
        "/scan_cloud": rospy.Publisher("/scan_cloud", PointCloud2, queue_size=100),
        "/imu": rospy.Publisher("/imu", Imu, queue_size=1000),
        "/tf": rospy.Publisher("/tf", TFMessage, queue_size=1000),
    }
    counts = dict((k, 0) for k in pubs)

    img = Image(height=HEIGHT, width=WIDTH, encoding="rgb8", step=WIDTH * 3, data=image_pattern())
    img.header.frame_id = "camera"
    cloud = PointCloud2(height=1, width=N_POINTS, is_dense=True, point_step=12, row_step=12 * N_POINTS)
    cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate("xyz")]
    cloud.data = b"".join(struct.pack("<fff", i * 0.01, (i % 128) * 0.02, 1.0) for i in range(N_POINTS))
    cloud.header.frame_id = "lidar"

    # Give the recorder time to discover the topics before counting messages.
    rospy.sleep(3.0)

    def make_cb(topic, fill):
        def cb(_event):
            msg = fill(counts[topic])
            pubs[topic].publish(msg)
            counts[topic] += 1
        return cb

    def fill_img(seq):
        img.header.seq = seq
        img.header.stamp = rospy.Time.now()
        return img

    def fill_cloud(seq):
        cloud.header.seq = seq
        cloud.header.stamp = rospy.Time.now()
        return cloud

    def fill_imu(seq):
        m = Imu()
        m.header.seq = seq
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "imu"
        m.orientation.w = 1.0
        m.linear_acceleration.z = 9.81
        m.angular_velocity.x = 0.001 * seq
        return m

    def fill_tf(seq):
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = 0.01 * seq
        t.transform.rotation.w = 1.0
        return TFMessage(transforms=[t])

    timers = [
        rospy.Timer(rospy.Duration(1.0 / 15), make_cb("/camera/image_raw", fill_img)),
        rospy.Timer(rospy.Duration(1.0 / 10), make_cb("/scan_cloud", fill_cloud)),
        rospy.Timer(rospy.Duration(1.0 / 100), make_cb("/imu", fill_imu)),
        rospy.Timer(rospy.Duration(1.0 / 50), make_cb("/tf", fill_tf)),
    ]
    rospy.sleep(args.duration)
    for t in timers:
        t.shutdown()
    rospy.sleep(0.5)
    with open(args.counts, "w") as f:
        json.dump(counts, f)
    rospy.loginfo("published: %s", counts)


if __name__ == "__main__":
    main()

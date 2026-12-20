#!/usr/bin/env python3
"""Subscribe to a RealSense PointCloud2 and print the number of points.

Usage:
  python3 realsense_cloud_subscriber.py
  python3 realsense_cloud_subscriber.py --topic /camera/depth/color/points

Notes
-----
* Uses best-effort QoS (qos_profile_sensor_data). That profile is compatible
  with both best-effort and reliable publishers, so it will not silently fail
  if you later change pointcloud.pointcloud_qos.
* sensor_msgs_py.point_cloud2.read_points_numpy() returns an (N, 3) float32
  array for an x/y/z cloud without iterating in Python -- much faster than
  read_points() on a 640x480 grid (307k points).
"""
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class CloudSubscriber(Node):
    def __init__(self, topic: str):
        super().__init__('cloud_subscriber')
        self.count = 0
        self.create_subscription(
            PointCloud2, topic, self.on_cloud, qos_profile_sensor_data)
        self.get_logger().info(f'subscribed to {topic}')

    def on_cloud(self, msg: PointCloud2):
        self.count += 1

        # Non-empty fields: an empty cloud still has a valid header, so this
        # separate check tells "no data" apart from "no frames".
        if msg.width == 0 or msg.height == 0:
            self.get_logger().warn('received an EMPTY cloud (0 points)')
            return

        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        xyz = xyz.reshape(-1, 3)

        # Drop invalid returns (depth 0 / NaN) the same way RViz does.
        valid = xyz[(xyz[:, 2] > 0) & ~((xyz != xyz).any(axis=1))]

        self.get_logger().info(
            f'msg #{self.count} frame={msg.header.frame_id} '
            f'fields={[f.name for f in msg.fields]} '
            f'total={xyz.shape[0]} valid={valid.shape[0]}'
        )

        if valid.shape[0] and self.count % 10 == 0:
            z = valid[:, 2]
            self.get_logger().info(
                f'  z-range {z.min():.2f}..{z.max():.2f} m '
                f'(mean {z.mean():.2f} m)'
            )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/camera/depth/color/points')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = CloudSubscriber(args.topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

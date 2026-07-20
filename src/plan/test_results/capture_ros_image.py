#!/usr/bin/env python3
"""Capture one ROS sensor_msgs/Image frame as a PNG test artifact."""

import argparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data, QoSProfile, ReliabilityPolicy,
    DurabilityPolicy, HistoryPolicy,
)
from sensor_msgs.msg import Image


class CaptureNode(Node):
    def __init__(self, topic: str, output: str) -> None:
        super().__init__('capture_ros_image_once')
        self.output = output
        self.done = False
        qos = qos_profile_sensor_data
        if topic.endswith('/final_place_rgbd_image'):
            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1)
        self.create_subscription(Image, topic, self._callback, qos)

    def _callback(self, msg: Image) -> None:
        channels = 3 if msg.encoding in ('bgr8', 'rgb8') else 1
        image = np.frombuffer(msg.data, dtype=np.uint8)
        image = image.reshape(msg.height, msg.step)[:, :msg.width * channels]
        if channels == 3:
            image = image.reshape(msg.height, msg.width, channels)
            if msg.encoding == 'rgb8':
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        else:
            image = image.reshape(msg.height, msg.width)
        if not cv2.imwrite(self.output, image):
            raise RuntimeError(f'Failed to write {self.output}')
        self.get_logger().info(
            f'Saved {msg.width}x{msg.height} {msg.encoding} to {self.output}')
        self.done = True


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('topic')
    parser.add_argument('output')
    args = parser.parse_args()
    rclpy.init()
    node = CaptureNode(args.topic, args.output)
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

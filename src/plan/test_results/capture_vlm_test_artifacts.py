#!/usr/bin/env python3
"""Automatically save intermediate/final VLM palletizing test artifacts."""

import argparse
import json
import os
import time

import cv2
import numpy as np
import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image
from std_msgs.msg import String


FINAL_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def image_to_bgr(msg: Image) -> np.ndarray:
    channels = 3 if msg.encoding in ('bgr8', 'rgb8') else 1
    image = np.frombuffer(msg.data, dtype=np.uint8)
    image = image.reshape(msg.height, msg.step)[:, :msg.width * channels]
    if channels == 3:
        image = image.reshape(msg.height, msg.width, channels)
        if msg.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    else:
        image = image.reshape(msg.height, msg.width)
    return image.copy()


class ArtifactCollector(Node):
    def __init__(self, output_dir: str) -> None:
        super().__init__('vlm_test_artifact_collector')
        self.output_dir = output_dir
        self.latest_place = None
        self.latest_marked = None
        self.latest_candidate_overlay = None
        self.latest_states = None
        self.step = 0
        self.done = False
        self.task_done_without_final_at = None
        self.create_subscription(
            Image, '/palletizing/place_rgbd_image',
            self._place_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/palletizing/marked_image',
            self._marked_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/palletizing/candidate_overlay',
            self._candidate_overlay_callback, qos_profile_sensor_data)
        self.create_subscription(
            String, '/palletizing/candidate_set',
            self._candidate_set_callback, 10)
        self.create_subscription(
            String, '/palletizing/next_action',
            self._next_action_callback, 10)
        self.create_subscription(
            Image, '/palletizing/final_place_rgbd_image',
            self._final_callback, FINAL_QOS)
        self.create_subscription(
            String, '/palletizing/place_capture_ready',
            self._ready_callback, 10)
        self.create_subscription(
            String, '/palletizing/state', self._state_callback, 10)
        self.create_subscription(
            ModelStates, '/model_states', self._states_callback, 1)

    def _place_callback(self, msg: Image) -> None:
        self.latest_place = image_to_bgr(msg)

    def _marked_callback(self, msg: Image) -> None:
        self.latest_marked = image_to_bgr(msg)

    def _candidate_overlay_callback(self, msg: Image) -> None:
        self.latest_candidate_overlay = image_to_bgr(msg)
        step = max(self.step, 1)
        self._write_image(
            f'candidate_overlay_step_{step:02d}.png',
            self.latest_candidate_overlay)

    def _candidate_set_callback(self, msg: String) -> None:
        step = max(self.step, 1)
        path = os.path.join(
            self.output_dir, f'candidates_step_{step:02d}.json')
        data = json.loads(msg.data)
        with open(path, 'w', encoding='utf-8') as stream:
            json.dump(data, stream, ensure_ascii=False, indent=2)
        self.get_logger().info(f'Saved {path}')

    def _next_action_callback(self, msg: String) -> None:
        step = max(self.step, 1)
        path = os.path.join(
            self.output_dir, f'selected_action_step_{step:02d}.json')
        data = json.loads(msg.data)
        with open(path, 'w', encoding='utf-8') as stream:
            json.dump(data, stream, ensure_ascii=False, indent=2)
        self.get_logger().info(f'Saved {path}')

    def _states_callback(self, msg: ModelStates) -> None:
        self.latest_states = msg

    def _write_image(self, name: str, image: np.ndarray) -> None:
        path = os.path.join(self.output_dir, name)
        if not cv2.imwrite(path, image):
            raise RuntimeError(f'Failed to save {path}')
        self.get_logger().info(f'Saved {path}')

    def _ready_callback(self, _msg: String) -> None:
        self.step += 1
        if self.latest_place is not None:
            self._write_image(
                f'place_rgbd_step_{self.step:02d}.png', self.latest_place)
        if self.latest_marked is not None:
            self._write_image(
                f'marked_step_{self.step:02d}.png', self.latest_marked)

    def _state_callback(self, msg: String) -> None:
        # 正常流程中最终 RGB-D 与 DONE 几乎同时到达；若状态机异常地直接
        # DONE 而没有经过 RETURN_HOME，尽快让封装脚本报错退出，避免用户
        # 面对一个持续到总超时的“卡住”终端。
        if msg.data.startswith('DONE') and not self.done:
            self.task_done_without_final_at = time.monotonic()
        if msg.data.startswith('ABORTED'):
            raise RuntimeError('Palletizing task entered ABORTED state')

    def _write_states(self) -> None:
        if self.latest_states is None:
            return
        result = []
        for name, pose, twist in zip(
                self.latest_states.name,
                self.latest_states.pose,
                self.latest_states.twist):
            if not name.startswith('box_'):
                continue
            result.append({
                'name': name,
                'position': {
                    'x': pose.position.x,
                    'y': pose.position.y,
                    'z': pose.position.z,
                },
                'orientation': {
                    'x': pose.orientation.x,
                    'y': pose.orientation.y,
                    'z': pose.orientation.z,
                    'w': pose.orientation.w,
                },
                'linear_velocity': {
                    'x': twist.linear.x,
                    'y': twist.linear.y,
                    'z': twist.linear.z,
                },
                'angular_velocity': {
                    'x': twist.angular.x,
                    'y': twist.angular.y,
                    'z': twist.angular.z,
                },
            })
        path = os.path.join(self.output_dir, 'final_entity_states.json')
        with open(path, 'w', encoding='utf-8') as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2)
        self.get_logger().info(f'Saved {path}')

    def _final_callback(self, msg: Image) -> None:
        self._write_image('final_place_rgbd.png', image_to_bgr(msg))
        self._write_states()
        with open(os.path.join(self.output_dir, 'capture_complete.txt'),
                  'w', encoding='utf-8') as stream:
            stream.write('final RGB-D and entity states captured\n')
        self.done = True


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('output_dir')
    parser.add_argument('--timeout', type=float, default=600.0)
    args = parser.parse_args()
    os.makedirs(args.output_dir, exist_ok=True)

    rclpy.init()
    node = ArtifactCollector(args.output_dir)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=1.0)
            if (node.task_done_without_final_at is not None and
                    time.monotonic() - node.task_done_without_final_at > 10.0):
                raise RuntimeError(
                    'Task entered DONE but no final RGB-D arrived within 10s; '
                    'state machine likely bypassed RETURN_HOME')
        if not node.done:
            raise RuntimeError(
                f'No final RGB-D received within {args.timeout:.0f}s')
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

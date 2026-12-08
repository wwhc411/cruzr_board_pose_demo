from collections import deque
import time

import cv2
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState

from .observation import DEFAULT_PITCH_RAD, HEAD_JOINT, JOINT_TOPIC, at_preset
from .ros_support import LEFT_INPUT, RIGHT_INPUT, StereoPairer, run_node, sensor_qos, stamp_ns


class StereoInput(Node):
    def __init__(self):
        super().__init__('board_stereo_input')
        cv2.setNumThreads(1)

        from cruzr_tray_stereo.stereo import Rectifier, image_bgr
        from shm_msgs.msg import Image6m

        calibration = self.declare_parameter('calibration_file', '').value
        width = self.declare_parameter('rectified_width', 960).value
        self.left_frame = self.declare_parameter('left_rectified_frame',
                                                'stereo_left_rectified_optical_frame').value
        self.pitch = self.declare_parameter('observation_pitch_rad', DEFAULT_PITCH_RAD).value
        if not -0.61 <= self.pitch <= -0.40:
            raise ValueError('observation_pitch_rad must be in [-0.61, -0.40]')
        self.right_frame = 'stereo_right_rectified_optical_frame'
        self.image_bgr = image_bgr
        self.rectifier = Rectifier(calibration, width)
        self.pubs = tuple(self.create_publisher(CompressedImage, topic, sensor_qos())
                          for topic in (LEFT_INPUT, RIGHT_INPUT))
        topics = [self.declare_parameter(f'{side}_topic', f'/sensor/camera/stereo_{side}/image/raw').value
                  for side in ('left', 'right')]
        self.joint_history = deque(maxlen=1800)
        self.joint_subscription = self.create_subscription(
            JointState, JOINT_TOPIC, self.joints, sensor_qos())
        self.last_emit = -1.0
        self.pairer = StereoPairer(self, Image6m, topics, (sensor_qos(), sensor_qos()),
                                   8_000_000, self.rectify)
        self.get_logger().info(f'LIVE_INPUT_READY {topics} rectified_size={self.rectifier.size}')

    def joints(self, msg):
        try:
            angles = [msg.position[msg.name.index(name)]
                      for name in (HEAD_JOINT, 'head_yaw_joint')]
        except (ValueError, IndexError):
            return
        stamp = stamp_ns(msg.header.stamp)
        if stamp > 0 and np.isfinite(angles).all():
            self.joint_history.append((time.monotonic(), stamp, angles))

    def stable(self, now, image_stamp):
        recent = [sample for sample in self.joint_history if now - sample[0] <= 0.55]
        if len(recent) < 3 or now - recent[-1][0] > 0.20 or recent[-1][0] - recent[0][0] < 0.30:
            return False
        nearest = min(recent, key=lambda sample: abs(sample[1] - image_stamp))
        return (at_preset(recent[-1][2][0], self.pitch) and at_preset(nearest[2][0], self.pitch)
                and np.max(np.ptp([sample[2] for sample in recent], axis=0)) <= 0.012
                and abs(nearest[1] - image_stamp) <= 100_000_000)

    def rectify(self, left, right):
        now = time.monotonic()
        if now - self.last_emit < 0.20:
            return
        if not self.stable(now, stamp_ns(left.header.stamp)):
            self.get_logger().warning('WAITING_FOR_STABLE_HEAD_OR_MATCHING_JOINT_STAMP',
                                      throttle_duration_sec=2.0)
            return
        self.last_emit = now
        try:
            gray = tuple(cv2.cvtColor(self.image_bgr(msg), cv2.COLOR_BGR2GRAY) for msg in (left, right))
            rectified = self.rectifier.pair(gray)
        except (ValueError, cv2.error) as error:
            self.get_logger().warning(f'IMAGE_RECTIFICATION_FAILED {error}', throttle_duration_sec=2.0)
            return
        for pub, source, pixels, frame in zip(self.pubs, (left, right), rectified,
                                              (self.left_frame, self.right_frame)):
            ok, encoded = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 94])
            if not ok:
                self.get_logger().warning('IMAGE_ENCODING_FAILED', throttle_duration_sec=2.0)
                return
            msg = CompressedImage()
            msg.header.stamp = source.header.stamp
            msg.header.frame_id = frame
            msg.format = 'mono8; jpeg compressed'
            msg.data = encoded.tobytes()
            pub.publish(msg)


def main():
    run_node(StereoInput)

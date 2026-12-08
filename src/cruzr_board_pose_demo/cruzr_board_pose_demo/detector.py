from collections import deque
from dataclasses import dataclass
from functools import partial
import json
import math
from pathlib import Path
from threading import Condition
import time
import uuid

import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import Rejected, fit_board, load_calibration, quaternion, rotation_matrix
from .observation import JOINT_TOPIC
from .ros_support import StereoPairer, run_node, sensor_qos, stamp_ns
from .viewer import BoardViewer
from .viewer_address import VIEWER_CAPTURE_ROOT, VIEWER_URL


def mono(message, size):
    if not message.data:
        raise Rejected('INPUT_FORMAT_MISMATCH', expected_size=size)
    pixels = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if pixels is None or pixels.shape[::-1] != size:
        raise Rejected('INPUT_FORMAT_MISMATCH', expected_size=size)
    return pixels


def pose_message(stamp, frame, position, rotation):
    message = PoseStamped()
    message.header.stamp = stamp
    message.header.frame_id = frame
    message.pose.position.x, message.pose.position.y, message.pose.position.z = map(float, position)
    (message.pose.orientation.x, message.pose.orientation.y,
     message.pose.orientation.z, message.pose.orientation.w) = map(float, quaternion(rotation))
    return message


def overlay(image, corners):
    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    points = np.rint(corners).astype(np.int32)
    cv2.polylines(canvas, [points], True, (0, 230, 80), 2)
    for index, point in enumerate(points):
        cv2.circle(canvas, point, 4, (30, 170, 255), -1)
        cv2.putText(canvas, str(index), tuple(point + (5, -5)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (30, 170, 255), 1, cv2.LINE_AA)
    return canvas


@dataclass
class Observation:
    stamp: object
    arrival: float
    position: np.ndarray
    rotation: np.ndarray
    metrics: dict


@dataclass
class Capture:
    identifier: str
    after_ns: int
    pair: tuple | None = None
    images: tuple | None = None
    corners: tuple | None = None
    observation: Observation | None = None
    result: dict | None = None
    reason: str | None = None


class BoardDetector(Node):
    def __init__(self):
        super().__init__('board_detector_node')
        cv2.setNumThreads(1)
        self.edge = self.declare_parameter('tag_size_m', 0.112).value
        self.tag_id = self.declare_parameter('tag_id', 1).value
        self.optical_frame = self.declare_parameter('left_rectified_frame', 'stereo_left_rectified_optical_frame').value
        self.raw_frame = self.declare_parameter('left_raw_optical_frame', '').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        width = self.declare_parameter('rectified_width', 960).value
        self.calibration = load_calibration(self.declare_parameter('calibration_file', '').value, width)
        self.edge_tolerance = self.declare_parameter('max_edge_error_fraction', 0.15).value
        self.pixel_tolerance = self.declare_parameter('max_reprojection_rms_px', 2.5).value
        skew_ms = self.declare_parameter('max_pair_skew_ms', 8.0).value
        self.tf_wait = self.declare_parameter('tf_wait_s', 0.8).value
        self.timeout = self.declare_parameter('capture_timeout_s', 7.0).value
        self.capture_root = Path(self.declare_parameter('capture_root', str(VIEWER_CAPTURE_ROOT)).value).expanduser()
        if (not 0 <= self.tag_id < 30 or not 0.005 <= self.edge <= 2
                or not 0 < self.edge_tolerance <= 0.5 or not 0 < self.pixel_tolerance <= 20
                or not 0 <= skew_ms <= 30 or not 0.1 <= self.tf_wait <= 3
                or not 2 <= self.timeout <= 45
                or not self.base_frame or not self.optical_frame or self.base_frame == self.optical_frame):
            raise ValueError('invalid board dimensions, thresholds, capture options or frame names')

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_16h5)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            parameters = cv2.aruco.DetectorParameters()
            parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detect_markers = cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers
        else:
            parameters = cv2.aruco.DetectorParameters_create()
            parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detect_markers = partial(cv2.aruco.detectMarkers, dictionary=dictionary, parameters=parameters)
        self.pub_camera = self.create_publisher(PoseStamped, 'board_pose_camera', 10)
        self.pub_base = self.create_publisher(PoseStamped, 'board_pose_base', 10)
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.condition = Condition()
        self.capture = None
        self.joint_history = deque(maxlen=1800)
        try:
            self.viewer = BoardViewer()
        except (OSError, ValueError, LookupError) as error:
            self.viewer = None
            self.get_logger().warning(f'VIEWER_UNAVAILABLE {error}')
        if self.viewer is not None:
            self.create_subscription(JointState, JOINT_TOPIC, self.joints, sensor_qos())
        self.capture_group = ReentrantCallbackGroup()
        self.capture_service = self.create_service(Trigger, 'capture', self.capture_request,
                                                   callback_group=self.capture_group)
        right_qos = sensor_qos(QoSReliabilityPolicy.BEST_EFFORT)
        self.pairer = StereoPairer(self, CompressedImage, ('left/image_rect', 'right/image_rect'),
                                   (sensor_qos(), right_qos), int(skew_ms * 1e6), self.stereo_pair)
        self.timer = self.create_timer(0.035, self.transform_capture)
        self.get_logger().info(f'BOARD_READY ID={self.tag_id} edge={self.edge} m '
                               f'frames={self.optical_frame}->{self.base_frame}')

    def inspect_tag(self, pixels):
        corners, ids, _ = self.detect_markers(pixels)
        matches = [] if ids is None else [index for index, tag_id in enumerate(ids.ravel()) if tag_id == self.tag_id]
        if len(matches) != 1:
            raise Rejected('TAG_NOT_FOUND' if not matches else 'TAG_ID_AMBIGUOUS')
        return corners[matches[0]].reshape(4, 2)

    def failure(self, capture, code, **metrics):
        reason = f'{code} {json.dumps(metrics, ensure_ascii=False)}'
        with self.condition:
            if self.capture is not capture:
                return
            capture.reason = reason
            self.condition.notify_all()
        self.get_logger().warning(reason)

    def stereo_pair(self, left, right):
        left_ns, right_ns = (stamp_ns(msg.header.stamp) for msg in (left, right))
        with self.condition:
            capture = self.capture
            if capture is None or capture.pair is not None or min(left_ns, right_ns) <= capture.after_ns:
                return
            capture.pair = (left, right)
        try:
            if left.header.frame_id != self.optical_frame:
                raise Rejected('LEFT_FRAME_MISMATCH', frame=left.header.frame_id, expected=self.optical_frame)
            images = tuple(mono(msg, self.calibration.size) for msg in (left, right))
            corners = tuple(self.inspect_tag(image) for image in images)
            with self.condition:
                if self.capture is not capture:
                    return
                capture.images, capture.corners = images, corners
            position, rotation, metrics = fit_board(self.calibration.projections, *corners, self.edge,
                                                    self.edge_tolerance, self.pixel_tolerance)
        except Rejected as error:
            self.failure(capture, error.code, **error.details)
            return
        except (cv2.error, np.linalg.LinAlgError) as error:
            self.failure(capture, 'VISION_ERROR', detail=str(error))
            return
        metrics.update(tag_id=self.tag_id, capture_stamp_ns=left_ns, right_stamp_ns=right_ns,
                       pair_skew_ms=abs(left_ns - right_ns) / 1e6)
        with self.condition:
            if self.capture is capture:
                capture.observation = Observation(left.header.stamp, time.monotonic(), position, rotation, metrics)
                self.pub_camera.publish(pose_message(left.header.stamp, self.optical_frame, position, rotation))

    def to_base(self, observation):
        when = Time.from_msg(observation.stamp)
        point, orientation = observation.position, observation.rotation
        source = self.optical_frame
        try:
            transform = self.tf.lookup_transform(self.base_frame, source, when)
        except TransformException:
            if not self.raw_frame:
                raise
            source = self.raw_frame
            transform = self.tf.lookup_transform(self.base_frame, source, when)
            to_raw = self.calibration.raw_to_rectified.T
            point, orientation = to_raw @ point, to_raw @ orientation
        q, t = transform.transform.rotation, transform.transform.translation
        translation = np.array([t.x, t.y, t.z])
        if not np.isfinite(translation).all():
            raise ValueError('invalid TF translation')
        rotation = rotation_matrix((q.x, q.y, q.z, q.w))
        return rotation @ point + translation, rotation @ orientation, source, translation, q

    def transform_capture(self):
        with self.condition:
            capture = self.capture
            if capture is None or capture.observation is None or capture.result is not None or capture.reason is not None:
                return
            observation = capture.observation
        try:
            position, rotation, source, translation, tf_q = self.to_base(observation)
        except (TransformException, ValueError) as error:
            if time.monotonic() - observation.arrival >= self.tf_wait:
                self.failure(capture, 'TF_UNAVAILABLE', target=self.base_frame, source=self.optical_frame,
                             stamp_ns=stamp_ns(observation.stamp), detail=str(error))
            return
        details = dict(observation.metrics, frame_id=self.base_frame, position_m=position.tolist(),
                       quaternion_xyzw=quaternion(rotation).tolist(), camera_frame=self.optical_frame,
                       camera_position_m=observation.position.tolist(),
                       camera_quaternion_xyzw=quaternion(observation.rotation).tolist(),
                       tf_source_frame=source, tf_translation_m=translation.tolist(),
                       tf_quaternion_xyzw=[tf_q.x, tf_q.y, tf_q.z, tf_q.w])
        with self.condition:
            if self.capture is not capture:
                return
            message = pose_message(observation.stamp, self.base_frame, position, rotation)
            self.pub_base.publish(message)
            capture.result = details
            self.condition.notify_all()
        self.get_logger().info(f'POSE_BASE {json.dumps(details)}')

    def capture_request(self, _request, response):
        with self.condition:
            if self.capture is not None:
                response.message = json.dumps({'status': 'BUSY'})
                return response
            started = max(self.get_clock().now().nanoseconds, *self.pairer.newest)
            capture = Capture(uuid.uuid4().hex[:12], started)
            self.capture = capture
            try:
                self.condition.wait_for(lambda: capture.result is not None or capture.reason is not None,
                                        timeout=self.timeout)
                if capture.result is None and capture.reason is None:
                    reason = 'WAITING_FOR_STEREO_PAIR' if capture.pair is None else 'PROCESSING_TIMEOUT'
                    capture.reason = reason
            finally:
                self.capture = None
        try:
            result = self.save_capture(capture)
        except (OSError, cv2.error) as error:
            response.message = json.dumps({'status': 'WRITE_FAILED', 'reason': str(error)})
            return response
        response.success = capture.result is not None
        response.message = json.dumps(result)
        return response

    def joints(self, message):
        timestamp = stamp_ns(message.header.stamp)
        if timestamp <= 0 or len(message.name) != len(message.position):
            return
        frame = {name: position for name, position in zip(message.name, message.position)
                 if name in self.viewer.joints and math.isfinite(position)}
        if frame:
            with self.condition:
                self.joint_history.append((timestamp, frame))

    def viewer_feedback(self, when):
        with self.condition:
            closest = min(self.joint_history, default=None, key=lambda sample: abs(sample[0] - when))
        if closest is None or abs(closest[0] - when) > 100_000_000:
            return None
        return {'stamp_ns': closest[0], 'skew_ms': abs(closest[0] - when) / 1e6,
                'position_rad': closest[1]}

    def save_capture(self, capture):
        directory = self.capture_root / capture.identifier
        directory.mkdir(parents=True, exist_ok=False)
        result = {'status': 'OK' if capture.result is not None else 'REJECTED', 'request_id': capture.identifier,
                  'output_dir': str(directory), 'request_after_ns': capture.after_ns, 'image_pairs': int(capture.pair is not None)}
        if capture.pair is not None:
            for side, image in zip(('left', 'right'), capture.pair):
                (directory / f'{side}_rectified.jpg').write_bytes(bytes(image.data))
            result['image_stamp_ns'] = [stamp_ns(message.header.stamp) for message in capture.pair]
        if capture.images is not None:
            for side, image, corners in zip(('left', 'right'), capture.images, capture.corners):
                path = directory / f'{side}_corners.png'
                if not cv2.imwrite(str(path), overlay(image, corners)):
                    raise OSError(f'could not write {path}')
        if capture.result is not None:
            result['pose'] = capture.result
        else:
            result['reason'] = capture.reason
        if self.viewer is not None:
            if capture.pair is not None:
                result['viewer_joint_feedback'] = self.viewer_feedback(result['image_stamp_ns'][0])
            try:
                result['viewer_html'] = str(self.viewer.export(directory, result))
                if self.capture_root.resolve() == VIEWER_CAPTURE_ROOT.resolve():
                    result['viewer_url'] = VIEWER_URL
            except (OSError, ValueError, cv2.error) as error:
                result['viewer_error'] = str(error)
                self.get_logger().warning(f'VIEWER_EXPORT_FAILED {error}')
        (directory / 'result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
        return result


def main():
    run_node(BoardDetector)

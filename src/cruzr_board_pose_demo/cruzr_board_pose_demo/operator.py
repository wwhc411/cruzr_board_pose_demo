import argparse
import fcntl
import importlib
import json
import math
import os
from pathlib import PurePosixPath
import shlex
import subprocess
import sys
import time

from .observation import DEFAULT_PITCH_RAD, HEAD_JOINT, JOINT_TOPIC, at_preset
from .viewer_address import VIEWER_CAPTURE_ROOT, VIEWER_URL


SERVICE = '/board_demo/capture'
HEAD_MODULE = 'cruzr_tray_dual_arm.head_observation'
INPUT_PARAMETERS = '/board_demo/board_stereo_input/get_parameters'


def capture_main():
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from std_srvs.srv import Trigger

    parser = argparse.ArgumentParser()
    parser.add_argument('--service', default=SERVICE)
    parser.add_argument('--timeout', type=float, default=22.0)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--expect-pitch', type=float)
    args = parser.parse_args()
    if not 1 <= args.timeout <= 60:
        parser.error('--timeout must be between 1 and 60 seconds')
    rclpy.init(args=[])
    node = rclpy.create_node('board_capture_client')
    try:
        if args.expect_pitch is not None:
            config = node.create_client(GetParameters, INPUT_PARAMETERS)
            if not config.wait_for_service(timeout_sec=4.0):
                raise RuntimeError('PC2 stereo input is unavailable')
            query = config.call_async(GetParameters.Request(names=['observation_pitch_rad']))
            rclpy.spin_until_future_complete(node, query, timeout_sec=5.0)
            settings = query.result() if query.done() else None
            if settings is None or len(settings.values) != 1:
                raise RuntimeError('could not read PC2 observation_pitch_rad')
            actual = settings.values[0].double_value
            if not math.isclose(actual, args.expect_pitch, abs_tol=1e-6):
                raise RuntimeError(f'PC1 preset {args.expect_pitch} differs from PC2 preset {actual} rad')
        client = node.create_client(Trigger, args.service)
        if not client.wait_for_service(timeout_sec=min(4.0, args.timeout)):
            raise RuntimeError(f'capture service is unavailable: {args.service}')
        if args.check:
            print(json.dumps({'status': 'READY', 'service': args.service}))
            return 0
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError('timed out waiting for PC2 capture response')
        reply = future.result()
        print(reply.message, flush=True)
        return 0 if reply.success else 1
    except (RuntimeError, KeyboardInterrupt) as error:
        print(json.dumps({'status': 'CAPTURE_FAILED', 'reason': str(error) or 'interrupted'}), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def remote_capture(args, check):
    script = 'set -e\nsource "$1"\nexec ros2 run cruzr_board_pose_demo capture_board "${@:2}"'
    command = ['bash', '-c', script, 'board-demo', args.pc2_env, '--service', args.service]
    if check:
        command.extend(['--check', '--expect-pitch', str(args.pitch)])
    result = subprocess.run([
        'ssh', '-T', '-p', str(args.pc2_port), '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
        '-o', 'ConnectTimeout=6', '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2',
        '--', args.pc2_host, shlex.join(command),
    ], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True, timeout=40, check=False)
    for line in result.stdout.splitlines():
        if not check and line.startswith('{'):
            payload = json.loads(line)
            directory = PurePosixPath(payload.get('output_dir', ''))
            if (payload.get('status') in ('OK', 'REJECTED') and directory.parent == VIEWER_CAPTURE_ROOT
                    and directory.name == payload.get('request_id')):
                payload.setdefault('viewer_url', VIEWER_URL)
                line = json.dumps(payload, ensure_ascii=False)
        print(line, flush=True)
    return result.returncode


def current_pitch():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    rclpy.init(args=[])
    node = rclpy.create_node('board_head_feedback')
    received = []

    def update(message):
        try:
            pitch = message.position[message.name.index(HEAD_JOINT)]
        except (ValueError, IndexError):
            return
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = node.get_clock().now().nanoseconds - stamp_ns
        if math.isfinite(pitch) and stamp_ns > 0 and -200_000_000 <= age_ns <= 800_000_000:
            received.append(pitch)

    node.create_subscription(JointState, JOINT_TOPIC, update, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 5.0
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.15)
        if not received:
            raise RuntimeError('no fresh head pitch feedback from /mc/whole_joint_states')
        return received[-1]
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def position_head(pitch):
    importlib.import_module(HEAD_MODULE)
    environment = dict(os.environ, RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='0')
    reached = subprocess.run([sys.executable, '-u', '-m', HEAD_MODULE, '--pitch', str(pitch)],
                             env=environment, stdout=subprocess.PIPE, text=True, timeout=40, check=False)
    print(reached.stdout, end='', flush=True)
    events = [json.loads(line) for line in reached.stdout.splitlines() if line.startswith('{')]
    reached_events = {'observation_reached', 'observation_already_reached'}
    if reached.returncode or not any(event.get('event') in reached_events for event in events):
        raise RuntimeError('head controller did not report the observation position')


def observe_once(args, execute):
    pitch = current_pitch()
    ready = at_preset(pitch, args.pitch)
    print(json.dumps({'status': 'HEAD_AT_PRESET' if ready else 'HEAD_OUTSIDE_PRESET',
                      'pitch_rad': pitch, 'preset_rad': args.pitch}), flush=True)
    if remote_capture(args, check=True):
        raise RuntimeError('PC2 capture preflight failed')
    if not execute:
        return 0
    if not ready:
        position_head(args.pitch)
    return remote_capture(args, check=False)


def observe_main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--pitch', type=float, default=DEFAULT_PITCH_RAD)
    parser.add_argument('--pc2-host', default=os.environ.get('BOARD_DEMO_PC2_HOST'),
                        help='SSH destination, such as user@vision-host')
    parser.add_argument('--pc2-port', type=int, default=os.environ.get('BOARD_DEMO_PC2_PORT', '22'))
    parser.add_argument('--pc2-env', default=os.environ.get('BOARD_DEMO_PC2_ENV'),
                        help='absolute path to the environment script on PC2')
    parser.add_argument('--service', default=SERVICE)
    parser.add_argument('--execute-head', action='store_true', help=argparse.SUPPRESS)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true')
    mode.add_argument('--site-confirmed', action='store_true')
    args = parser.parse_args()
    if not args.pc2_host:
        parser.error('--pc2-host or BOARD_DEMO_PC2_HOST is required')
    if not args.pc2_env or not PurePosixPath(args.pc2_env).is_absolute():
        parser.error('--pc2-env or BOARD_DEMO_PC2_ENV must specify an absolute path on PC2')
    if not 1 <= args.pc2_port <= 65535:
        parser.error('--pc2-port must be between 1 and 65535')
    if not -0.61 <= args.pitch <= -0.40:
        parser.error('--pitch must be in [-0.61, -0.40] radians')
    if args.execute_head and not args.site_confirmed:
        parser.error('--execute-head requires --site-confirmed after the instructor checks the site')
    try:
        if not args.site_confirmed:
            return observe_once(args, execute=False)
        with open('/tmp/cruzr_day2_board_observe.lock', 'a', encoding='ascii') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('another board observation is already active') from None
            return observe_once(args, execute=True)
    except (ImportError, OSError, RuntimeError, ValueError, subprocess.TimeoutExpired, KeyboardInterrupt) as error:
        print(json.dumps({'status': 'OBSERVATION_FAILED', 'reason': str(error) or 'interrupted'}), file=sys.stderr)
        return 1

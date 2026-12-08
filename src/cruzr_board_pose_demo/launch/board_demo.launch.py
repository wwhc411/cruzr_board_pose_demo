from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from cruzr_board_pose_demo.observation import DEFAULT_PITCH_RAD
from cruzr_board_pose_demo.viewer_address import VIEWER_CAPTURE_ROOT


PACKAGE = 'cruzr_board_pose_demo'


def generate_launch_description():
    share = FindPackageShare(PACKAGE)
    calibration = LaunchConfiguration('calibration')
    left_frame = LaunchConfiguration('left_frame')
    parameters = {
        'calibration_file': calibration,
        'rectified_width': ParameterValue(LaunchConfiguration('width'), value_type=int),
        'left_rectified_frame': left_frame,
    }
    return LaunchDescription([
        DeclareLaunchArgument('start_detector', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_stereo_input', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('namespace', default_value='board_demo'),
        DeclareLaunchArgument('pitch', default_value=str(DEFAULT_PITCH_RAD)),
        DeclareLaunchArgument('width', default_value='960'),
        DeclareLaunchArgument('left_frame', default_value='stereo_left_rectified_optical_frame'),
        DeclareLaunchArgument('raw_left_frame', default_value=''),
        DeclareLaunchArgument('calibration', description='Path to the OpenCV stereo calibration YAML'),
        DeclareLaunchArgument('capture_root', default_value=str(VIEWER_CAPTURE_ROOT)),
        Node(
            package=PACKAGE, executable='board_stereo_input', name='board_stereo_input',
            namespace='board_demo', condition=IfCondition(LaunchConfiguration('start_stereo_input')),
            parameters=[parameters, {
                'observation_pitch_rad': ParameterValue(LaunchConfiguration('pitch'), value_type=float),
            }], output='screen',
        ),
        Node(
            package=PACKAGE, executable='board_detector', name='board_detector_node',
            condition=IfCondition(LaunchConfiguration('start_detector')),
            namespace=LaunchConfiguration('namespace'),
            parameters=[PathJoinSubstitution([share, 'config', 'board.yaml']), parameters, {
                'left_raw_optical_frame': ParameterValue(LaunchConfiguration('raw_left_frame'), value_type=str),
                'capture_root': ParameterValue(LaunchConfiguration('capture_root'), value_type=str),
            }],
            remappings=[
                ('left/image_rect', '/board_demo/input/left/image_rect'),
                ('right/image_rect', '/board_demo/input/right/image_rect'),
            ],
            output='screen',
        ),
    ])

from glob import glob
from setuptools import setup


PACKAGE = 'cruzr_board_pose_demo'

setup(
    name=PACKAGE,
    version='1.3.0',
    packages=[PACKAGE],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/launch', glob('launch/*.launch.py')),
        (f'share/{PACKAGE}/config', glob('config/*')),
        (f'share/{PACKAGE}/viewer', glob('viewer/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Robotics Training',
    maintainer_email='training@example.org',
    description='Cruzr S2 stereo calibration board localization and diagnostics lab',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        f'board_detector = {PACKAGE}.detector:main',
        f'board_stereo_input = {PACKAGE}.live:main',
        f'capture_board = {PACKAGE}.operator:capture_main',
        f'observe_board = {PACKAGE}.operator:observe_main',
        f'render_board_viewer = {PACKAGE}.viewer:main',
        f'board_view_server = {PACKAGE}.viewer_http:main',
    ]},
)

import os
from pathlib import Path


VIEWER_BIND = os.environ.get('BOARD_DEMO_VIEWER_BIND', '127.0.0.1')
VIEWER_PORT = int(os.environ.get('BOARD_DEMO_VIEWER_PORT', '8766'))
VIEWER_URL = os.environ.get('BOARD_DEMO_VIEWER_URL', f'http://{VIEWER_BIND}:{VIEWER_PORT}/')
VIEWER_CAPTURE_ROOT = Path(os.environ.get(
    'BOARD_DEMO_CAPTURE_ROOT', '~/ros2_training/day2_board/captures')).expanduser()

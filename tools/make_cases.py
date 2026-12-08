#!/usr/bin/env python3
"""Materialize each classroom case and its repair patch from an unchanged standard tree."""

import argparse
import difflib
from pathlib import Path
import shutil


PACKAGE = 'cruzr_board_pose_demo'
LAUNCH = 'launch/board_demo.launch.py'
PARAMS = 'config/board.yaml'
DETECTOR = f'{PACKAGE}/detector.py'
DIFFERENCES = {
    'F01': (LAUNCH, "DeclareLaunchArgument('start_detector', default_value='true'",
            "DeclareLaunchArgument('start_detector', default_value='false'"),
    'F02': (LAUNCH, "('right/image_rect', '/board_demo/input/right/image_rect')",
            "('right/image_rect', '/board_demo/input/right/image_raw')"),
    'F03': (DETECTOR, 'right_qos = sensor_qos(QoSReliabilityPolicy.BEST_EFFORT)',
            'right_qos = sensor_qos(QoSReliabilityPolicy.RELIABLE)'),
    'F04': (PARAMS, 'tag_size_m: 0.112', 'tag_size_m: 0.0112'),
    'F05': (PARAMS, 'base_frame: base_link', 'base_frame: base_link_lab'),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('standard', type=Path)
    parser.add_argument('cases', type=Path)
    parser.add_argument('repairs', type=Path)
    args = parser.parse_args()
    args.cases.mkdir(parents=True, exist_ok=False)
    args.repairs.mkdir(parents=True, exist_ok=False)
    for case, (relative, expected, broken) in DIFFERENCES.items():
        output = args.cases / case / PACKAGE
        shutil.copytree(args.standard, output, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        text = (args.standard / relative).read_text(encoding='utf-8')
        if text.count(expected) != 1:
            raise ValueError(f'{case}: expected exactly one patch location in {relative}')
        faulty = text.replace(expected, broken)
        (output / relative).write_text(faulty, encoding='utf-8', newline='\n')
        patch = ''.join(difflib.unified_diff(faulty.splitlines(keepends=True), text.splitlines(keepends=True),
                                             fromfile=f'a/{relative}', tofile=f'b/{relative}'))
        (args.repairs / f'{case}.patch').write_text(patch, encoding='utf-8', newline='\n')


if __name__ == '__main__':
    main()

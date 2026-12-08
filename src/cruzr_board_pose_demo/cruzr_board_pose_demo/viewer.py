import argparse
import base64
import html
import json
import os
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
import cv2

from .scene_state import scene_matrices


THREE_SYMBOLS = '''Scene Color Fog PerspectiveCamera WebGLRenderer Vector3 Mesh PlaneGeometry
MeshStandardMaterial MeshBasicMaterial GridHelper HemisphereLight DirectionalLight BufferGeometry
BufferAttribute BoxGeometry Group ArrowHelper TextureLoader DoubleSide SRGBColorSpace'''.split()


def read_text(path):
    return path.read_text(encoding='utf-8')


def data_uri(data, mime):
    return 'data:' + mime + ';base64,' + base64.b64encode(data).decode('ascii')


def script_text(source):
    return re.sub(r'</script', r'<\\/script', source, flags=re.IGNORECASE)


def vendor_script(path):
    three = read_text(path / 'three.module.js')
    three_code, split, _ = three.rpartition('\nexport {')
    if not split:
        raise ValueError('unexpected Three.js export format')
    controls = read_text(path / 'OrbitControls.js')
    imported = re.match(r"import\s*\{([^}]+)\}\s*from\s*['\"]three['\"];", controls)
    if imported is None:
        raise ValueError('unexpected OrbitControls import format')
    imports = imported[1].split(',')
    symbols = sorted(set(THREE_SYMBOLS + [name.strip() for name in imports if name.strip()]))
    controls_body = controls[imported.end():]
    controls_code, split, _ = controls_body.rpartition('export { OrbitControls };')
    if not split:
        raise ValueError('unexpected OrbitControls export format')
    return (f'const THREE = (()=>{{\n{three_code}\nreturn {{{", ".join(symbols)}}};\n}})();\n'
            f'const OrbitControls = (()=>{{\nconst {{{imported[1]}}} = THREE;\n{controls_code}\n'
            'return OrbitControls;\n})();')


def photo_data(directory, side):
    files = {'rectified': (f'{side}_rectified.jpg', 'image/jpeg'),
             'overlay': (f'{side}_corners.png', 'image/png')}
    images = {}
    for name, (filename, mime) in files.items():
        path = directory / filename
        if path.is_file():
            images[name] = data_uri(path.read_bytes(), mime)
    return images


def marker_data(pose):
    if not pose or 'tag_id' not in pose:
        return None
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_16h5)
    draw_marker = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    marker = draw_marker(dictionary, pose['tag_id'], 256)
    ok, encoded = cv2.imencode('.png', marker)
    return data_uri(encoded.tobytes(), 'image/png') if ok else None


class BoardViewer:
    def __init__(self, resources=None):
        directory = resources or Path(get_package_share_directory('cruzr_board_pose_demo')) / 'viewer'
        asset_override = os.environ.get('BOARD_DEMO_VIEWER_ASSETS')
        assets = Path(asset_override).expanduser() if asset_override else directory
        self.scene = json.loads(read_text(assets / 'scene.json'))
        self.joints = set(self.scene['feedback_joints'])
        self.template = read_text(directory / 'index.html')
        meshes = (assets / 'meshes.bin.gz').read_bytes() if any('mesh' in item for item in self.scene['objects']) else b''
        self.static = {'MESHES': base64.b64encode(meshes).decode('ascii'),
                       'LICENSE': html.escape(read_text(directory / 'THREE-LICENSE.txt')),
                       'VENDOR': script_text(vendor_script(directory)),
                       'APP': script_text(read_text(directory / 'app.mjs'))}

    def export(self, directory, result):
        snapshot = result.get('viewer_joint_feedback') or {}
        positions = snapshot.get('position_rad', {})
        model = {key: self.scene[key] for key in ('objects', 'base_origin_world_m', 'table_top_world_m')}
        model['matrices'] = scene_matrices(self.scene, positions)
        payload = {'result': result, 'assets': model, 'marker': marker_data(result.get('pose')),
                   'images': {side: photo_data(directory, side) for side in ('left', 'right')},
                   'feedback': {'stamp_ns': snapshot.get('stamp_ns'), 'skew_ms': snapshot.get('skew_ms'),
                                'count': len(positions)}}
        data = json.dumps(payload, ensure_ascii=False, separators=(',', ':'), allow_nan=False).replace('<', '\\u003c')
        substitutions = {**self.static, 'DATA': data}
        page = re.sub(r'@@([A-Z]+)@@', lambda match: substitutions[match[1]], self.template)
        target = directory / 'view.html'
        temporary = target.with_suffix('.html.tmp')
        temporary.write_text(page, encoding='utf-8')
        temporary.replace(target)
        return target


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('capture_directory', type=Path)
    args = parser.parse_args()
    path = args.capture_directory.expanduser().resolve(strict=True)
    result = json.loads(read_text(path / 'result.json'))
    print(BoardViewer().export(path, result))

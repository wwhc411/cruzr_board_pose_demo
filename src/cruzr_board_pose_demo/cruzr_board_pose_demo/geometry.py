from dataclasses import dataclass
import math

import cv2
import numpy as np


class Rejected(ValueError):
    def __init__(self, code, **details):
        self.code = code
        self.details = details
        super().__init__(code)


@dataclass(frozen=True)
class Calibration:
    size: tuple
    projections: tuple
    raw_to_rectified: np.ndarray


def load_calibration(path, output_width):
    store = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not store.isOpened():
        raise ValueError(f'cannot read stereo calibration: {path}')
    try:
        values = {name: store.getNode(name).mat() for name in ('size', 'P1', 'P2', 'R1')}
    finally:
        store.release()
    if any(value is None or not np.isfinite(value).all() for value in values.values()):
        raise ValueError('calibration needs finite size, P1, P2 and R1 entries')
    input_width, input_height = map(int, values['size'].ravel())
    if not 320 <= output_width <= input_width or input_height < 240:
        raise ValueError('invalid rectification input or output size')
    height = round(input_height * output_width / input_width)
    scale = np.diag([output_width / input_width, height / input_height, 1.0])
    p1, p2 = (scale @ values[key] for key in ('P1', 'P2'))

    p1[:, 3] /= 1000.0
    p2[:, 3] /= 1000.0
    if (not np.allclose(p1[:, 3], 0.0) or p2[0, 0] <= 0
            or not 0.045 < -p2[0, 3] / p2[0, 0] < 0.080
            or not np.allclose(p2[1:, 3], 0.0)):
        raise ValueError('expected a rectified Cruzr S2 pair with a left-origin metric baseline')
    rotation = values['R1']
    if (rotation.shape != (3, 3) or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5)):
        raise ValueError('invalid left rectification rotation')
    return Calibration((output_width, height), (p1, p2), rotation)


def board_corners(edge):


    return edge / 2 * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])


def project(projection, points):
    pixels = np.column_stack((points, np.ones(len(points)))) @ projection.T
    if np.any(pixels[:, 2] <= 0):
        raise Rejected('NONPOSITIVE_DEPTH')
    return pixels[:, :2] / pixels[:, 2, None]


def fit_board(projections, left, right, edge, edge_tolerance, pixel_tolerance):
    pixels = tuple(np.asarray(corners, dtype=np.float64).reshape(4, 2) for corners in (left, right))
    if not all(np.isfinite(corners).all() for corners in pixels):
        raise Rejected('INVALID_CORNERS')
    homogeneous = cv2.triangulatePoints(*projections, pixels[0].T, pixels[1].T)
    if not np.isfinite(homogeneous).all() or np.any(abs(homogeneous[3]) < 1e-10):
        raise Rejected('DEGENERATE_TRIANGULATION')
    points = (homogeneous[:3] / homogeneous[3]).T
    for projection in projections:
        project(projection, points)
    sides = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
    metrics = {'measured_edges_m': sides.tolist(), 'expected_edge_m': edge}
    if np.max(abs(sides / edge - 1.0)) > edge_tolerance:
        raise Rejected('TAG_SIZE_MISMATCH', **metrics)

    center = points.mean(axis=0)
    model = board_corners(edge)
    u, singular, vt = np.linalg.svd(model.T @ (points - center))
    if singular[1] < edge * edge * 0.1:
        raise Rejected('DEGENERATE_BOARD', **metrics)
    reflection = np.diag([1.0, 1.0, np.linalg.det(vt.T @ u.T)])
    rotation = vt.T @ reflection @ u.T
    fitted = model @ rotation.T + center
    differences = [project(p, fitted) - xy for p, xy in zip(projections, pixels)]
    rms = float(np.sqrt(np.mean(np.sum(np.square(differences), axis=2))))
    metrics['reprojection_rms_px'] = rms
    if rms > pixel_tolerance:
        raise Rejected('REPROJECTION_ERROR', **metrics)
    return center, rotation, metrics


def quaternion(rotation):
    vector = cv2.Rodrigues(rotation)[0].ravel()
    angle = np.linalg.norm(vector)
    xyz = vector * (0.5 if angle < 1e-10 else math.sin(angle / 2) / angle)
    return np.append(xyz, math.cos(angle / 2))


def rotation_matrix(q):
    q = np.array(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-10:
        raise ValueError('invalid TF quaternion')
    q /= norm
    sine = np.linalg.norm(q[:3])
    vector = 2 * q[:3] if sine < 1e-10 else 2 * math.atan2(sine, q[3]) / sine * q[:3]
    return cv2.Rodrigues(vector)[0]

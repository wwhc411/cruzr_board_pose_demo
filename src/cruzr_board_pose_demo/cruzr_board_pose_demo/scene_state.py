import math

import numpy as np


def quaternion_matrix(wxyz):
    w, x, y, z = wxyz
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def axis_rotation(axis, angle):
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def scene_matrices(scene, feedback):
    body_matrices = {-1: np.eye(4)}
    for body in scene['bodies']:
        local = np.eye(4)
        local[:3, :3] = quaternion_matrix(body['quat'])
        local[:3, 3] = body['pos']
        for joint in body['joints']:
            value = feedback.get(joint['name'], joint['home']) if joint['feedback'] else joint['home']
            delta = value - joint['zero']
            axis = np.asarray(joint['axis'])
            rotation = local[:3, :3]
            if joint['type'] == 'slide':
                local[:3, 3] += rotation @ (axis * delta)
                continue
            anchor = np.asarray(joint['pos'])
            updated = rotation @ axis_rotation(axis, delta)
            local[:3, 3] += (rotation - updated) @ anchor
            local[:3, :3] = updated
        body_matrices[body['id']] = body_matrices[body['parent']] @ local
    matrices = []
    for item in scene['objects']:
        geom = np.eye(4)
        geom[:3, :3] = quaternion_matrix(item['quat'])
        geom[:3, 3] = item['pos']
        matrices.append((body_matrices[item['body']] @ geom).ravel().tolist())
    return matrices

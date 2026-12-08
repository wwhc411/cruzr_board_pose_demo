DEFAULT_PITCH_RAD = -0.58
PITCH_TOLERANCE_RAD = 0.025
HEAD_JOINT = 'head_pitch_joint'
JOINT_TOPIC = '/mc/whole_joint_states'


def at_preset(pitch, target):
    return abs(pitch - target) <= PITCH_TOLERANCE_RAD

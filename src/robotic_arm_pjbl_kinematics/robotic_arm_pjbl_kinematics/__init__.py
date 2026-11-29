"""
Kinematika Robotic Arm PjBL (forward dan inverse kinematics).

Contoh:
    from robotic_arm_pjbl_kinematics import (forward_kinematics, inverse_kinematics,
                                             load_robot_chain)
    chain = load_robot_chain()
    T = forward_kinematics(chain, [0.0, 0.0, 0.0, 0.0])   # pose TCP 4x4
    result = inverse_kinematics(chain, T[:3, 3])         # result.q, result.success
"""

from .forward_kinematics import forward_kinematics, joint_frames, tcp_pitch
from .inverse_kinematics import IKResult, inverse_kinematics, wrap_angle
from .robot_model import (ArmJoint, joint_limits, KinematicChain, load_chain,
                          load_robot_chain, load_robot_urdf)

__all__ = [
    'ArmJoint',
    'IKResult',
    'KinematicChain',
    'forward_kinematics',
    'inverse_kinematics',
    'joint_frames',
    'joint_limits',
    'load_chain',
    'load_robot_chain',
    'load_robot_urdf',
    'tcp_pitch',
    'wrap_angle',
]

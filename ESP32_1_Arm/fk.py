# fk.py - SO-101 forward kinematics in plain Python (MicroPython-safe, no numpy).
# Joint origins copied from TheRobotStudio SO-ARM100 Simulation/SO101/so101_new_calib.urdf
# (sha256 3a65d2d3...022c), the same URDF the MotionBlur research repo uses. Every joint
# turns about its local z axis. Angles follow LeRobot use_degrees: 0 = middle of the
# calibrated range:  deg = (raw - (range_min + range_max) / 2) * 360 / 4095

import math

# (xyz, rpy) of each revolute joint's origin, base_link -> gripper_link
_JOINTS = (
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),           # shoulder_pan
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.0)),                     # shoulder_lift
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),           # elbow_flex
    ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),            # wrist_flex
    ((5.55112e-17, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),                   # wrist_roll
)

# Tracked point in gripper_link: Mighty's IMU-package centre from the CAD mount estimate
# (mighty_mount_cad_estimate_upside_down.json, imu_package_bbox_center_in_gripper_m).
P_GRIPPER_M = (-0.006399999981469705, -0.07217587410238618, -0.0029237981478638262)


def _rpy(r, p, y):
    """URDF fixed-axis roll-pitch-yaw: R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


_FIXED = tuple((xyz, _rpy(*rpy)) for xyz, rpy in _JOINTS)


def _mm(a, b):
    return tuple(tuple(a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3)) for i in range(3))


def _mv(a, v):
    return (a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
            a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
            a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2])


def raw_to_deg(raw, rmin, rmax):
    return (raw - (rmin + rmax) / 2) * 360 / 4095


def base_gripper(q_deg):
    """(R, t) of gripper_link in base_link for the 5 arm joint angles in degrees."""
    R = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    t = (0.0, 0.0, 0.0)
    for (xyz, Rf), q in zip(_FIXED, q_deg):
        o = _mv(R, xyz)
        t = (t[0] + o[0], t[1] + o[1], t[2] + o[2])
        c, s = math.cos(math.radians(q)), math.sin(math.radians(q))
        R = _mm(_mm(R, Rf), ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)))
    return R, t


def tracked_point(q_deg):
    """Mighty's tracked point in base_link (m), for the 5 arm joint angles in degrees."""
    R, t = base_gripper(q_deg)
    p = _mv(R, P_GRIPPER_M)
    return (p[0] + t[0], p[1] + t[1], p[2] + t[2])

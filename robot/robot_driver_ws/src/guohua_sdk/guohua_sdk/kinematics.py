"""Measured Guohua 7-axis standard-DH model, in SI units.

This module computes arm-base -> flange only. It does not issue motion or
assume a mounting transform from the robot body to either arm base.
"""
from __future__ import annotations

import math


# theta offset [deg], d [mm], a [mm], alpha [deg], read on 2026-10-03.
DH = {
    'left': ((90, 87, 0, -90), (-90, 0, 0, 90), (90, -280, -20, 90),
             (0, 0, 20, -90), (0, -213, 0, 90), (90, 0, -55, -90),
             (-90, 0, 0, 90)),
    'right': ((90, -87, 0, 90), (90, 0, 0, -90), (90, -280, -20, 90),
              (0, 0, 20, -90), (0, -213, 0, 90), (90, 0, -55, -90),
              (-90, 0, 0, 90)),
}


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def _identity():
    return [[1., 0., 0., 0.], [0., 1., 0., 0.],
            [0., 0., 1., 0.], [0., 0., 0., 1.]]


def _step(theta, d, a, alpha):
    c, s = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [[c, -s * ca, s * sa, a * c],
            [s, c * ca, -c * sa, a * s],
            [0., sa, ca, d], [0., 0., 0., 1.]]


def fk(arm: str, joints_rad) -> list[list[float]]:
    """Return homogeneous transform from arm base to axis-7 DH frame."""
    if arm not in DH:
        raise ValueError('arm must be left or right')
    joints = tuple(float(q) for q in joints_rad)
    if len(joints) != 7 or not all(math.isfinite(q) for q in joints):
        raise ValueError('expected seven finite joint angles in radians')
    transform = _identity()
    for q, (offset, d, a, alpha) in zip(joints, DH[arm]):
        transform = _mul(transform, _step(q + math.radians(offset), d / 1000.,
                                          a / 1000., math.radians(alpha)))
    return transform


def frames(arm: str, joints_rad):
    """Yield each DH frame transform relative to its predecessor."""
    if arm not in DH:
        raise ValueError('arm must be left or right')
    joints = tuple(float(q) for q in joints_rad)
    if len(joints) != 7 or not all(math.isfinite(q) for q in joints):
        raise ValueError('expected seven finite joint angles in radians')
    for q, (offset, d, a, alpha) in zip(joints, DH[arm]):
        yield _step(q + math.radians(offset), d / 1000., a / 1000., math.radians(alpha))


def quaternion(matrix):
    """Return normalized (x,y,z,w) from a rotation matrix."""
    m = matrix
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.) * 2.
        q = ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
             (m[1][0] - m[0][1]) / s, .25 * s)
    else:
        i = max(range(3), key=lambda k: m[k][k])
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(max(0., 1. + m[i][i] - m[j][j] - m[k][k])) * 2.
        values = [0., 0., 0., 0.]
        values[i] = .25 * s
        values[j] = (m[j][i] + m[i][j]) / s
        values[k] = (m[k][i] + m[i][k]) / s
        values[3] = (m[k][j] - m[j][k]) / s
        q = tuple(values)
    norm = math.sqrt(sum(v * v for v in q))
    return tuple(v / norm for v in q)


def _orientation_error(current, target):
    # Rotation taking current orientation to target, expressed in arm base.
    relative = [[sum(target[i][k] * current[j][k] for k in range(3))
                 for j in range(3)] for i in range(3)]
    x = relative[2][1] - relative[1][2]
    y = relative[0][2] - relative[2][0]
    z = relative[1][0] - relative[0][1]
    sine = math.sqrt(x*x + y*y + z*z) / 2.
    cosine = max(-1., min(1., (sum(relative[i][i] for i in range(3)) - 1.) / 2.))
    angle = math.atan2(sine, cosine)
    if sine < 1e-10:
        if cosine > 0:
            return [0., 0., 0.]
        # Half-turn: pick a stable axis from the diagonal.
        i = max(range(3), key=lambda k: relative[k][k])
        axis = [0., 0., 0.]
        axis[i] = math.sqrt(max(0., (relative[i][i] + 1.) / 2.))
        if axis[i] < 1e-10:
            return [math.pi, 0., 0.]
        for j in range(3):
            if j != i:
                axis[j] = (relative[j][i] + relative[i][j]) / (4. * axis[i])
        return [angle * v for v in axis]
    return [angle * v / (2. * sine) for v in (x, y, z)]


def _solve(matrix, vector):
    """6x6 Gaussian elimination with partial pivoting."""
    a = [list(row) + [float(v)] for row, v in zip(matrix, vector)]
    for col in range(6):
        pivot = max(range(col, 6), key=lambda row: abs(a[row][col]))
        if abs(a[pivot][col]) < 1e-14:
            raise ValueError('singular IK normal matrix')
        a[col], a[pivot] = a[pivot], a[col]
        scale = a[col][col]
        for j in range(col, 7):
            a[col][j] /= scale
        for row in range(6):
            if row == col:
                continue
            factor = a[row][col]
            for j in range(col, 7):
                a[row][j] -= factor * a[col][j]
    return [a[i][6] for i in range(6)]


def _jacobian(arm, joints):
    transform = _identity()
    columns = []
    for q, (offset, d, a, alpha) in zip(joints, DH[arm]):
        axis = [transform[i][2] for i in range(3)]
        origin = [transform[i][3] + d / 1000. * axis[i] for i in range(3)]
        columns.append((axis, origin))
        transform = _mul(transform, _step(q + math.radians(offset), d / 1000.,
                                          a / 1000., math.radians(alpha)))
    tip = [transform[i][3] for i in range(3)]
    jac = [[0.] * 7 for _ in range(6)]
    for k, (axis, origin) in enumerate(columns):
        r = [tip[i] - origin[i] for i in range(3)]
        linear = (axis[1]*r[2]-axis[2]*r[1],
                  axis[2]*r[0]-axis[0]*r[2],
                  axis[0]*r[1]-axis[1]*r[0])
        for i in range(3):
            jac[i][k] = linear[i]
            jac[i+3][k] = axis[i]
    return transform, jac


def ik(arm: str, target, seed_rad, *, max_iterations=200):
    """Compute a local 7-DOF solution near seed; never command the robot.

    Returns (solution_rad, position_error_m, orientation_error_rad, converged).
    Controller limit table is inconsistent with live joint 7, so no hardware
    limit enforcement is implied. Caller must reject solutions for motion.
    """
    if arm not in DH:
        raise ValueError('arm must be left or right')
    joints = [float(q) for q in seed_rad]
    if len(joints) != 7 or not all(math.isfinite(q) for q in joints):
        raise ValueError('expected seven finite seed angles in radians')
    if len(target) != 4 or any(len(row) != 4 for row in target):
        raise ValueError('target must be a 4x4 homogeneous transform')
    if not all(math.isfinite(float(v)) for row in target for v in row):
        raise ValueError('target has non-finite values')
    for _ in range(max_iterations):
        current, jac = _jacobian(arm, joints)
        position_error = [target[i][3] - current[i][3] for i in range(3)]
        rotation_error = _orientation_error(current, target)
        pos_norm = math.sqrt(sum(v*v for v in position_error))
        rot_norm = math.sqrt(sum(v*v for v in rotation_error))
        if pos_norm < 0.0001 and rot_norm < 0.001:
            return joints, pos_norm, rot_norm, True
        error = position_error + rotation_error
        damping = .03
        normal = [[sum(jac[i][k] * jac[j][k] for k in range(7)) +
                   (damping*damping if i == j else 0.) for j in range(6)]
                  for i in range(6)]
        weights = _solve(normal, error)
        delta = [sum(jac[i][k] * weights[i] for i in range(6)) for k in range(7)]
        scale = min(1., .2 / max(abs(v) for v in delta)) if any(delta) else 1.
        joints = [q + scale * dq for q, dq in zip(joints, delta)]
    current = fk(arm, joints)
    pos_norm = math.sqrt(sum((target[i][3]-current[i][3])**2 for i in range(3)))
    rot_norm = math.sqrt(sum(v*v for v in _orientation_error(current, target)))
    return joints, pos_norm, rot_norm, False

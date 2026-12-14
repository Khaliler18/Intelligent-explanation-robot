"""kinematics.py 的单元测试。

这个模块是纯数学（标准 DH + 阻尼最小二乘 IK），不依赖 rclpy，
因此可以脱离 ROS 直接跑：

    python3 -m pytest test/test_kinematics.py -v

覆盖的原则
----------
* 只断言**不变量**（结构、正交性、行列式、往返一致性），不写死魔法数字，
  避免 DH 参数微调后测试无意义地失败。
* 明确覆盖错误路径（非法臂、维度不对、非有限值），这些是现场最容易踩的。
* 明确覆盖 ``ik`` 的「不收敛」路径：它必须返回 converged=False 而**不是抛异常**，
  因为调用方要靠这个标志决定是否拒绝下发运动。
"""
import math

import pytest

from guohua_sdk import kinematics

ARMS = ('left', 'right')
ZERO7 = (0.0,) * 7
# 一个有代表性、又不极端的姿态（弧度）
POSE7 = (0.10, -0.25, 0.30, -0.15, 0.20, 0.05, -0.10)


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def ident():
    return [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


# --------------------------------------------------------------------- fk
@pytest.mark.parametrize('arm', ARMS)
def test_fk_returns_homogeneous_transform(arm):
    m = kinematics.fk(arm, POSE7)
    assert len(m) == 4 and all(len(row) == 4 for row in m)
    assert m[3] == pytest.approx([0.0, 0.0, 0.0, 1.0])


@pytest.mark.parametrize('arm', ARMS)
def test_fk_rotation_is_a_proper_orthonormal_basis(arm):
    m = kinematics.fk(arm, POSE7)
    r = [row[:3] for row in m[:3]]
    # R^T R = I
    for i in range(3):
        for j in range(3):
            dot = sum(r[k][i] * r[k][j] for k in range(3))
            assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-9)
    # det(R) = +1（不是镜像）
    det = (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
           - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
           + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))
    assert det == pytest.approx(1.0, abs=1e-9)


@pytest.mark.parametrize('arm', ARMS)
def test_fk_is_deterministic(arm):
    assert kinematics.fk(arm, POSE7) == kinematics.fk(arm, POSE7)


def test_fk_left_and_right_differ():
    """左右臂 DH 的 theta offset 不同，同一组关节角不应得出同一结果。"""
    left = kinematics.fk('left', POSE7)
    right = kinematics.fk('right', POSE7)
    assert left != right


def test_fk_rejects_unknown_arm():
    with pytest.raises(ValueError):
        kinematics.fk('middle', POSE7)


def test_fk_rejects_wrong_joint_count():
    with pytest.raises(ValueError):
        kinematics.fk('left', (0.0,) * 6)
    with pytest.raises(ValueError):
        kinematics.fk('left', (0.0,) * 8)


def test_fk_rejects_non_finite_joint():
    for bad in (math.nan, math.inf):
        joints = list(POSE7)
        joints[3] = bad
        with pytest.raises(ValueError):
            kinematics.fk('left', joints)


# ------------------------------------------------------------------ frames
@pytest.mark.parametrize('arm', ARMS)
def test_frames_product_equals_fk(arm):
    """7 个相邻 DH 变换连乘，必须等于 fk 的结果。"""
    product = ident()
    steps = list(kinematics.frames(arm, POSE7))
    assert len(steps) == 7
    for step in steps:
        product = matmul(product, step)
    expected = kinematics.fk(arm, POSE7)
    for i in range(4):
        assert product[i] == pytest.approx(expected[i], abs=1e-12)


def test_frames_rejects_unknown_arm():
    with pytest.raises(ValueError):
        list(kinematics.frames('middle', POSE7))


# -------------------------------------------------------------- quaternion
def test_quaternion_of_identity():
    x, y, z, w = kinematics.quaternion(ident())
    assert (x, y, z) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert abs(w) == pytest.approx(1.0, abs=1e-12)


def test_quaternion_of_quarter_turn_about_z():
    c, s = 0.0, 1.0
    half = math.pi / 4.0
    rot = [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0],
           [0.0, 0.0, 0.0, 1.0]]
    x, y, z, w = kinematics.quaternion(rot)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert z == pytest.approx(math.sin(half), abs=1e-9)
    assert w == pytest.approx(math.cos(half), abs=1e-9)


@pytest.mark.parametrize('arm', ARMS)
def test_quaternion_of_fk_rotation_is_unit(arm):
    q = kinematics.quaternion(kinematics.fk(arm, POSE7))
    assert len(q) == 4
    assert math.sqrt(sum(v * v for v in q)) == pytest.approx(1.0, abs=1e-9)


# ----------------------------------------------------------------------- ik
@pytest.mark.parametrize('arm', ARMS)
def test_ik_round_trip_recovers_seed(arm):
    """以 fk(q) 为目标、以 q 为种子，应当立刻收敛且误差为零。"""
    target = kinematics.fk(arm, POSE7)
    joints, pos_err, rot_err, converged = kinematics.ik(arm, target, POSE7)
    assert converged is True
    assert pos_err == pytest.approx(0.0, abs=1e-6)
    assert rot_err == pytest.approx(0.0, abs=1e-6)
    assert joints == pytest.approx(list(POSE7), abs=1e-9)


@pytest.mark.parametrize('arm', ARMS)
def test_ik_from_zero_seed_still_converges_on_reachable_target(arm):
    """从零姿态出发解同一个目标，允许停在相近解上，但必须收敛。"""
    target = kinematics.fk(arm, POSE7)
    joints, pos_err, rot_err, converged = kinematics.ik(arm, target, ZERO7)
    assert converged is True
    assert len(joints) == 7
    reached = kinematics.fk(arm, joints)
    for i in range(3):
        assert reached[i][3] == pytest.approx(target[i][3], abs=1e-3)


@pytest.mark.parametrize('arm', ARMS)
def test_ik_reports_failure_without_raising_on_unreachable_target(arm):
    """不可达目标必须返回 converged=False，而不是抛异常。

    调用方依赖这个标志拒绝下发运动；抛异常会绕过该判断。
    """
    far = ident()
    far[0][3] = 50.0     # 50 m 远，远超 7 轴臂的工作空间
    joint_seed = list(POSE7)
    joints, pos_err, rot_err, converged = kinematics.ik(arm, far, joint_seed, max_iterations=20)
    assert converged is False
    assert pos_err > 0.0
    assert len(joints) == 7


def test_ik_rejects_bad_arm():
    with pytest.raises(ValueError):
        kinematics.ik('middle', ident(), POSE7)


def test_ik_rejects_bad_seed():
    with pytest.raises(ValueError):
        kinematics.ik('left', ident(), (0.0,) * 6)
    bad = list(POSE7)
    bad[0] = math.nan
    with pytest.raises(ValueError):
        kinematics.ik('left', ident(), bad)


def test_ik_rejects_bad_target_shape():
    with pytest.raises(ValueError):
        kinematics.ik('left', [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], POSE7)
    with pytest.raises(ValueError):
        kinematics.ik('left', [[1.0] * 3] * 4, POSE7)


def test_ik_rejects_non_finite_target():
    bad = ident()
    bad[0][3] = math.nan
    with pytest.raises(ValueError):
        kinematics.ik('left', bad, POSE7)


# -------------------------------------------------------------------- 内部
def test_solve_raises_on_singular_matrix():
    """6x6 消元遇到奇异矩阵必须显式报错，不能返回垃圾解。"""
    singular = [[1.0] * 6 for _ in range(6)]
    with pytest.raises(ValueError):
        kinematics._solve(singular, [1.0] * 6)


def test_solve_solves_a_diagonal_system():
    matrix = [[3.0 if i == j else 0.0 for j in range(6)] for i in range(6)]
    assert kinematics._solve(matrix, [3.0] * 6) == pytest.approx([1.0] * 6, abs=1e-12)

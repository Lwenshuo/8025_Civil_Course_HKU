import math

from civil_digital_twin.kinematics.planar_2link import Planar2Link


def test_fk_ik_roundtrip():
    arm = Planar2Link(l1=1.2, l2=0.7)
    q1, q2 = math.radians(30), math.radians(-20)
    x, y = arm.fk(q1, q2)
    iq1, iq2 = arm.ik(x, y, elbow_up=True)

    assert math.isclose(iq1, q1, rel_tol=1e-6, abs_tol=1e-6)
    assert math.isclose(iq2, q2, rel_tol=1e-6, abs_tol=1e-6)


def test_ik_out_of_reach_clamped():
    arm = Planar2Link(l1=1.0, l2=0.5)
    # A point outside the reachable workspace (beyond l1 + l2)
    x, y = arm.l1 + arm.l2 + 0.3, 0.0
    q1, q2 = arm.ik(x, y, elbow_up=True)
    fx, fy = arm.fk(q1, q2)

    # The returned point should lie on/inside the reachable circle
    max_reach = arm.l1 + arm.l2
    assert math.hypot(fx, fy) <= max_reach + 1e-9

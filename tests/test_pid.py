import math

from civil_digital_twin.control.pid_joint_control import PID


def test_pid_converges_to_reference():
    pid = PID(kp=12.0, ki=1.8, kd=0.5)
    y = 0.0
    dt = 0.01
    ref = 1.0

    # Simulate a simple first-order plant: y' = -2 y + u
    for _ in range(800):
        u = pid.update(ref, y, dt)
        y += dt * (-2.0 * y + u)

    assert math.isclose(y, ref, rel_tol=1e-2, abs_tol=1e-2)

import math

from civil_digital_twin.dynamics.mass_spring_damper import MSD


def test_msd_step_matches_manual_euler():
    model = MSD(m=1.0, c=0.6, k=12.0)
    x = 0.1
    v = 0.0
    u = 1.0
    dt = 0.01

    # manually compute one Euler integration step
    a = (u - model.c * v - model.k * x) / model.m
    v_next_expected = v + a * dt
    x_next_expected = x + v_next_expected * dt

    x_next, v_next = model.step(x, v, u, dt)

    assert math.isclose(x_next, x_next_expected, rel_tol=1e-12, abs_tol=1e-12)
    assert math.isclose(v_next, v_next_expected, rel_tol=1e-12, abs_tol=1e-12)

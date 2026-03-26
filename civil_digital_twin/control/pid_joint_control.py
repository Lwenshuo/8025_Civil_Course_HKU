from dataclasses import dataclass


@dataclass
class PID:
    """Simple discrete-time PID controller."""

    kp: float
    ki: float
    kd: float
    integ_limit: float = 5.0

    integ: float = 0.0
    prev_err: float = 0.0

    def update(self, ref: float, y: float, dt: float) -> float:
        """Compute the control input for the current time step.

        Args:
            ref: Target value to track.
            y: Current measured output.
            dt: Time step size.

        Returns:
            The control signal produced by the PID controller.
        """

        err = ref - y

        # Accumulate the integral term and clamp it to reduce windup.
        self.integ += err * dt
        self.integ = max(-self.integ_limit, min(self.integ, self.integ_limit))

        # Estimate the derivative term from the error change rate.
        derr = (err - self.prev_err) / dt if dt > 0 else 0.0
        self.prev_err = err

        # Combine proportional, integral, and derivative actions.
        return self.kp * err + self.ki * self.integ + self.kd * derr


if __name__ == "__main__":
    # Example: simulate a simple first-order system under PID control.
    pid = PID(kp=12.0, ki=1.8, kd=0.5)
    y = 0.0
    dt = 0.01
    ref = 1.0

    for _ in range(400):
        u = pid.update(ref, y, dt)
        # Plant model: dy/dt = -2y + u
        y += dt * (-2.0 * y + u)

    print(f"Closed-loop final y={y:.4f}")

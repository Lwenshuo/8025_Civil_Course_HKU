from dataclasses import dataclass


@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    integ_limit: float = 5.0

    integ: float = 0.0
    prev_err: float = 0.0

    def update(self, ref: float, y: float, dt: float) -> float:
        err = ref - y
        self.integ += err * dt
        self.integ = max(-self.integ_limit, min(self.integ, self.integ_limit))
        derr = (err - self.prev_err) / dt if dt > 0 else 0.0
        self.prev_err = err
        return self.kp * err + self.ki * self.integ + self.kd * derr


if __name__ == "__main__":
    pid = PID(kp=12.0, ki=1.8, kd=0.5)
    y = 0.0
    dt = 0.01
    ref = 1.0

    for _ in range(400):
        u = pid.update(ref, y, dt)
        y += dt * (-2.0 * y + u)

    print(f"Closed-loop final y={y:.4f}")

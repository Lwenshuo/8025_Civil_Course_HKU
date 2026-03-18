from dataclasses import dataclass


@dataclass
class MSD:
    m: float = 1.0
    c: float = 0.6
    k: float = 12.0

    def step(self, x: float, v: float, u: float, dt: float) -> tuple[float, float]:
        a = (u - self.c * v - self.k * x) / self.m
        v_next = v + a * dt
        x_next = x + v_next * dt
        return x_next, v_next


if __name__ == "__main__":
    model = MSD()
    x, v = 0.1, 0.0
    dt = 0.01
    for i in range(200):
        t = i * dt
        u = 1.0 if t > 0.2 else 0.0
        x, v = model.step(x, v, u, dt)
    print(f"Final state -> x={x:.4f}, v={v:.4f}")

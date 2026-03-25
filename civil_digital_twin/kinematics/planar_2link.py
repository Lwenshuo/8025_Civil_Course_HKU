import math
from dataclasses import dataclass


@dataclass
class Planar2Link:
    l1: float = 1.0
    l2: float = 0.8

# https://en.wikipedia.org/wiki/Forward_kinematics#Planar_2-link_arm
    def fk(self, q1: float, q2: float) -> tuple[float, float]:
        x = self.l1 * math.cos(q1) + self.l2 * math.cos(q1 + q2)
        y = self.l1 * math.sin(q1) + self.l2 * math.sin(q1 + q2)
        return x, y
    
# https://en.wikipedia.org/wiki/Inverse_kinematics#Planar_2-link_arm
    def ik(self, x: float, y: float, elbow_up: bool = True) -> tuple[float, float]:
        r2 = x * x + y * y
        c2 = (r2 - self.l1**2 - self.l2**2) / (2 * self.l1 * self.l2)
        c2 = max(-1.0, min(1.0, c2))
        s2 = math.sqrt(max(0.0, 1.0 - c2 * c2))
        if not elbow_up:
            s2 = -s2

        q2 = math.atan2(s2, c2)
        k1 = self.l1 + self.l2 * c2
        k2 = self.l2 * s2
        q1 = math.atan2(y, x) - math.atan2(k2, k1)
        return q1, q2


if __name__ == "__main__":
    arm = Planar2Link(l1=1.2, l2=0.7)
    q1, q2 = math.radians(25), math.radians(40)
    x, y = arm.fk(q1, q2)
    print(f"FK -> x={x:.3f}, y={y:.3f}")

    iq1, iq2 = arm.ik(x, y, elbow_up=True)
    print(f"IK -> q1={math.degrees(iq1):.2f} deg, q2={math.degrees(iq2):.2f} deg")

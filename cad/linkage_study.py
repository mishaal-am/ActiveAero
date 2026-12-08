"""
linkage_study.py - planar four-bar study for the airbrake pushrod linkage.

Ground: flap pivot (15, 0) and servo shaft (25.2, -80)   [mm, side view]
Rocker: flap horn, 16 mm, at -30 deg when the flap is stowed
Crank:  servo arm, 14 mm, at -30 deg when the flap is stowed
Coupler: pushrod, 79.5 mm between Z-bends

Prints servo rotation -> flap angle and the worst transmission angle
(angle between pushrod and horn / arm; 90 deg is ideal, < 40 deg binds).
Run: python linkage_study.py
"""
import math

PIVOT = (15.0, 0.0)
SHAFT = (25.2, -80.0)
HORN_R, HORN_A0 = 16.0, -30.0
ARM_R, ARM_A0 = 14.0, -30.0


def pt(c, r, a):
    a = math.radians(a)
    return (c[0] + r * math.cos(a), c[1] + r * math.sin(a))


def dist(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1])


ROD = dist(pt(PIVOT, HORN_R, HORN_A0), pt(SHAFT, ARM_R, ARM_A0))


def flap_for_servo(servo, guess=0.0):
    """Solve flap angle for a servo rotation (deg from stowed) by local search."""
    A = pt(SHAFT, ARM_R, ARM_A0 + servo)
    best = min((abs(dist(pt(PIVOT, HORN_R, HORN_A0 + guess + d / 100), A) - ROD), guess + d / 100)
               for d in range(-2000, 2001))
    return best[1]


def acute(u, v):
    c = (u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v))
    a = math.degrees(math.acos(max(-1, min(1, c))))
    return min(a, 180 - a)


if __name__ == "__main__":
    print(f"Pushrod length: {ROD:.1f} mm")
    print("servo_deg  flap_deg  transmission_deg")
    flap = 0.0
    for s in range(0, 71, 5):
        flap = flap_for_servo(s, flap)
        H, A = pt(PIVOT, HORN_R, HORN_A0 + flap), pt(SHAFT, ARM_R, ARM_A0 + s)
        rod = (H[0] - A[0], H[1] - A[1])
        t = min(acute(rod, (H[0] - PIVOT[0], H[1] - PIVOT[1])), acute(rod, (A[0] - SHAFT[0], A[1] - SHAFT[1])))
        print(f"{s:9d}  {flap:8.1f}  {t:16.0f}")

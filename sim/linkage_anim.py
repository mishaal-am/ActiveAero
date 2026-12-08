"""
linkage_anim.py - side-view animation of the airbrake linkage (servo -> pushrod -> flap).
Uses the same geometry as cad/linkage_study.py.  Saves ../docs/linkage.gif

    python linkage_anim.py
"""
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
from linkage_study import PIVOT, SHAFT, HORN_R, HORN_A0, ARM_R, ARM_A0, pt, flap_for_servo  # noqa: E402

CHORD, T = 60.0, 0.15
xs = CHORD * (1 - np.cos(np.linspace(0, np.pi, 40))) / 2
yt = 5 * T * CHORD * (0.2969 * np.sqrt(xs / CHORD) - 0.126 * xs / CHORD - 0.3516 * (xs / CHORD) ** 2
                      + 0.2843 * (xs / CHORD) ** 3 - 0.1036 * (xs / CHORD) ** 4)
AIRFOIL = np.vstack([np.r_[xs, xs[::-1]], np.r_[yt, -yt[::-1]]])

servo = np.r_[np.linspace(0, 70, 36), np.full(10, 70), np.linspace(70, 0, 36), np.full(10, 0)]
flaps, f = [], 0.0
for s in servo:
    f = flap_for_servo(s, f)
    flaps.append(f)

fig, ax = plt.subplots(figsize=(5.2, 6.2))
fig.patch.set_facecolor("white")


def rot(xy, deg, c):
    a = math.radians(deg)
    x, y = xy[0] - c[0], xy[1] - c[1]
    return np.vstack([c[0] + x * math.cos(a) - y * math.sin(a), c[1] + x * math.sin(a) + y * math.cos(a)])


def draw(i):
    ax.clear()
    s, fl = servo[i], flaps[i]
    ax.add_patch(plt.Rectangle((-20, -53), 90, 3, color="#c9cdd6"))                    # base plate
    ax.add_patch(plt.Rectangle((SHAFT[0] - 30.5, -89.85), 40.7, 19.7, color="#20242c"))  # servo body
    foil = rot(AIRFOIL, fl, PIVOT)
    ax.fill(foil[0], foil[1], color="#0b4f8a")
    H = pt(PIVOT, HORN_R, HORN_A0 + fl)
    A = pt(SHAFT, ARM_R, ARM_A0 + s)
    ax.plot([PIVOT[0], H[0]], [PIVOT[1], H[1]], c="#0b4f8a", lw=5, solid_capstyle="round")
    ax.plot([SHAFT[0], A[0]], [SHAFT[1], A[1]], c="#c1121f", lw=5, solid_capstyle="round")
    ax.plot([A[0], H[0]], [A[1], H[1]], c="#10131a", lw=1.8)
    for p in (PIVOT, SHAFT, H, A):
        ax.plot(*p, "o", ms=5, mfc="white", mec="#10131a")
    ax.text(-18, 44, f"servo {s:4.0f}°   flap {fl:4.1f}°", fontsize=11, family="monospace")
    ax.text(-18, -98, "side view, mm", fontsize=8, color="#5a6070")
    ax.set_xlim(-22, 75)
    ax.set_ylim(-102, 52)
    ax.set_aspect("equal")
    ax.axis("off")


here = os.path.dirname(os.path.abspath(__file__))
anim = FuncAnimation(fig, draw, frames=len(servo), interval=40)
anim.save(os.path.join(here, "..", "docs", "linkage.gif"), writer=PillowWriter(fps=25), dpi=80)
print("Saved docs/linkage.gif")

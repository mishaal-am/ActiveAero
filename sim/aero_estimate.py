"""
aero_estimate.py - engineering estimate of airbrake drag and hinge load.

No CFD: uses textbook models for a low-aspect-ratio wing with endplates.
  attached flow (|a| < 12 deg):  CL = a_3D * a,  CD = CD0 + CL^2 / (pi e AR_eff)
  separated flow (a > 18 deg):   CD = CDmax sin^2(a) + CD0 cos(a)   (Viterna-type plate model)
  in between: linear blend.
CDmax is the drag coefficient of the flap held broadside to the flow. It is uncertain,
so every result is given for a low / nominal / high value.

    python aero_estimate.py        -> prints tables, saves ../docs/aero_drag.png
"""
import math
import os

RHO = 1.225                 # air density, kg/m^3
CHORD, SPAN = 0.060, 0.150  # m
S = CHORD * SPAN            # planform area, m^2
AR = SPAN / CHORD           # 2.5
AR_EFF = 1.6 * AR           # endplates raise effective aspect ratio (~1.5-2x)
E = 0.85
CD0 = 0.025                 # NACA 0015 at Re ~ 50k (low-Re laminar separation)
CDMAX = {"low": 1.2, "nominal": 1.4, "high": 1.7}   # broadside CD for AR 2.5 + endplates
PIVOT_XC = 0.25             # pivot at quarter chord
HORN_R = 0.016              # m
MG996R_TORQUE = 0.92        # N m, stall at 4.8 V (9.4 kg cm)
SG90_TORQUE = 0.18          # N m, stall at 4.8 V (1.8 kg cm)


def cd(alpha_deg, cdmax):
    a = math.radians(alpha_deg)
    a3d = 2 * math.pi / (1 + 2 / AR_EFF)
    cl = a3d * a
    attached = CD0 + cl * cl / (math.pi * E * AR_EFF)
    separated = cdmax * math.sin(a) ** 2 + CD0 * math.cos(a)
    if alpha_deg <= 12:
        return attached
    if alpha_deg >= 18:
        return separated
    f = (alpha_deg - 12) / 6
    return (1 - f) * cd(12, cdmax) + f * separated


def drag(v, alpha, cdmax):
    return 0.5 * RHO * v * v * S * cd(alpha, cdmax)


def hinge_moment(v, alpha, cdmax):
    """Separated flow: normal force CN ~ CDmax*sin(a) acting near mid-chord
    (centre of pressure moves from ~0.25c to ~0.45c as the plate turns broadside)."""
    a = math.radians(alpha)
    cn = cdmax * math.sin(a)
    xcp = 0.25 + 0.20 * min(alpha, 90) / 90
    return 0.5 * RHO * v * v * S * cn * (xcp - PIVOT_XC) * CHORD


def main():
    speeds = {"bicycle, 30 km/h": 30 / 3.6, "RC car, 54 km/h": 15.0, "fast RC car, 90 km/h": 25.0}
    print(f"Flap {CHORD * 1000:.0f} x {SPAN * 1000:.0f} mm, area {S * 1e4:.0f} cm^2, "
          f"AR {AR:.1f} (effective {AR_EFF:.1f} with endplates)\n")
    print("Drag coefficient vs flap angle (nominal CDmax 1.4):")
    for al in (0, 10, 20, 30, 45, 60, 75, 90):
        print(f"  {al:3d} deg  CD = {cd(al, CDMAX['nominal']):.3f}")
    print("\nDrag stowed (0 deg) vs deployed (60 deg):")
    for name, v in speeds.items():
        d0 = drag(v, 0, CDMAX["nominal"])
        lo, nom, hi = (drag(v, 60, CDMAX[k]) for k in ("low", "nominal", "high"))
        print(f"  {name:22s} stowed {d0:6.3f} N   deployed {nom:5.2f} N "
              f"(range {lo:.2f}-{hi:.2f})   x{nom / d0:4.0f}")
    print("\nHinge moment at 60 deg vs servo torque (worst case: high CDmax, 25 m/s):")
    m = hinge_moment(25.0, 60, CDMAX["high"])
    print(f"  aero hinge moment     {m * 1000:6.1f} mN m   -> pushrod force {m / HORN_R:.2f} N")
    print(f"  MG996R stall torque   {MG996R_TORQUE * 1000:6.0f} mN m   margin x{MG996R_TORQUE / m:.0f}")
    print(f"  SG90 stall torque     {SG90_TORQUE * 1000:6.0f} mN m   margin x{SG90_TORQUE / m:.0f}")
    print("\nAdded deceleration from the airbrake (nominal, 60 deg):")
    for name, v, mass in (("RC car 1.5 kg at 54 km/h", 15.0, 1.5), ("RC car 1.5 kg at 90 km/h", 25.0, 1.5),
                          ("bicycle + rider 85 kg at 30 km/h", 30 / 3.6, 85.0)):
        print(f"  {name:34s} {drag(v, 60, CDMAX['nominal']) / (mass * 9.81):.4f} g")
    full = 0.5 * RHO * (250 / 3.6) ** 2 * 1.5 * 1.0
    print(f"\nFor scale: a 1.5 m^2 hypercar airbrake at CD ~1.0 and 250 km/h gives about "
          f"{full / 1000:.1f} kN ({full / (1500 * 9.81):.2f} g on a 1500 kg car).")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    here = os.path.dirname(os.path.abspath(__file__))
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    angles = list(range(0, 91))
    for k, ls in (("low", ":"), ("nominal", "-"), ("high", "--")):
        ax[0].plot(angles, [cd(a, CDMAX[k]) for a in angles], ls, c="#0b4f8a", label=f"CDmax {CDMAX[k]}")
    ax[0].axvline(60, c="#c1121f", lw=1)
    ax[0].text(61, 0.08, "deployed\n60°", color="#c1121f", fontsize=9)
    ax[0].set_xlabel("Flap angle (deg)")
    ax[0].set_ylabel("Drag coefficient CD")
    ax[0].set_title("Drag coefficient vs flap angle", loc="left", fontsize=11)
    ax[0].legend(frameon=False, fontsize=8)
    vs = [v / 2 for v in range(0, 61)]
    ax[1].plot([v * 3.6 for v in vs], [drag(v, 0, 1.4) for v in vs], c="#9aa1b0", label="stowed (0°)")
    ax[1].plot([v * 3.6 for v in vs], [drag(v, 60, 1.4) for v in vs], c="#c1121f", label="deployed (60°)")
    ax[1].fill_between([v * 3.6 for v in vs], [drag(v, 60, 1.2) for v in vs], [drag(v, 60, 1.7) for v in vs],
                       color="#c1121f", alpha=0.12, lw=0, label="CDmax 1.2-1.7")
    ax[1].set_xlabel("Speed (km/h)")
    ax[1].set_ylabel("Drag force (N)")
    ax[1].set_title("Flap drag vs speed", loc="left", fontsize=11)
    ax[1].legend(frameon=False, fontsize=8)
    for x in ax:
        x.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(os.path.join(here, "..", "docs", "aero_drag.png"), dpi=150)
    print("\nPlot saved to docs/aero_drag.png")


if __name__ == "__main__":
    main()

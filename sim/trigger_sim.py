"""
trigger_sim.py - Monte Carlo test of the airbrake trigger logic.

Runs the exact decision logic of firmware/ActiveAero/ActiveAero.ino (200 Hz loop,
EMA filter, deploy hold, hysteresis, minimum deployed time) against simulated
rides containing road vibration, bumps and real braking events, and compares it
with a naive "raw value over threshold" trigger.

    python trigger_sim.py              # 500 rides, prints metrics, saves plots
    python trigger_sim.py --runs 2000

Outputs (in ../docs/):
    sim_example_run.png    one ride: raw/filtered decel and flap command
    sim_tradeoff.png       hold time vs false triggers vs latency
"""
import argparse
import os
import numpy as np

# ---- firmware parameters (keep in sync with ActiveAero.ino) ----
DT = 0.005                 # 200 Hz loop
ALPHA = 0.20
DEPLOY_G = 0.35
RETRACT_G = 0.10
DEPLOY_HOLD = 0.100
RETRACT_HOLD = 0.500
MIN_DEPLOYED = 0.800
NAIVE_LOCKOUT = 0.800      # a raw trigger can't re-fire faster than this

# ---- servo (MG996R at 6 V: about 0.14 s per 60 deg) ----
SERVO_DEG_PER_S = 60 / 0.14
SERVO_TRAVEL = 69.0        # servo degrees for 0 -> 60 deg flap

# ---- ride model ----
RIDE_S = 60.0
NOISE_G = 0.03             # road vibration + sensor noise, 1-sigma (MPU6050 noise is ~0.004 g)
BUMPS_PER_RIDE = (6, 14)
BUMP_G = (0.4, 1.5)        # peak of a pothole/kerb spike
BUMP_S = (0.015, 0.060)
SLOWDOWNS_PER_RIDE = (1, 4) # speed breakers / rough patches: real but short decelerations
SLOWDOWN_G = (0.25, 0.60)
SLOWDOWN_S = (0.06, 0.25)
BRAKES_PER_RIDE = (1, 3)
BRAKE_G = (0.40, 0.80)     # hard braking, bicycle / RC car
BRAKE_S = (0.8, 3.0)
BRAKE_RAMP_S = (0.05, 0.25)


def make_ride(rng):
    n = int(RIDE_S / DT)
    t = np.arange(n) * DT
    a = rng.normal(0, NOISE_G, n)
    a += 0.02 * np.sin(2 * np.pi * rng.uniform(8, 20) * t)        # drivetrain buzz
    brakes = []
    k = rng.integers(*BRAKES_PER_RIDE, endpoint=True)
    starts = np.sort(rng.uniform(2, RIDE_S - 5, k))
    for s in starts:
        if brakes and s < brakes[-1][1] + 1.5:
            continue
        g, dur, ramp = rng.uniform(*BRAKE_G), rng.uniform(*BRAKE_S), rng.uniform(*BRAKE_RAMP_S)
        m = (t >= s) & (t < s + dur)
        a[m] += g * np.clip((t[m] - s) / ramp, 0, 1)
        brakes.append((s, s + dur, g))
    for _ in range(rng.integers(*BUMPS_PER_RIDE, endpoint=True)):
        s = rng.uniform(1, RIDE_S - 1)
        if any(b0 - 0.3 < s < b1 + 0.3 for b0, b1, _ in brakes):
            continue
        g, w = rng.uniform(*BUMP_G), rng.uniform(*BUMP_S)
        m = (t >= s) & (t < s + w)
        a[m] += g * np.sin(np.pi * (t[m] - s) / w) * rng.choice([1, 1, -1])
    for _ in range(rng.integers(*SLOWDOWNS_PER_RIDE, endpoint=True)):
        s = rng.uniform(1, RIDE_S - 1)
        if any(b0 - 0.5 < s < b1 + 0.5 for b0, b1, _ in brakes):
            continue
        g, w = rng.uniform(*SLOWDOWN_G), rng.uniform(*SLOWDOWN_S)
        m = (t >= s) & (t < s + w)
        a[m] += g * np.sin(np.pi * (t[m] - s) / w) ** 2 * 1.0
    return t, a, brakes


def firmware(t, a):
    """Port of the ActiveAero.ino state machine. Returns deploy times and flap command."""
    STOWED, ARMING, DEPLOYED, RETRACTING = range(4)
    st, af, t_arm, t_dep, t_ret = STOWED, 0.0, 0.0, 0.0, 0.0
    deploys, flap = [], np.zeros_like(a)
    cmd = 0.0
    for i in range(len(a)):
        now, raw = t[i], a[i]
        af += ALPHA * (raw - af)
        if st == STOWED:
            if af > DEPLOY_G:
                st, t_arm = ARMING, now
        elif st == ARMING:
            if af < DEPLOY_G:
                st = STOWED
            elif now - t_arm >= DEPLOY_HOLD - 1e-9:
                st, t_dep, cmd = DEPLOYED, now, 60.0
                deploys.append(now)
        elif st == DEPLOYED:
            if af < RETRACT_G and now - t_dep >= MIN_DEPLOYED:
                st, t_ret = RETRACTING, now
        elif st == RETRACTING:
            if af > RETRACT_G:
                st = DEPLOYED
            elif now - t_ret >= RETRACT_HOLD:
                st, cmd = STOWED, 0.0
        flap[i] = cmd
    return deploys, flap


def naive(t, a):
    fires, last, above = [], -1e9, False
    for ti, ai in zip(t, a):
        if ai > DEPLOY_G and not above and ti - last > NAIVE_LOCKOUT:
            fires.append(ti)
            last = ti
        above = ai > DEPLOY_G
    return fires


def score(fires, brakes):
    """Split trigger times into hits (first trigger within a brake) and false triggers."""
    hit_latency, false = [], 0
    used = set()
    for f in fires:
        inside = [j for j, (b0, b1, _) in enumerate(brakes) if b0 - 0.05 <= f <= b1 + 0.2]
        if inside:
            j = inside[0]
            if j not in used:
                used.add(j)
                hit_latency.append(f - brakes[j][0])
        else:
            false += 1
    return hit_latency, false, len(brakes) - len(used)


def score_flap(t, flap, deploys, brakes):
    """Brake detected if the flap is commanded out during it; latency = onset -> command
    (0 if already out). False trigger = a deploy that starts outside every brake."""
    lat, missed = [], 0
    for b0, b1, _ in brakes:
        m = (t >= b0) & (t <= b1)
        out = np.nonzero(flap[m] > 0)[0]
        if len(out):
            lat.append(t[m][out[0]] - b0)
        else:
            missed += 1
    false = sum(1 for d in deploys if not any(b0 - 0.05 <= d <= b1 + 0.2 for b0, b1, _ in brakes))
    return lat, false, missed


def run(n_runs, seed, hold=DEPLOY_HOLD):
    global DEPLOY_HOLD
    old, DEPLOY_HOLD = DEPLOY_HOLD, hold
    rng = np.random.default_rng(seed)
    out = dict(lat=[], fw_false=0, nv_false=0, missed=0, brakes=0, nv_lat=[])
    for _ in range(n_runs):
        t, a, brakes = make_ride(rng)
        d, fl = firmware(t, a)
        lat, fa, miss = score_flap(t, fl, d, brakes)
        nl, nf, _ = score(naive(t, a), brakes)
        out["lat"] += lat
        out["nv_lat"] += nl
        out["fw_false"] += fa
        out["nv_false"] += nf
        out["missed"] += miss
        out["brakes"] += len(brakes)
    DEPLOY_HOLD = old
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=500)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    docs = os.path.join(here, "..", "docs")
    os.makedirs(docs, exist_ok=True)

    r = run(args.runs, args.seed)
    lat = np.array(r["lat"]) * 1000
    servo_ms = SERVO_TRAVEL / SERVO_DEG_PER_S * 1000
    red = 100 * (r["nv_false"] - r["fw_false"]) / max(r["nv_false"], 1)
    print(f"Rides simulated        : {args.runs} x {RIDE_S:.0f} s ({args.runs * RIDE_S / 3600:.1f} h)")
    print(f"Braking events         : {r['brakes']}, detected {r['brakes'] - r['missed']} "
          f"({100 * (r['brakes'] - r['missed']) / r['brakes']:.1f}%)")
    print(f"False triggers         : filtered {r['fw_false']}  vs  raw threshold {r['nv_false']}  "
          f"-> {red:.1f}% reduction")
    print(f"Trigger latency        : median {np.median(lat):.0f} ms, 95th pct {np.percentile(lat, 95):.0f} ms "
          f"(brake onset -> servo command)")
    print(f"Raw-threshold latency  : median {np.median(np.array(r['nv_lat']) * 1000):.0f} ms")
    print(f"Servo travel time      : {servo_ms:.0f} ms (MG996R at 6 V, {SERVO_TRAVEL:.0f} deg)")
    print(f"Onset -> fully deployed: median {np.median(lat) + servo_ms:.0f} ms")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # Example ride
    rng = np.random.default_rng(7)
    t, a, brakes = make_ride(rng)
    af = np.zeros_like(a)
    for i in range(1, len(a)):
        af[i] = af[i - 1] + ALPHA * (a[i] - af[i - 1])
    d, flap = firmware(t, a)
    nv = naive(t, a)
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(11, 5.5), gridspec_kw=dict(height_ratios=[2.2, 1]))
    for b0, b1, _ in brakes:
        for x in ax:
            x.axvspan(b0, b1, color="#0b4f8a", alpha=0.08, lw=0)
    ax[0].plot(t, a, lw=0.5, c="#9aa1b0", label="raw accelerometer")
    ax[0].plot(t, af, lw=1.6, c="#0b4f8a", label="filtered")
    ax[0].axhline(DEPLOY_G, ls="--", c="#c1121f", lw=1, label=f"deploy threshold {DEPLOY_G} g")
    ax[0].plot(nv, [1.55] * len(nv), "v", c="#c1121f", ms=6, label="raw-threshold trigger")
    ax[0].set_ylabel("Deceleration (g)")
    ax[0].set_ylim(-1.25, 1.75)
    ax[0].legend(loc="lower left", fontsize=8, ncol=4, frameon=False)
    ax[1].step(t, flap, where="post", c="#10131a")
    ax[1].set_ylabel("Flap (deg)")
    ax[1].set_xlabel("Time (s)   shaded = real braking")
    ax[0].set_title("Simulated ride: bumps are rejected, braking deploys the airbrake", loc="left", fontsize=11)
    for x in ax:
        x.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(os.path.join(docs, "sim_example_run.png"), dpi=150)

    # Trade-off sweep
    holds = [0.0, 0.025, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3]
    fa, lt, ms = [], [], []
    for h in holds:
        s = run(max(args.runs // 5, 60), args.seed + 1, hold=h)
        fa.append(s["fw_false"] / (max(args.runs // 5, 60) * RIDE_S / 60))
        lt.append(np.median(s["lat"]) * 1000)
        ms.append(100 * s["missed"] / s["brakes"])
    fig, ax1 = plt.subplots(figsize=(8, 4.2))
    ax1.plot([h * 1000 for h in holds], fa, "o-", c="#c1121f")
    ax1.set_xlabel("Deploy hold time (ms)")
    ax1.set_ylabel("False triggers per minute", color="#c1121f")
    ax2 = ax1.twinx()
    ax2.plot([h * 1000 for h in holds], lt, "s-", c="#0b4f8a")
    ax2.set_ylabel("Median trigger latency (ms)", color="#0b4f8a")
    ax1.axvline(DEPLOY_HOLD * 1000, ls=":", c="k", lw=1)
    ax1.text(DEPLOY_HOLD * 1000 + 4, max(fa) * 0.9, "chosen: 100 ms", fontsize=9)
    ax1.set_title("Hold time trades latency for fewer false triggers", loc="left", fontsize=11)
    ax1.spines["top"].set_visible(False)
    ax2.spines["top"].set_visible(False)
    fig.tight_layout()
    fig.savefig(os.path.join(docs, "sim_tradeoff.png"), dpi=150)
    print("Hold sweep (ms, false/min, median latency ms, missed %):")
    for h, f, l, m in zip(holds, fa, lt, ms):
        print(f"  {h * 1000:5.0f}  {f:6.2f}  {l:6.0f}  {m:5.1f}")
    print("Plots saved to docs/")


if __name__ == "__main__":
    main()

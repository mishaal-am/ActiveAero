"""
analyze.py - log and analyse ActiveAero runs.

  pip install pyserial matplotlib

  Record a run (Ctrl+C to stop):   python analyze.py log COM5 run1.csv
  Analyse a run:                   python analyze.py report run1.csv
  Analyse a wind test (WindTest):  python analyze.py wind wind1.csv

The report prints the numbers for your resume bullet and saves run1.png.
"""
import sys
import csv

DEPLOY_G = 0.35          # keep in sync with the sketch
LOCKOUT_MS = 800         # an unfiltered trigger could not re-fire faster than this


def log(port, path):
    import serial
    ser = serial.Serial(port, 115200, timeout=1)
    print(f"Logging {port} -> {path}  (Ctrl+C to stop)")
    with open(path, "w", newline="") as f:
        try:
            while True:
                line = ser.readline().decode(errors="ignore").strip()
                if not line:
                    continue
                f.write(line + "\n")
                if line.startswith("#"):
                    print(line)
        except KeyboardInterrupt:
            pass
    print("Saved", path)


def load(path):
    rows, events = [], []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("#EVENT"):
                _, t, name, val = line.split(",")
                events.append((int(t), name, int(val)))
            elif line and line[0].isdigit():
                p = line.split(",")
                if len(p) == 6:
                    rows.append([int(p[0]), float(p[1]), float(p[2]), int(p[3]), int(p[4]), float(p[5])])
    return rows, events


def naive_triggers(rows):
    """How many times a raw, unfiltered threshold would have fired."""
    n, last = 0, -10**9
    above = False
    for t, a_raw, *_ in rows:
        if a_raw > DEPLOY_G and not above and t - last > LOCKOUT_MS:
            n += 1
            last = t
        above = a_raw > DEPLOY_G
    return n


def report(path):
    rows, events = load(path)
    if not rows:
        sys.exit("No data rows found.")
    lat = [v for _, n, v in events if n == "deploy_latency_ms" and v >= 0]
    deploys = sum(1 for _, n, _ in events if n == "deploy_latency_ms")
    rejected = sum(1 for _, n, _ in events if n == "rejected_spike")
    naive = naive_triggers(rows)
    dur = (rows[-1][0] - rows[0][0]) / 1000
    dt = [b[0] - a[0] for a, b in zip(rows, rows[1:])]

    print(f"Run length          : {dur:.1f} s, {len(rows)} samples, avg log interval {sum(dt)/len(dt):.1f} ms")
    print(f"Peak deceleration   : {max(r[1] for r in rows):.2f} g raw, {max(r[2] for r in rows):.2f} g filtered")
    print(f"Deployments         : {deploys}")
    print(f"Spikes rejected     : {rejected}")
    print(f"Unfiltered triggers : {naive}  (what a raw threshold would have done)")
    if lat:
        print(f"Trigger latency     : mean {sum(lat)/len(lat):.0f} ms, min {min(lat)} ms, max {max(lat)} ms")
    if naive:
        print("For a bump-only run (no real braking), false-trigger reduction = "
              f"{100 * (naive - deploys) / naive:.0f}%")

    import matplotlib.pyplot as plt
    t = [(r[0] - rows[0][0]) / 1000 for r in rows]
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    ax[0].plot(t, [r[1] for r in rows], lw=0.6, alpha=0.5, label="raw")
    ax[0].plot(t, [r[2] for r in rows], lw=1.5, label="filtered")
    ax[0].axhline(DEPLOY_G, ls="--", c="r", lw=1, label=f"deploy {DEPLOY_G} g")
    ax[0].set_ylabel("Deceleration (g)")
    ax[0].legend(loc="upper right")
    ax[1].step(t, [r[5] for r in rows], where="post", c="k")
    ax[1].set_ylabel("Flap angle (deg)")
    ax[1].set_xlabel("Time (s)")
    fig.suptitle(f"Active aero run: {path}")
    fig.tight_layout()
    out = path.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=150)
    print("Plot saved to", out)


def wind(path, settle_ms=2000):
    """Mean drag per flap position from a WindTest.ino log."""
    rows = []
    with open(path) as f:
        for line in f:
            p = line.strip().split(",")
            if len(p) == 3 and p[0].isdigit():
                rows.append((int(p[0]), float(p[1]), float(p[2])))
    if not rows:
        sys.exit("No data rows found.")
    segs, start = [], 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i][1] != rows[start][1]:
            t0 = rows[start][0]
            vals = [r[2] for r in rows[start:i] if r[0] - t0 >= settle_ms]
            if vals:
                segs.append((rows[start][1], sum(vals) / len(vals)))
            start = i
    def stats(v):
        m = sum(v) / len(v)
        sd = (sum((x - m) ** 2 for x in v) / (len(v) - 1)) ** 0.5 if len(v) > 1 else 0.0
        return m, sd
    stow = [m for flap, m in segs if flap == 0]
    dep = [m for flap, m in segs if flap > 0]
    if not stow or not dep:
        sys.exit("Need both stowed and deployed segments.")
    (ms, ss), (md, sd) = stats(stow), stats(dep)
    g = 9.80665e-3
    print(f"Segments            : {len(stow)} stowed, {len(dep)} deployed (first {settle_ms} ms of each ignored)")
    print(f"Drag stowed         : {ms:.1f} +/- {ss:.1f} g  ({ms * g:.3f} N)")
    print(f"Drag deployed       : {md:.1f} +/- {sd:.1f} g  ({md * g:.3f} N)")
    print(f"Increase            : {md - ms:.1f} g  ({(md - ms) * g:.3f} N)")
    if ms > 0:
        print(f"Drag increase       : {100 * (md - ms) / ms:.0f}%")

    import matplotlib.pyplot as plt
    t = [(r[0] - rows[0][0]) / 1000 for r in rows]
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(10, 5.5))
    ax[0].plot(t, [r[2] for r in rows], lw=0.8)
    ax[0].axhline(ms, ls="--", c="tab:blue", lw=1, label=f"stowed {ms:.1f} g")
    ax[0].axhline(md, ls="--", c="tab:red", lw=1, label=f"deployed {md:.1f} g")
    ax[0].set_ylabel("Drag force (g)")
    ax[0].legend(loc="upper right")
    ax[1].step(t, [r[1] for r in rows], where="post", c="k")
    ax[1].set_ylabel("Flap angle (deg)")
    ax[1].set_xlabel("Time (s)")
    fig.suptitle(f"Wind test: {path}")
    fig.tight_layout()
    out = path.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=150)
    print("Plot saved to", out)


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "log":
        log(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 3 and sys.argv[1] == "report":
        report(sys.argv[2])
    elif len(sys.argv) == 3 and sys.argv[1] == "wind":
        wind(sys.argv[2])
    else:
        print(__doc__)

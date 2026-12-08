# Active Aero: accelerometer-triggered airbrake

A design and simulation study of a miniature active aerodynamic system inspired by F1's DRS and hypercar airbrakes. A NACA 0015 flap on a 3 mm pivot is driven by a servo through a pushrod linkage. An MPU6050 accelerometer detects hard braking and deploys the flap automatically, while filtering rejects bumps.

**[▶ Run the firmware in your browser (Wokwi)](https://wokwi.com/projects/482858995721723905)** · press play, click the MPU6050 and raise X acceleration above 0.35 g

**Status:** designed in Autodesk Fusion, firmware written and run in the Wokwi Arduino simulator, trigger logic and aerodynamics evaluated in Python. Not yet built in hardware. All results below are simulated or calculated.

<p align="center"><img src="docs/linkage.gif" width="300" alt="Linkage animation: servo arm, pushrod and flap"></p>

## Results

| Metric | Result | Source |
|---|---|---|
| Braking events detected | **901 / 901 (100%)** | Monte Carlo, 500 rides × 60 s (8.3 h) |
| False triggers vs raw threshold | **16 vs 3,654 (99.6% fewer)** | same |
| Trigger latency, braking onset → servo command | **210 ms median**, 287 ms 95th percentile | same |
| Onset → flap fully deployed | **≈370 ms** (adds 161 ms MG996R travel) | same + servo datasheet speed |
| Drag, stowed → deployed (60°) | **×42**, 0.03 N → 1.3 N at 54 km/h (range 1.1–1.6 N) | textbook plate/airfoil model |
| Servo torque margin | **×23** (MG996R), ×4 (SG90) at 90 km/h worst case | hinge-moment estimate |
| Linkage transmission angle | **54°–86°** over full travel | four-bar analysis |
| Collisions | none, at 0–90° flap and 5 linkage poses | Fusion interference analysis |

![Simulated ride](docs/sim_example_run.png)

**Design trade-off.** The 100 ms deploy hold is what rejects bumps. Shorter holds react faster but fire on potholes; longer holds add latency for no gain. 100 ms is the knee of the curve:

![Hold time trade-off](docs/sim_tradeoff.png)

**Aerodynamics.** At 60° the flap is mostly separated flow, CD ≈ 1.06 (nominal). The added deceleration is meaningful for a light, fast vehicle (≈0.25 g for a 1.5 kg RC car at 90 km/h) and negligible on a bicycle (0.0005 g). That scaling with speed squared is why full-size airbrakes only appear on hypercars at 200+ km/h.

![Drag estimate](docs/aero_drag.png)

## How it works

| Stage | What happens |
|---|---|
| Sense | MPU6050 read at 200 Hz, ±4 g range, on-chip 44 Hz low-pass. Gravity/mounting offset removed at power-up. |
| Filter | Exponential moving average (α = 0.2). |
| Decide | Deploy when filtered deceleration > 0.35 g for 100 ms. Retract when < 0.10 g for 500 ms, never sooner than 0.8 s after deploying. |
| Act | Flap angle → servo angle through a lookup table from the linkage study (≈1.15° servo per 1° flap). |
| Log | CSV at 100 Hz over Serial, plus event lines for every deploy, rejected spike and retract. |

## Mechanical design (Autodesk Fusion)

![CAD model, stowed and deployed](docs/cad_iso.png)
![Side view of the linkage, endplates hidden](docs/cad_side.png)

- **Flap:** NACA 0015, 60 mm chord, 150 mm span, pivot at quarter chord.
- **Frame:** two 3 mm endplates and a base plate; the servo-side endplate carries the MG996R.
- **Linkage:** 16 mm horn and 14 mm servo arm, both at −30° when stowed, 79.5 mm pushrod. A horn pointing straight down would start near the toggle position (transmission angle ≈0°) and bind; angling it 30° keeps the angle above 54°.

| Servo (° from stowed) | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 70 |
|---|---|---|---|---|---|---|---|---|
| Flap (°) | 0 | 8.8 | 17.7 | 26.5 | 35.3 | 43.9 | 52.4 | 60.5 |

## Try it

- **Firmware in the browser:** open the [Wokwi project](https://wokwi.com/projects/482858995721723905) and press play. Click the MPU6050 and raise the X acceleration above 0.35 g to deploy the flap; press the button for manual mode. The same files are in `wokwi/`.
- **Simulations:** `pip install numpy matplotlib`, then in `sim/`: `python trigger_sim.py`, `python aero_estimate.py`, `python linkage_anim.py`.
- **CAD:** run `cad/build_airbrake.py` from Fusion's Text Commands (Py mode) to rebuild the parametric assembly.

## Repository

```
cad/        build_airbrake.py (Fusion API), linkage_study.py, stl/ print files
firmware/   ActiveAero (trigger, filter, button, logging), WindTest (load-cell drag test)
wokwi/      the same firmware + circuit for the Wokwi simulator
sim/        trigger_sim.py (Monte Carlo), aero_estimate.py, linkage_anim.py
analysis/   analyze.py: reports for real hardware logs
docs/       wiring diagram, plots, animation
```

## Assumptions and limits

- Ride model: Gaussian road/sensor noise (0.03 g), 6–14 bumps per minute (0.4–1.5 g, 15–60 ms), 1–4 speed-breaker slowdowns (0.25–0.6 g, 60–250 ms), 1–3 hard braking events (0.4–0.8 g, 0.8–3 s). Real roads will differ; the logic should be re-tuned on real logs.
- Aerodynamics are hand-calculation estimates (low-Re CD0 = 0.025, broadside CD 1.2–1.7 for AR 2.5 with endplates), not CFD or wind-tunnel data.
- Servo speed from the MG996R datasheet (0.14 s/60° at 6 V); clones vary.

## Building it in hardware

The repo is ready for a physical build: STL files, wiring diagram (`docs/wiring.html`), a load-cell wind-test sketch and `analysis/analyze.py` to turn real logs into the same metrics. A minimal build (Nano, MPU6050, SG90 micro servo) costs roughly ₹500–700; the hinge-moment estimate shows an SG90 has enough torque.

| Part | Approx. price (India, Dec 2026) |
|---|---|
| Arduino Nano | ₹250–450 |
| MPU6050 GY-521 | ₹150–280 |
| MG996R servo, 180° version (or SG90) | ₹300–500 (SG90 much less) |
| HX711 + 5 kg load cell (wind test) | ₹140–350 |
| LM2596 buck, 2S Li-ion, switch, fuse, 1000 µF cap | ₹450–850 |
| 3 mm rod, 1.5 mm wire, M4 screws, filament | ₹200–400 |

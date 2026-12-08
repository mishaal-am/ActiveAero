# Active Aero: accelerometer-triggered airbrake

A miniature active aerodynamic system inspired by F1's DRS and hypercar airbrakes. A NACA 0015 flap on a 3 mm pivot is driven by an MG996R servo through a pushrod linkage. An MPU6050 accelerometer detects hard braking and deploys the flap automatically; a filter and hold-time logic reject bumps.

> **Results** *(fill in after testing)*
> - Trigger latency: **___ ms** (accelerometer threshold to servo command), **___ ms** to full deployment (240 fps video)
> - Drag increase when deployed: **___ %** (**___ N** at fan speed ___)
> - False triggers on bump-only runs: **___** filtered vs **___** unfiltered (**___ %** reduction)

![demo](docs/demo.gif) <!-- add a GIF of the flap deploying -->

## How it works

| Stage | What happens |
|---|---|
| Sense | MPU6050 read at 200 Hz, ±4 g range, on-chip 44 Hz low-pass. Gravity/mounting offset removed at power-up. |
| Filter | Exponential moving average (α = 0.2). |
| Decide | Deploy when filtered deceleration > 0.35 g for 100 ms. Retract when < 0.10 g for 500 ms, never sooner than 0.8 s after deploying. |
| Act | Flap angle → servo angle through a lookup table from the linkage study (≈1.15° servo per 1° flap). |
| Log | CSV at 100 Hz over Serial, plus event lines for every deploy, rejected spike and retract. |

## Mechanical design (Autodesk Fusion)

- **Flap:** NACA 0015, 60 mm chord, 150 mm span, pivot at quarter chord.
- **Frame:** two 3 mm endplates and a base plate; the servo-side endplate carries the MG996R.
- **Linkage:** 16 mm horn and 14 mm servo arm, both at −30° when stowed, 79.5 mm pushrod. Transmission angle stays between 54° and 86° over the full travel (90° ideal, below ~40° binds).
- **Checks:** interference analysis at 0–90° flap angle and at five linkage poses, no collisions.

Servo rotation vs flap angle (from `cad/linkage_study.py`):

| Servo (° from stowed) | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 70 |
|---|---|---|---|---|---|---|---|---|
| Flap (°) | 0 | 8.8 | 17.7 | 26.5 | 35.3 | 43.9 | 52.4 | 60.5 |

## Repository

```
cad/
  build_airbrake.py     Fusion API script: builds the full parametric assembly
  linkage_study.py      four-bar analysis: servo angle -> flap angle, transmission angle
  stl/                  print files: flap, endplates, base plate, servo arm
firmware/
  ActiveAero/           main sketch: trigger, filter, button, logging
  WindTest/             load-cell drag test, stowed vs deployed
analysis/
  analyze.py            logger + reports: trigger latency, false triggers, drag
docs/
  wiring.html           wiring diagram and connection table
```

## Bill of materials

Prices are rough Indian online prices in December 2026; they vary by seller.

| Part | Qty | Approx. price |
|---|---|---|
| Arduino Nano (or Uno) | 1 | ₹250–450 |
| MPU6050 GY-521 | 1 | ₹150–280 |
| MG996R metal-gear servo (180°) | 1 | ₹300–500 |
| HX711 + 5 kg bar load cell | 1 | ₹140–350 |
| LM2596 buck converter | 1 | ₹80–150 |
| 2S Li-ion pack + holder, switch, 3 A fuse | 1 | ₹300–600 |
| 1000 µF 16 V capacitor, push button, wires | – | ₹50–100 |
| 3 mm steel rod (pivot), 1.5 mm steel wire (pushrod), M4 screws | – | ₹100–200 |
| PLA/PETG for printing | ~100 g | ₹100–200 |

Make sure the servo is the **180°** MG996R, not the 360° continuous-rotation version.

## Build

1. **Print** the flap (lying flat, span along the bed), both endplates (3–4 walls) and the base plate. Drill the pivot holes to 3.2 mm and the servo holes to 4.2 mm.
2. **Measure your servo** (flange-to-arm height, shaft position) and adjust `HORN_Z` / `SHAFT` in `cad/build_airbrake.py` if needed.
3. **Assemble:** pivot rod through endplates and flap; servo into the cutout; bend the pushrod to 79.5 mm between Z-bends.
4. **Wire** per `docs/wiring.html`. Set the buck to 6.0 V before connecting the servo.
5. **Calibrate:** upload `ActiveAero.ino`, set `SERVO_STOW` so the flap is flat, set `FWD_AXIS`/`FWD_SIGN` so braking reads positive.

## Test plan

| Test | How | Output |
|---|---|---|
| Bench | Button toggles flap; jerk the rig to a stop by hand | Basic function |
| Wind | `WindTest.ino`, rig on the load cell in front of a fan, 5 cycles of 8 s stowed / 8 s deployed | `python analyze.py wind wind1.csv` → drag increase |
| Bumps only | Ride over bumps with no braking | `python analyze.py report bumps1.csv` → false-trigger reduction |
| Braking | Hard stops, film at 240 fps | Trigger latency + mechanical deploy time |

## Safety

Bench-test first. Keep fingers clear of the linkage while powered. The servo runs from its own 6 V rail with a shared ground. Don't use this on a public road.

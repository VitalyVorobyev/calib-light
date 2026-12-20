# Cell light search on the validated objective

Measured at calib-light commit `dcd09e0d39f1a5bb05eb58b39142a2dae54f6dc0` (etendue leaf crates
at `d95ad1969dca7343c630cc89bbf65b7cc28abab4`), on a laptop, release build. No render and no
detector run anywhere: every evaluation is the analytic predictor of
`docs/measurements/cell_objective_p29.md`.

```bash
calib-light cell optimize --manifest <p29_manifest.json> --rigs rig6 --out <dir>/rig6
calib-light cell optimize --manifest <p29_manifest.json> --rigs rig3 --out <dir>/rig3
calib-light cell optimize --manifest <p29_manifest.json> --rigs rig6,rig3 \
  --start-from <dir>/rig6/rig6_search.json,<dir>/rig3/rig3_search.json --out <dir>/both
```

The manifest and the station documents it names are private; this record holds aggregates.
Defaults: 1536 Latin-hypercube samples, 8 Nelder–Mead polishes of 400 evaluations from distinct
samples, seed 29, 8 radiosity divisions in the loop, 16 for the five finalists, 8 perturbations
each. The base cell is the B90 arm's (the 1 m enclosure, the dark kit, the robot), its lights
replaced; the kit's and the robot's finishes are kept as given.

**Objective**: `max over rigs [100 (1 − yield) + 1000 · noise_px]` (κ = 1.18) plus the
penalties: glare (200 × share of views with an emitter mirrored over the pattern, judged with a
10 mm margin), saturation (200 × share above 1 %, judged at +10 % drive), veil (20 × the
relative excess over 25 DN, median over views), power (200 × the relative excess over 60 W
electrical), keep-outs (50 + 1000 × share of the lights' points in the cameras' view of the
target, the robot's base column, outside the enclosure, or a panel throwing under 0.12 m). The
light-structure term is **not** in it: it is printed as a diagnostic.

## Run time

| search | evaluations | wall clock |
|---|---|---|
| six-camera rig | 4847 | 159 s |
| three-camera rig | 4839 | 66 s |
| one station for both | 4747 | 238 s |

About 33 ms (rig6), 14 ms (rig3) and 50 ms (both) per evaluation at 8 divisions, in parallel.
8 → 16 divisions moves every finalist's loss by at most 1.8 (under 4 %).

## Winners against the known arms, same predictor

Yield of whole markers, centre noise κ·CRB, veil (median DN), Michelson, the structure
diagnostic (px, not in the objective), glare views (with the 10 mm margin), radiant / electrical
power, loss.

### Six-camera rig

| | yield | noise px | veil DN | Michelson | structure px | glare views | W rad / el | loss |
|---|---|---|---|---|---|---|---|---|
| **winner** | 89.5 % | 0.0171 | 25.9 | 0.43 | 0.114 | 0 / 36 | 20.8 / 59.3 | 28.3 |
| A (soft table) | 78.2 % | 0.0183 | 2.8 | 0.49 | 0.007 | 36 / 36 | 6.9 / 19.6 | 240.0 |
| B90 (white cell) | 72.9 % | 0.0220 | 50.5 | 0.24 | 0.142 | 0 | 30.0 / 85.6 | 154.9 |
| B90d (+ dark disc) | 84.5 % | 0.0195 | 6.4 | 0.54 | 0.121 | 0 | 40.4 / 115.5 | 220.0 |
| C90 (white kit) | 81.3 % | 0.0194 | 44.3 | 0.31 | 0.078 | 0 | 14.8 / 42.2 | 53.6 |

Winner: one 0.32 × 0.61 m panel 0.29 m above the rig, facing down (173° from up), 20.8 W
radiant, lighting the floor (ρ 0.95, a 0.14 m disc of ρ 0.64 under the rig) and two walls
(ρ 0.92, 0.95); the other two walls ρ 0.51 and 0.28, the ceiling dark (ρ 0.08). The five
finalists are the same set-up (yield 87.8–89.6 %).

### Three-camera rig

| | yield | noise px | veil DN | Michelson | structure px | glare views | W rad / el | loss |
|---|---|---|---|---|---|---|---|---|
| **winner** | 100 % | 0.0098 | 18.2 | 0.51 | 0.024 | 0 / 24 | 18.1 / 51.7 | 9.8 |
| A | 100 % | 0.0089 | 13.8 | 0.72 | 0.003 | 24 / 24 | 6.9 / 19.6 | 208.9 |
| B90 | 100 % | 0.0082 | 60.1 | 0.36 | 0.036 | 0 | 30.0 / 85.6 | 121.7 |
| B90d | 100 % | 0.0079 | 8.7 | 0.69 | 0.036 | 0 | 40.4 / 115.5 | 192.9 |
| C90 | 100 % | 0.0080 | 51.6 | 0.40 | 0.020 | 0 | 14.8 / 42.2 | 29.3 |

Winner: a 0.52 × 0.69 m panel 0.35 m up beside the working volume, facing down and sideways
(131°), 17.8 W, plus a small 0.26 W panel near the rig's plane facing sideways; walls ρ
0.18–0.87, ceiling ρ 0.11, a 0.18 m disc of ρ 0.29. On the objective alone the known arms'
noise is lower (0.0079–0.0089 px against 0.0098): the winner wins on the constraints (no glare,
veil under the ceiling, power under the cap), which every known arm breaks.

### One station for both rigs

| | rig6 yield | rig6 noise | rig3 yield | rig3 noise | veil DN rig6 / rig3 | glare views | W rad / el | loss |
|---|---|---|---|---|---|---|---|---|
| **winner** | 77.3 % | 0.0197 | 100 % | 0.0090 | 14.0 / 27.8 | 0 | 20.2 / 57.8 | 44.7 |
| A | 78.2 % | 0.0183 | 100 % | 0.0089 | 2.8 / 13.8 | 36 + 24 | 6.9 / 19.6 | 240.0 |
| B90 | 72.9 % | 0.0220 | 100 % | 0.0082 | 50.5 / 60.1 | 0 | 30.0 / 85.6 | 162.6 |
| B90d | 84.5 % | 0.0195 | 100 % | 0.0079 | 6.4 / 8.7 | 0 | 40.4 / 115.5 | 220.0 |
| C90 | 81.3 % | 0.0194 | 100 % | 0.0080 | 44.3 / 51.6 | 0 | 14.8 / 42.2 | 59.4 |

Winner: the three-camera winner's two panels moved and turned further down (157°), walls and
floor near the white cell's. The six-camera winner, started from, breaks the three-camera rig's
keep-outs (its panel stands in that rig's taller working volume and over its robot's column)
and puts 67 DN of veil on it: serving both rigs costs the six-camera rig 12 points of yield
against its own winner. B90d still predicts more six-camera yield (84.5 %) at twice the
electrical power and over the cap.

## Robustness (16 divisions; emitters moved up to ±10 mm per axis, powers ±10 %)

The perturbed figures are judged without the margins (glare, saturation), which the
perturbations stand for.

| winner | loss 8 → 16 div | objective under perturbation | largest penalty under perturbation | yield range | noise range px |
|---|---|---|---|---|---|
| rig6 | 28.4 → 28.3 | 24.9–30.7 | power 15 (sits at the cap), veil 3 | 87.2–91.5 % | 0.0164–0.0179 |
| rig3 | 9.8 → 9.8 | 9.3–10.2 | none | 100 % | 0.0093–0.0102 |
| both | 45.4 → 44.7 | 39.4–46.5 | power 9, veil 4 | rig6 74.2–79.6 %, rig3 100 % | rig6 0.0190–0.0207, rig3 0.0087–0.0095 |

None is a knife-edge: no glare appears under the perturbations, and yield moves by ±2–3 points.
The power penalty is the +10 % drive crossing the 60 W cap, not a change of the light.

Two knife-edges were found on the way and closed, which is why the checks are there:

- **LED rings slipping between the markers.** A first search (glare traced only from the
  marker centres) chose a 12-LED ring at 0.2 m: zero glare nominally, glare in 4 of 24
  three-camera views after a 10 mm shift. The LEDs' images were landing between markers. Glare
  is now also found from the emitters' mirror images (`cell::glare`), exact for points; with it
  no LED ring is among the finalists.
- **A small panel 2 cm over the floor**, facing it: loss 21 at 8 divisions, 672 at 16 (the
  spot it lights is under one radiosity patch). Panels now need a 0.12 m throw.

## Where the winners leave the validated region

Every winner leaves it, in the same ways:

- **Wall, floor and ceiling reflectances** other than the white cell's 0.9 (ceilings 0.08–0.13,
  some walls 0.18–0.51). The predictor was validated on one white cell, with and without a dark
  disc, and on an open room.
- **Large panels facing down or sideways** (0.3–0.7 m on a side). The validated lights are
  strips facing up in coves and a soft table without an enclosure.
- **A floor disc** of 0.14–0.18 m at ρ 0.25–0.64 (validated: none, or 0.25 m at ρ 0.03).
- **Indirect light from the floor.** The six-camera winner lights the target mostly by the
  floor's return. The predictor's floor return was validated only through the white cell's
  overall level.

None uses an LED ring or the soft table, and all are within 6.9–40 W radiant. What the
predictor gets wrong (the structure term, the white kit) is not exercised: the kit stays dark
and the structure term is not in the objective. Its diagnostic is 0.11 px for the six-camera
winner, near B90's 0.14 px, so if the structure term were right the winner's light error would
be no better than the white cell's.

## Limitations

- Glare is binary per view and strict ("no emitter mirrored into any camera"). Under it the
  soft table (arm A, the rendered best) is infeasible: its mirror image covers the pattern in
  every view, though its radiance is low and its veil small. A glare criterion on the mirrored
  radiance rather than on its presence would readmit it; that is a decision, not made here.
- The robot is an absorber and a vertical keep-out column at its base, not its arm: the
  six-camera winner's panel 0.29 m over the rig needs a check against the arm's reach.
- The kit's and the robot's finishes are fixed (the predictor mis-ranks a white kit).
- The search is a stochastic sampler in 45 dimensions with one seed; the joint search did not
  find on its own the set-up it found when started from the single rigs' winners
  (`--start-from`), and a different seed may find others.
- Lights that are not rectangles (soft tables, LED rings) light the walls once and are not
  bounced again (the leaf's solve takes rectangles only), as in the validation record.

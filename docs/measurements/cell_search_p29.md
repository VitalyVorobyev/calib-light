# Cell light search on the validated objective

Measured at calib-light commit `53bd45b` (etendue leaf crates at
`d95ad1969dca7343c630cc89bbf65b7cc28abab4`), on a laptop, release build. No render and no
detector run anywhere: every evaluation is the analytic predictor of
`docs/measurements/cell_objective_p29.md`.

```bash
calib-light cell optimize --manifest <p29_manifest.json> --rigs rig6 --seeds 29 --start-arms A \
  --start-from <first_search>/rig6_search.json --out <dir>/rig6
calib-light cell optimize --manifest <p29_manifest.json> --rigs rig3 --seeds 29 --start-arms A \
  --start-from <first_search>/rig3_search.json --out <dir>/rig3
```

The manifest and the station documents it names are private; this record holds aggregates.
Defaults: 1536 Latin-hypercube samples, 8 Nelder–Mead polishes of 400 evaluations from distinct
samples, 8 radiosity divisions in the loop, 16 for the five finalists, 8 perturbations each.
The base cell is the B90 arm's (the 1 m enclosure, the dark kit, the robot), its lights
replaced; the kit's and the robot's finishes are kept as given.

The concept study that followed (`docs/illumination_concepts.md`) stops the white-cell family:
this search is kept as infrastructure (the objective, the glare rule, the endpoints). The joint
station search and further seeds were not run under the rule below.

> **Correction, 2026-12-21.** The white cell was re-judged in etendue (etendue's `docs/measurements/p29_white_cell_rejudged.md`): it is not
> rejected on accuracy. Every rendered set-up calibrates the six-camera rig to the same model
> error against the truth; the cells lose to the soft table on marker-centre error (0.063–0.099
> against 0.048 px after each view's affine part, driven by the cover's veil), on power and on
> the walls' reflectance. The soft table stays the recommendation. This search stays stopped.

## The objective and the glare rule

`max over rigs [100 (1 − yield) + 1000 · noise_px]` (κ = 1.18) plus penalties. "Near-hard"
is `50 + 1000 × share`, more than the whole objective's spread once above zero.

**Glare is judged by what it does to the image**, not by whether an emitter is mirrored. The
first version of this search refused any view in which the cover mirrors an emitter over the
pattern; that excluded arm A, which the renders rank best on both rigs. Now:

1. the mirrored radiance is part of the veil, and so of the levels, the contrast, the yield,
   the noise and the soft veil ceiling (25 DN, median over views; 20 × relative excess);
2. saturation (over 1 % of markers clipped at +10 % drive) is near-hard;
3. a **veil step** is near-hard (by the share of views with one). It is looked for at the
   emitters' mirror images (the exact mirror-image check of `cell::glare`: each LED, and points
   on each flat emitter: an annulus's edges, its tapers' middles and its middle, a panel's
   centre and perimeter; the pattern widened by 10 mm). There the veil, through four points of
   the pupil's rim as in the validated veil, is sampled along four diameters of a marker's
   footprint (its outer ink radius) at a quarter of the radius. **The step is the largest
   change between neighbouring samples; the limit is 0.5 of the marker's white–black
   difference there** (`--veil-step-max-share`).

Why this measure and this limit (the largest per set-up over all views of each rig: the step's
share of the contrast, and the veil's spread over a whole footprint):

| emitter | rig6 step share | rig3 step share | spread over a footprint, rig6 / rig3 DN |
|---|---|---|---|
| arm A (annulus 0.09–0.35 m, tapers 0.10 m) | **0.37** | **0.23** | 110 / 109 |
| the same, tapers 0.15 m | 0.35 | 0.22 | 104 / 109 |
| the same, tapers 0.05 m | 0.51 | 0.49 | 120 / 105 |
| the same, tapers 0.02 m | 0.60 | 0.74 | 111 / 92 |
| the same, hard edges | 1.47 | 0.95 | 79 / 82 |
| a small hard ring (0.12–0.16 m, 1 W) | 5.8 | 4.1 | 119 / 116 |
| the first search's LED rings | 255 DN (full scale) | 253 DN | 255 / 253 |

The literal reading, the veil's change across a whole footprint, cannot tell arm A from a hard
edge: where A's outer taper is mirrored onto the pattern at grazing incidence, a 5 mm marker
spans 5–10 cm of the table (the taper's own scale) and the veil rises by up to 110 DN across
it, as much as at a hard edge. With 3 DN on that measure A fails in about half the views of
both rigs (19 of 36, 18 of 24). What differs is whether the rise is a ramp or a step, which the
short-baseline measure sees. A sits at 0.37; the limit of 0.5 passes it with a margin and fails
hard edges, compact sources and LEDs by 2× to several hundred. A finalist above 0.37 is
reported as outside the validated region.

**The LED-ring knife-edge stays closed**: the first search's LED-ring winners, scored under
this rule, have veil steps in 36 of 36 six-camera and 24 of 24 three-camera views (255 DN), and
the rig6 ring also clips 9 % (six-camera) and 36 % (three-camera) of the markers.

Other penalties as before: power (200 × relative excess over 60 W electrical); keep-outs
(near-hard): the cameras' view of the target over every pose, the robot's base column (now
0.10 m in radius: arm A's table passed 0.11 m from its axis in the twin, so the earlier 0.2 m
contradicted it), **the robot's wrist at every capture** (a capsule 0.10 m in radius from the
flange 0.25 m back along the tool's axis), the enclosure, a panel throwing under 0.12 m. The
light-structure term is still a diagnostic only.

## Arm A under the new rule

| | rig6 yield / noise px | rig3 yield / noise px | loss (penalties) |
|---|---|---|---|
| **A** (soft table) | 78.2 % / 0.0183 | 100 % / 0.0089 | **40.0 (none)** |
| B90 (white cell) | 72.9 % / 0.0220 | 100 % / 0.0082 | 162.6 (veil 28, power 85) |
| B90d (+ dark disc) | 84.5 % / 0.0195 | 100 % / 0.0079 | 220.0 (power 185) |
| C90 (white kit) | 81.3 % / 0.0194 | 100 % / 0.0080 | 59.4 (veil 21) |

A is feasible and **best of the four on the penalised loss**, on each rig and jointly, as in
the renders. It is not best on the objective alone: on rig6 B90d (35.0) and C90 (38.1) beat A
(40.1), because the predictor's yield reads B90d and C90 15 and 11 points above their renders
against A's 9 (84.5 / 81.3 / 78.2 % predicted, 69.7 / 70.6 / 69.2 % rendered), and on rig3 all
four are within 0.001 px of noise. What ranks A first in the #28 predictor is its structure
term (0.007 px against 0.08–0.14), which this objective leaves out. Not tuned.

Encoded on the search's base, A's table reaches 3 cm past the B90 box's x_max wall (r 0.35 m
against 0.32 m), so the search cannot hold A exactly and starts from it infeasible.

`cell validate` still reproduces #28's figures exactly (8 arms in 2.4 s).

## Run time

| search | evaluations | wall clock |
|---|---|---|
| six-camera rig, seed 29 | 4834 | 311 s |
| three-camera rig, seed 29 | 4744 | 97 s |
| one station for both | not run | |

About 64 ms (rig6) and 20 ms (rig3) per evaluation at 8 divisions, in parallel: the veil-step
check doubles the cost of a feasible set-up. 8 → 16 divisions moves no finalist's loss by more
than 0.03.

## Winners

Yield, noise κ·CRB, veil (median DN), steepest veil step (share of contrast), radiant /
electrical power, loss; the perturbed objective (±10 mm, ±10 %, judged without margins).

| | yield | noise px | veil DN | step | W rad / el | loss | perturbed objective |
|---|---|---|---|---|---|---|---|
| **rig6 rank 1** | 98.8 % | 0.0088 | 0.0 | 0.01 | 9.5 / 27.2 | **10.0** | 9.7–34.9 (steps, clipping) |
| rig6 rank 2 | 96.7 % | 0.0109 | 1.9 | 0.14 | 20.4 / 58.4 | 14.2 | 12.5–15.7 (clipping 51) |
| rig6 rank 3 | 90.5 % | 0.0128 | 0.0 | 0.42 | 5.3 / 15.1 | 22.4 | 21.4–27.5 (steps, clipping) |
| rig6: A | 78.2 % | 0.0183 | 2.8 | 0.37 | 6.9 / 19.6 | 40.0 | |
| **rig3 rank 1** | 100 % | 0.0045 | 0.7 | 0.09 | 8.8 / 25.3 | **4.5** | 4.5–28.2 (steps, clipping) |
| rig3 rank 3 | 100 % | 0.0063 | 0.5 | 0.26 | 5.2 / 14.9 | 6.3 | 6.2–16.3 (steps, clipping) |
| rig3 rank 4 | 100 % | 0.0087 | 17.0 | 0 | 20.9 / 59.8 | 8.7 | 8.3–9.1 |
| rig3: A | 100 % | 0.0089 | 13.8 | 0.23 | 6.9 / 19.6 | 8.9 | |

**Tables returned.** The rig6 winner is a soft table narrower and brighter than A's (annulus
0.087–0.238 m, tapers 0.07 m, 9.25 W radiant, plus a faint second table of 0.28 W), 6 mm below
the pupil plane, in a dark box (walls ρ 0.05–0.44, floor 0.16, a 0.25 m floor disc at ρ 0.11).
The rig3 winner is the same idea (two tables, 8.8 W). They beat A by 30 points of loss on rig6
(yield +21 points, noise −0.010 px) and by 4.4 on rig3 (noise −0.0044 px), at 1.4× and 1.3× A's
electrical power. The gain is mostly light level, the concept study's lesson (the station is
short of photons). **But both table winners are knife-edges**: ±10 mm or ±10 % puts a veil
step or clipping on the pattern (perturbed yield 72–99 % on rig6, 76–100 % on rig3). The
steadiest rig6 finalist (rank 2: a narrower table plus a 0.04 × 0.25 m panel tilted 53°)
still beats A by 26 points (96.7 % / 0.0109 px) at 58 W electrical, with clipping under some
perturbations; on rig3 the robust finalists (ranks 4–5, large panels facing down and sideways)
are level with A (8.7–9.0 against 8.9).

**Clearance to the robot** (least distance of any emitter point over the captures): every
table winner sits like A, 6–9 cm from the target plate and 13–16 cm from the flange at the
closest pose (A: 5.9 / 13.5 cm on rig6, 8.6 / 15.1 cm on rig3). The tables lie under the
target, so the plate passes over them; none enters the wrist keep-out.

## Where the winners leave the validated region

All of them: a soft table inside an (open-walled, dark) enclosure (validated only without);
wall and floor reflectances of 0.03–0.7 (validated: 0.9, or an open room); the rig6 rank 3's
step of 0.42 (validated: up to 0.37); the panel finalists' large panels facing down and
sideways. Per the concept study, a table's own mirror image caps how far its exposure can be
raised, and a per-pose exposure (not in this objective) is the larger gain.

## Limitations

- One seed per rig; no joint search under this rule (stopped by the concept study).
- The step measure samples the veil at a quarter of a marker's radius through four points of
  the pupil's rim: a hard edge appears as four sub-steps, each still above the limit in the
  cases measured.
- The robot is an absorber, a column at its base and a capsule at the wrist, not its arm's
  geometry.
- The kit's and the robot's finishes are fixed (the predictor mis-ranks a white kit); exposure
  is fixed per station document.

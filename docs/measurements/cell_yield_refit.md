# Yield follows relative blur: the predictor refitted on rendered arms

Measured at calib-light commit `c85b43abc7a5000288c823f86d637897359a9b5c` (etendue leaf crates
at `d95ad1969dca7343c630cc89bbf65b7cc28abab4`), on a laptop, release build. The renders, the
station documents and the per-marker rows are private, so this record holds aggregates only.

**In short.** For these rigs and this target, the soft table at its present exposure is at the
illumination ceiling. The share of markers found is set by blur relative to the marker's size.
A render at 2.5 × the exposure found the same share wherever nothing clipped. The table's mirror
image costs about 1–3 points of yield in the 24° views and at most about 1.5 points overall, so
a better light can recover no more than that. The dark-field bar search
(`docs/illumination_concepts.md`) was stopped for this reason. The predictor's yield model has
been replaced by one refitted on the renders. Its marker pixels now match the ground truth
exactly (they sat 2 px off, through the cover's refraction).

## The render at 2.5 × exposure

etendue rendered the six-camera rig's soft-table arm (A) again at 2.5 × its exposure, at the same
six poses (level at 75, 125 and 175 mm; 10° at 125 mm; 24° at 100 and 150 mm), and ran the same
detection. The findings (etendue's analysis, aggregates):

- **Where nothing clipped** (13 of the 36 views), white rose from 69 to 171 DN and the share of
  markers found stayed the same, 87 % → 86 %. Exposure bought no yield. The old decode model (a
  marker is read when its code band keeps 3 % of full scale after blur) had predicted 78 % → 99 %
  at 200 DN.
- **At 2.5 ×, the losses came from clipping.** 67 % of the lost markers had clipped pixels in
  their footprint. A marker with a clipped footprint was found 21 % of the time, any other 78 %.
- **Precision did not change**: 0.048 px after a per-view affine fit, at both exposures.

## The refit

Every marker of both datasets (4987 each, whole by etendue's rule) was joined by point id with
the predictor's per-marker figures (`calib-light cell markers`, the arm's own scene and scenario,
the photometric document at each exposure). The outcome is whether the marker was detected and
whether its footprint (0.6 of the nearest neighbour's distance) holds a pixel at full scale.

**Relative blur** is the predictor's blur σ (the lens's budget from `etendue-optics`, with the
fitted floor and the pixel) over the marker's outer radius in px along its most foreshortened
axis (the projection's least singular value). Found share in the render at the present exposure:

| relative blur | level | 10° | 24° |
|---|---|---|---|
| < 0.08 | 99 % (545) | 98 % (204) | 98 % (363) |
| 0.08–0.12 | 99 % (355) | 99 % (125) | 94 % (259) |
| 0.12–0.16 | 98 % (317) | 97 % (110) | 93 % (233) |
| 0.16–0.20 | 92 % (283) | 92 % (103) | 85 % (203) |
| 0.20–0.24 | 86 % (178) | 82 % (78) | 76 % (162) |
| 0.24–0.30 | 32 % (191) | 38 % (61) | 40 % (134) |
| > 0.30 | 0 % (568) | 0 % (66) | 0 % (449) |

Measured this way, the tilted views lose little beyond blur: at most 2–9 points at 24°. With σ
in absolute pixels, the tilted views had appeared to lose far more at the same σ.

**The model** (`cell::yield_model`) is a logistic fit on both datasets together (9974 markers):

```text
z = 4.952 − 8.692 r − 6.396 (r − 0.16)₊ − 87.20 (r − 0.25)₊ − 2.551 clipped − 5.069 step − 1.417 θ/45°
```

The terms:

- `r` is the relative blur, capped at 0.5;
- `clipped` is 1 if the footprint clips; when predicting, the predictor's own saturation is
  used, which agrees with the rendered clipping on 96 % of the markers at 2.5 ×;
- `step` is the veil's steepest step across the footprint as a share of the marker's
  white–black difference;
- `θ` is the obliquity.

The level enters only through clipping and a floor (white–black difference under 3 % of full
scale is lost; the renders' least was 14 %). Alternatives compared by AIC: σ alone 8022; relative
blur alone 6181; relative blur and clipping 4651; with the step 4387; with the obliquity 4177
(kept). A tilt indicator in place of the obliquity fitted slightly better (4157) but is not a
per-marker quantity, and adding foreshortening to the obliquity added nothing.

How well it reproduces the renders (found / model, and the mean per-view error over each
capture's six cameras):

| capture | ×1 found / model | per-view error mean / max | ×2.5 found / model | per-view error mean / max |
|---|---|---|---|---|
| 75 mm, level | 92 / 96 % | 4.2 / 12.8 | 93 / 96 % | 3.6 / 6.9 |
| 125 mm, level | 84 / 83 % | 2.6 / 3.4 | 84 / 83 % | 1.9 / 3.6 |
| 175 mm, level | 58 / 57 % | 1.0 / 1.9 | 56 / 52 % | 4.3 / 6.1 |
| 125 mm, 10° | 82 / 81 % | 1.8 / 4.6 | 76 / 72 % | 4.2 / 5.2 |
| 100 mm, 24° | 76 / 83 % | 9.3 / 30.2 | 53 / 63 % | 11.2 / 21.9 |
| 150 mm, 24° | 60 / 57 % | 3.1 / 6.3 | 31 / 41 % | 10.8 / 23.0 |
| **level views** | 68.8 / 68.3 % | 2.6 / 12.8 | 67.9 / 65.3 % | 3.3 / 6.9 |
| **tilted views** | 69.7 / 69.2 % | 4.7 / 30.2 | 48.4 / 54.5 % | 8.7 / 23.0 |

(×2.5 model columns use the predictor's own saturation.) The worst view is at 100 mm and 24°:
cameras 1 and 2 find 39 % and 51 % against 69 % and 70 % predicted. There the edge of the table's
mirror image crosses the pattern, and the model's veil-step term under-weights it.

**Out of sample.** `calib-light cell validate` on all eight P29 arms (two rigs, four lights; only
rig 6's A was in the fit) now predicts the share found within 3.3 points of the renders on every
arm. On rig 6 it predicts 67.7 / 66.0 / 67.6 / 67.3 % against 69.2 / 67.0 / 69.7 / 70.6 %
rendered; before, it predicted 78 / 73 / 85 / 81 %. On rig 3 it predicts
97.2 / 95.1 / 94.5 / 97.2 % against 96.2 / 96.8 / 96.9 / 97.1 % (before, 100 % on every arm). By
height it is within about 5 points. The rankings are unchanged from
`cell_objective_p29.md`.

## What the table's mirror image costs

| | found | model | without the veil-step term |
|---|---|---|---|
| ×1, level | 68.8 % | 68.3 % | 68.6 % (+0.3) |
| ×1, 10° | 82.1 % | 80.9 % | 81.6 % (+0.6) |
| ×1, 24° | 64.6 % | 64.3 % | 66.0 % (+1.7) |

The veil-step term is the only part of the model that depends on what the cover mirrors. Without
the model, sharp markers (relative blur < 0.06) at 24° are found 92 % of the time inside the
rendered mirror image and 97 % outside it. Over all blur, the cost against the same blur outside
the image is 0.2–0.4 points net. The one clear loss is the 100 mm, 24° capture's two cameras
above. Counting their whole shortfall as the mirror image's (41–56 markers, against this model or
against a blur-only fit outside the image) puts the cost at 2–3 points of the 24° views' yield,
and under 1.5 points over all 36 views. That is the most that any light which keeps
its mirror image off the pattern (switched dark-field bars, for example) could recover.

At 2.5 ×, removing the step term recovers 2.5–6 points, but there the step term is entangled with
clipping. Clipping costs 14–18 points at 24°, and keeping each view below clipping recovers it
under any light.

**Conclusion.** The tilted views' extra loss is relative blur and obliquity, the same under any
light, plus 1–3 points from the table's mirror image. Exposure stays a variable only to stay
below clipping and to keep the noise down; it buys no yield. For these rigs and this target the
present light at its present exposure is at the illumination ceiling, and the yield lever is
blur relative to the marker's size.

## The marker pixels: 2 px off through the cover

The predictor's marker pixels sat 2.0 px (median; p95 4.5 px) from etendue's ground truth. The
cause was the target's clear cover (1.55 mm, n = 1.52). etendue's ground truth places each
printed point where its refracted ray leaves the cover's top face (`etendue-synth`'s
`seen_through`, after calibration-rs's `TargetCover::exit_point`); the predictor projected the
print directly. It now projects the exit point (`view::cover`), and the offset is 0.000 px on
every marker of both datasets. The blur budget is still taken at the print point. The 1.55 mm
change in depth is negligible.

## The marker pitch

The e-reader shows any pattern, so the marker pitch is a free choice. Relative blur falls as
`1/pitch`. `calib-light cell pitch --plans <plans.json> --rigs rig6,rig3` predicts, over each
rig's full pose plan, the share of whole markers found, the number found per view and the
noise-limited centre error per found marker (κ·Cramér–Rao, weighted median). It uses the rig's
own soft table at its present exposure, on ringgrid's hex lattice over the same display area,
with the rings scaled with the pitch.

The pose plans were regenerated with etendue's sphere generator, as the full-volume cells had
been built (radius 150 mm, 50–300 mm, tilts 0/12/24° in four azimuths, 13 lateral offsets; every
camera sees at least 5 % of the pattern). Each was cut to its rig's working heights: rig 6
75–175 mm (114 poses), rig 3 100–300 mm (296 poses).

**Six-camera rig** (114 poses, 684 views; share found, found per view in brackets):

| | 4.0 mm (today) | 5 mm | 6 mm | 8 mm |
|---|---|---|---|---|
| markers on the target | 611 | 363 | 241 | 127 |
| all views | 68 % (87) | 75 % (58) | 81 % (42) | 87 % (23) |
| centre noise per found marker (px) | 0.0072 | 0.0064 | 0.0058 | 0.0048 |
| ≈100 mm, level | 95 % (68) | 96 % (42) | 97 % (28) | 97 % (14) |
| ≈100 mm, 12° | 92 % (68) | 94 % (42) | 95 % (28) | 96 % (14) |
| ≈100 mm, 24° | 80 % (66) | 86 % (42) | 87 % (29) | 87 % (14) |
| 150 mm, level | 67 % (99) | 76 % (67) | 83 % (49) | 93 % (28) |
| 150 mm, 12° | 65 % (99) | 74 % (67) | 81 % (49) | 90 % (28) |
| 150 mm, 24° | 59 % (102) | 67 % (70) | 73 % (51) | 81 % (29) |
| 180 mm, 12° | 56 % (82) | 62 % (51) | 72 % (40) | 86 % (23) |
| 180 mm, 24° | 56 % (133) | 65 % (93) | 73 % (69) | 85 % (43) |

**Three-camera rig** (its target already has an 8 mm pitch; 296 poses, 888 views):

| | 4 mm | 5 mm | 6 mm | 8.0 mm (today) |
|---|---|---|---|---|
| markers on the target | 507 | 333 | 219 | 152 |
| all views | 96 % (210) | 96 % (137) | 97 % (91) | 97 % (58) |
| centre noise per found marker (px) | 0.0133 | 0.0113 | 0.0098 | 0.0080 |
| 100 mm, level / 12° / 24° | 98 / 97 / 95 % (78–81) | 98 / 98 / 96 % (49–51) | 98 / 98 / 96 % (32–34) | 98 / 98 / 95 % (19) |
| 200 mm, level / 12° / 24° | 98 / 97 / 96 % (197–206) | 98 / 98 / 96 % (127–133) | 98 / 98 / 97 % (84–88) | 98 / 98 / 97 % (53–56) |
| 300 mm, level / 12° / 24° | 96 / 95 / 92 % (265–276) | 97 / 96 / 94 % (173–182) | 97 / 97 / 95 % (114–121) | 98 / 97 / 96 % (76–80) |

Reading the tables:

- **Six-camera rig.** A coarser pitch raises the share found, from 68 % to 87 % at 8 mm. At its
  far poses (150–180 mm) it roughly doubles the share. The number found per view falls
  (87 → 23), and the noise per marker drops from 0.0072 to 0.0048 px. With about 1/√N averaging
  in a calibration, 5–6 mm keeps 40–60 markers per view at a higher share. Which pitch is best
  for the calibration is a question for etendue's calibration runs, not for this table.
- **Three-camera rig.** It is blur-free at its own pitch. A finer pitch would add markers per
  view at about the same share.

**What the model cannot say.** It was fitted at one pitch (4 mm) and one ring geometry, on one
rig's renders. Scaling the pitch moves every marker along the same relative-blur curve. That is
right if ringgrid's decoding depends only on blur relative to the marker. Two things could break
it:

- the code band's own width (0.056 of the pitch here, scaled with it) may matter in absolute
  pixels: at a coarse pitch, sampling and the decoder's fixed thresholds come into play;
- ringgrid's detection (the ellipse fit, the neighbour search over the lattice) may not scale
  with the pitch.

The obliquity and veil-step terms were also fitted at that one geometry. **One render settles
it**: the six-camera rig, arm A's light at its present exposure, at its six poses, with the
pattern at 6 mm. The prediction to check is a found share of 81 % over the plan, and at the six
rendered poses the per-capture shares that `cell markers` and `cell pitch` give.

## Commands

```bash
calib-light cell markers --scene <scene.json> --scenario <scenario.json> \
  --photometric <photometric.json> --robot-meshes <meshes> --out <markers.json>
calib-light cell validate --manifest <p29_manifest.json>
calib-light cell pitch --plans <plans.json> --rigs rig6,rig3
```

`<plans.json>` names each rig's scene, the scenario with its full plan, its photometric
document and `heights_m`.

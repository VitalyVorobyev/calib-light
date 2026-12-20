# Cell objective against etendue's rendered P29 arms

> **2026-12-20.** The yield model in this record (the code-band contrast) has been replaced by a
> model refitted on renders, and the predictor now places markers where they are seen through
> the cover. The predicted yields below are the old model's. See
> `docs/measurements/cell_yield_refit.md`: with the new model the predicted share of markers
> found is within 3.3 points of the renders for each arm.

Measured at calib-light commit `5b60c959b275b7f129af219adccae52e8f9c9ea0` (etendue leaf crates
at `d95ad1969dca7343c630cc89bbf65b7cc28abab4`), radiosity 16 divisions, 2.2 s for all eight
arm-rigs on a laptop (solve 0.2–0.3 s per cell, 17–140 ms per volume of views; 8 divisions
change no figure below by more than 0.0004 px).

```bash
calib-light cell validate --manifest <p29_manifest.json>
CALIB_LIGHT_P29_MANIFEST=<p29_manifest.json> cargo test --release -p calib-light-core --lib \
  cell::validate -- --ignored
```

The arms are etendue's P29 stations (etendue `docs/measurements/p29_station_realistic.md`):
**A** soft annulus table at the pupils, no enclosure; **B90** a 1 m white cell (ρ 0.9) lit by four
cove strips, dark kit; **B90d** the same with a dark floor disc; **C90** the white cell with a
white kit at half the power. Rigs: the six-camera ring (75–175 mm) and the three-camera rig.
The documents are private; this record holds aggregates only. "Rendered" is etendue's realistic
render analysed by etendue (mean over two noise realisations); "predicted" is this crate's, with
no render and no detector run. One global constant is fitted: the detector efficiency κ = 1.18
against the Cramér–Rao bound (geometric mean of rendered white part over predicted bound). No
per-arm tuning.

## Six-camera rig

| | A | B90 | B90d | C90 |
|---|---|---|---|---|
| white DN, predicted / rendered | 69 / 72 | 99 / 108 | 94 / 79 | 108 / 98 |
| black DN, predicted / rendered | 22 / 24 | 65 / 68 | 27 / 26 | 59 / 53 |
| Michelson, predicted / rendered | 0.49 / 0.53 | 0.24 / 0.28 | 0.54 / 0.49 | 0.31 / 0.30 |
| veil DN (median), predicted / rendered probes | 2.8 / 8.3 | 50.5 / 49.2 | 6.4 / 6.7 | 44.3 / 37.1 |
| whole markers found, predicted / rendered | 78 % / 69 % | 73 % / 67 % | 85 % / 70 % | 81 % / 71 % |
| found at 75 / 100 / 125 / 150 / 175 mm, predicted | 87 / 86 / 89 / 68 / 72 % | 76 / 85 / 81 / 66 / 66 % | 100 / 99 / 97 / 75 / 72 % | 97 / 96 / 92 / 72 / 71 % |
| found by height, rendered | 93 / 76 / 84 / 60 / 57 % | 92 / 82 / 79 / 58 / 54 % | 92 / 84 / 83 / 60 / 57 % | 95 / 87 / 84 / 60 / 57 % |
| centre noise κ·CRB / rendered white part (px) | 0.0183 / 0.0130 | 0.0220 / 0.0193 | 0.0195 / 0.0163 | 0.0194 / 0.0214 |
| light structure after affine (px) | 0.0065 | 0.142 | 0.121 | 0.078 |
| light error / rendered after-affine (px) | 0.019 / 0.048 | 0.144 / 0.082 | 0.122 / 0.065 | 0.081 / 0.086 |
| rank: predicted / rendered reprojection | 1 / 1 | 4 / 3 | 3 / 2 | **2 / 4** |
| radiant / electrical power (W) | 6.86 / 19.6 | 29.97 / 85.6 | 40.42 / 115.5 | 14.78 / 42.2 |

## Three-camera rig

| | A | B90 | B90d | C90 |
|---|---|---|---|---|
| white DN, predicted / rendered | 99 / 105 | 158 / 160 | 100 / 107 | 148 / 129 |
| black DN, predicted / rendered | 24 / 20 | 73 / 72 | 20 / 26 | 64 / 55 |
| Michelson, predicted / rendered | 0.72 / 0.66 | 0.36 / 0.38 | 0.69 / 0.63 | 0.40 / 0.39 |
| veil DN (median), predicted / rendered probes | 13.8 / 10.9 | 60.1 / 54.6 | 8.7 / 4.4 | 51.6 / 41.8 |
| whole markers found, predicted / rendered | 100 % / 96 % | 100 % / 97 % | 100 % / 97 % | 100 % / 97 % |
| centre noise κ·CRB / rendered white part (px) | 0.0089 / 0.0096 | 0.0082 / 0.0086 | 0.0079 / 0.0093 | 0.0080 / 0.0105 |
| light structure after affine (px) | 0.0032 | 0.036 | 0.036 | 0.020 |
| light error / rendered after-affine (px) | 0.010 / 0.014 | 0.036 / 0.021 | 0.037 / 0.020 | 0.021 / 0.020 |
| rank: predicted / rendered reprojection | 1 / 1 | 3 / 4 | 4 / 3 | 2 / 2 |

Electrical power is radiant over the wall-plug efficiency 0.35 (an assumption of the cell
document). The rendered veil is etendue's veil probes, a separate render of the same arms.

## The gate

- **(a) Levels and contrast: met.** White within 25 % on every arm (worst: six-camera B90d
  +19 %, three-camera C90 +15 %), black within 25 % + 6 DN, Michelson within 0.07 (worst 0.06).
  Per view, levels follow the renders at most poses; at one tilted pose of the soft table the
  renders are up to twice as bright on part of the target as predicted (not explained; the
  leaf's tilted annulus irradiance was checked against a quadrature and agrees to 0.2 %).
- **(b) Ranking: met on the three-camera rig, not on the six-camera rig.** Three-camera: A best,
  C90 second, as rendered; B90 against B90d is not resolved by the renders (0.0007 ± 0.0003 px)
  and is swapped. Six-camera: A best and B90d ahead of B90, as rendered, but the white kit C90
  is ranked second where the renders put it last (every six-camera pair is resolved). Four of
  six pairs right.
- **(c) Yield by height: met in trend.** The six-camera rig loses markers at 150–175 mm in the
  prediction (66–75 % found against 76–100 % nearer) as in the renders (54–60 % against
  76–95 %); the prediction is 8–15 points high, most at the far end. The three-camera rig's
  3–4 % loss is not predicted (100 %).
- **(d) Centre precision: partly.** The noise part, κ·CRB against the rendered white part,
  is within a ratio 0.76–1.41 with one κ. The light's structure (the veil's mirrored edges after
  the affine part a photometric fit absorbs) is the right order and separates the soft table
  from the cells, but against the rendered error left after the per-view affine part it is
  about twice too large for B90 and B90d and too small for C90: the white-kit arm's error, the
  largest rendered, comes from something the predictor does not model (its veil is uniform).

**Verdict.** The predictor reproduces levels, contrast, veil, the far-end loss and the soft
table's lead; it does not rank the white kit on the six-camera rig. Per the brief, the free
light search is not built on it: a search over wall and kit reflectances would exploit exactly
the dimension the predictor gets wrong.

## What the model leaves out

- What the white kit adds to the six-camera rig's structured error (unidentified: not its veil,
  which is uniform; candidates are the robot's links in the mirror and the kit's
  interreflections with the target).
- The three-camera rig's small constant loss and the six-camera rig's 8–15 point optimism: the
  decodability model has the code band's contrast threshold only, not ringgrid's earlier stages.
- The robot's geometry: it is an absorber of its links' area, not an occluder or a mirrored
  object.
- Lights that are not rectangles (the soft table, LED rings) light the walls once and are not
  bounced again (the leaf's solve takes rectangles only); the soft table arm has no enclosure,
  so it is not affected here.

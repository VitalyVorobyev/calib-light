# Illumination concepts: a first-principles comparison before tuning

> **Correction, 2026-12-21.** The white cell was re-judged in etendue (etendue's `docs/measurements/p29_white_cell_rejudged.md`), and "the
> line to stop" below is withdrawn. That verdict rested on one cell (strips in ceiling coves, a
> dark housing) and on residuals, not on the error against the truth. With the LEDs' place, the
> kit's colour, the floor, a 150 mm service keep-out and the machine in the render opened, every
> rendered set-up calibrates the six-camera rig to the same model error against the truth
> (0.089–0.091 px plain, 0.059–0.062 px with `distortion_aware`). The light changes the
> marker-centre error, and the cover's veil drives it: the soft table 0.048 px after each view's
> affine part, a wall-washed cell with a dark kit and a dark disc 0.063 px, one with a white kit
> 0.099 px. The soft table stays the recommendation, for the cleanest images at the lowest power,
> now serviceable: luminous from r 160 to 420 mm (buildable outer 360 mm), 30 mm below the
> cameras' pupil plane, 13.0 W. The white cell is not rejected on accuracy; it loses on centre
> error, on power (32–88 W) and on its sensitivity to the walls' reflectance (167–712 W at 0.56
> instead of 0.90).

> **Correction, 2026-12-20.** A render refuted this study's central claim (that the station is
> under-exposed and a perfect light would find 99 % of the six-camera rig's markers at 200 DN).
> The soft-table arm was rendered again at 2.5 × its exposure. In the views where nothing
> clipped, white rose from 69 to 171 DN and the share of markers found did not move (87 % →
> 86 %). Where something clipped, the markers were lost.
>
> The decoding model this study rests on (a marker is read when its code band keeps 3 % of full
> scale after blur) was wrong about the level, and it has been replaced by a model refitted on
> the renders (`docs/measurements/cell_yield_refit.md`). Yield follows the blur relative to the
> marker's size, plus clipping, a veil step and the obliquity. Exposure buys none.
>
> For these rigs and this target, the soft table at its present exposure is at the illumination
> ceiling. Its mirror image costs about 1–3 points of the yield in the 24° views and at most about
> 1.5 points overall. The dark-field bar search built on this study was stopped for that reason.
>
> What still stands:
> - the mirror map (section 3: which lights the cover mirrors into the cameras);
> - the ranking of the poor options (the white cell's place in it is corrected on 2026-12-21, above);
> - precision is not an illumination problem;
> - per-pose exposure is worth having, but only to stay below clipping.
>
> Section 2's ceiling and the "short of photons" conclusion do not stand.

**In short.** The soft table is a reasonable light and nothing found here says it was a wrong
design: at the level it was rendered at, it finds as many markers as a perfect light would, and
its centre error is at the detector's own floor. But two things were not looked at before
tuning, and both matter more than any parameter of the table or of the white cell:

1. **The station is short of photons, not of a better geometry.** Predicted on the same model,
   a perfect light at the rendered level (white near 70 of 255 DN) finds 78 % of the
   six-camera rig's markers, the same as the table. At 200 DN it finds 99 %. The robot stands
   still, so exposure is nearly free. No rendered arm tested this.
2. **Every light tried so far sits inside the region the glossy cover mirrors into the
   cameras.** That caps how far its exposure can be raised and is what the white cell's error
   comes from. A different, simpler layout stays outside it: a few bars low at the sides, black
   surroundings, and the bar the target leans toward switched off for that pose. It reaches the
   ceiling for both rigs in prediction.

The white cell (with or without a dark disc, with any wall finish) is the line to stop.
*(Withdrawn 2026-12-21: not rejected on accuracy, see the correction at the top.)*
Illumination cannot improve centre precision by any amount that matters: sensor noise under a
decent light is 0.004–0.02 px against a 0.1 px goal, and what limits precision is the detector
and the lens model, on renders and on the real captures alike.

Everything below is analytic (no render, no detector run, no search), computed in 20 s by
`crates/calib-light-core/examples/illumination_concepts.rs` on the cell predictor of
`docs/measurements/cell_objective_p29.md`, at calib-light `c19e89c` plus that example (etendue
leaf crates at `d95ad19`). The station documents are private; this holds aggregates.

```bash
CALIB_LIGHT_P29_MANIFEST=<p29_manifest.json> \
  cargo run --release -p calib-light-core --example illumination_concepts
```

Two warnings apply to every yield below. The predictor's yields read 8–15 points high at the
far end of the six-camera rig against the renders, and no render has been made above about
110 DN of white, so the ceiling's 99 % is an extrapolation of its decoding model (a marker is
read when its code band keeps 3 % of full scale after blur). The rendered arms cannot test it: their ink contrast spans only 41–53 DN, over
which the six-camera rig finds 67–71 %. Section 6 names the one experiment that settles it. The predictor's "structure" figure is unreliable (twice off) and is not used
for ranking.

## 1. What a ring centre needs from light

- **Edge contrast in DN against noise.** A ring centre is fitted to four blurred circular
  edges. Its precision goes as noise over edge contrast, and worsens with blur. The marker is
  *found* only if the code band between the rings keeps enough contrast after blur. Both want
  the white level as high as the sensor takes.
- **No steps across a marker.** The detector fits paper and ink levels that vary linearly over a
  marker, so a smooth gradient moves nothing. A step does.
- **The cover is a mirror.** The reader's clear cover reflects 4–5 % of whatever lies along the
  mirrored ray (more at grazing angles), sharply (lobe under 1.3°). The e-ink's white returns
  only about 20 % at this wavelength, diffusely. So a surface as bright as the lit paper adds a
  veil of a quarter of the white level, and the *edges* of whatever is mirrored (a housing
  against a bright floor, a lens front, the rim of a light) are steps on the image.
- **Blur and 8 bits.** The six-camera rig's tilted sensors blur markers by 1–4 px away from the
  focus line; the code band goes first. The sensors are read at 8 bits with a gain that puts
  full scale at 28 % (six-camera) and 8 % (three-camera) of the full well, so they are
  shot-noise limited and quantisation is not the limit.

**What a uniform veil really costs** (one marker, sensor noise only):

| veil, as a share of the ink's white | 0 | 10 % | 25 % | 50 % | 100 % |
|---|---|---|---|---|---|
| centre noise, exposure unchanged | 1 | 1.1 | 1.2 | 1.4 | 1.6–1.7 |
| centre noise, exposure lowered to keep the same peak | 1 | 1.15 | 1.35 | 1.7 | 2.4 |

A uniform veil is cheap: even one as bright as the paper costs a factor 2.4 on a noise that is
0.004–0.02 px. A veil with edges is not: on the renders the white cells leave 0.04–0.07 px
(six-camera) and about 0.015 px (three-camera) more error than the table, in quadrature, after
each view's affine part, three to five times the noise. **The enemy is mirrored structure, not veil level.**
A furnished cell (rig, robot, lights) cannot be made uniform in the mirror; it can be made dark.

## 2. The ceiling

A perfect light: nothing mirrored, uniform, each view exposed to the same white level.

| | six-camera | three-camera |
|---|---|---|
| markers found, perfect light at the rendered level (white 70 DN) | 78 % | 100 % |
| markers found, soft table as rendered (predicted / rendered) | 78 % / 69 % | 100 % / 96 % |
| **markers found, perfect light at 200 DN** | **99 %** (98 % at the worst height) | **100 %** |
| centre noise per axis, perfect light at 200 DN | 0.0085 px | 0.0037 px |
| the same with the gain lowered to use the full well | 0.0045 px | 0.0011 px |
| centre noise, soft table as rendered | 0.018 px | 0.009 px |

- **Yield.** The six-camera rig's lost third is, on this model, lost to too little contrast in
  DN under blur, and light level buys it back. If the real detector's earlier stages lose
  blurred markers for other reasons (the 8–15 points), the true ceiling is lower; the direction
  is not in doubt, the size is.
- **Precision.** Noise is a tenth of the 0.1 px goal or less under any light without glare.
  The rendered centre error (0.10 px six-camera, 0.067 px three-camera) is the detector's
  distortion bias, the same in every arm; on the real captures the limits are the lens model
  and the display, and a noise floor two to three times the prediction that "only optics or
  exposure change". Illumination does not fix these; exposure helps the last.

## 3. The mirror map

For a small source at radius r from the rig axis and height z (z = 0 is the plane of the
entrance pupils, the target is 75–300 mm above it), the example asks whether any camera at any
planned pose sees it mirrored within 15 mm of the pattern. The full maps are in its output.

Smallest radius beyond which **no azimuth** is mirrored:

| source height z | six-camera, level | six-camera, tilts ≤ 10° | three-camera, level | three-camera, tilts ≤ 12° | any 24° tilt |
|---|---|---|---|---|---|
| +50 mm | 250 mm | 250 mm | 300 mm | 450 mm | none |
| 0 (pupil plane) | 250 mm | 300 mm | 300 mm | 500 mm | none |
| −100 mm | 350 mm | 450 mm | 350 mm | 600 mm | none |
| −200 mm | 450 mm | 600 mm | 400 mm | 700 mm | none |

As directions (a far source), measured from straight down:

| | level | tilts ≤ 10–12° | all planned poses |
|---|---|---|---|
| six-camera: mirrored up to | 41° | 58° | 88° |
| three-camera: mirrored up to | 34° | 55° | 74° |
| share of the lower hemisphere mirrored, six / three / both | 19 % / 11 % | 27 % / 19 % | 53 % / 40 % / 64 % |

What it says:

- **Level targets** mirror a cone of 35–40° about straight down. The cameras look outward and
  have a wide field, so the cone is much wider than for a copy-stand camera on the axis.
- **Tilt moves the cone by twice the tilt**, toward the side the target leans to. With 24°
  tilts in every direction there is **no ring of directions that is always free**: a static
  light that is dark-field for every pose does not exist for this pose plan.
- **Per pose the mirrored zone is only a sector.** At the pupil plane and r = 450 mm, a 24°
  pose mirrors about a fifth of the azimuths. Three of four side bars are free at any pose.
- **The soft table lies inside the zone** (r 90–350 mm at the pupil plane): its image is on the
  pattern in two thirds of the six-camera views. Its veil is small in the median (3 DN) only
  because the table is large and dim; at single markers of tilted views it reaches about 150 DN predicted
  (rendered worst views, as a median over the view, 30 and 102 DN), which is what stops its exposure being raised.
- **Serving both rigs** widens the union (64 % of the hemisphere) but not the per-pose sector.

## 4. The concepts, one instance each

Instances are hand-made, not tuned, the same hardware for both rigs. "Exposure per pose" sets
the brightest view's white to 200 DN and backs off while over 2 % of a view's markers clip.
Six-camera yields; the three-camera rig finds 96–100 % under every concept.

| concept (instance) | six-camera found, all / worst height | noise px | veil DN, median (peak) | views with a light mirrored | verdict |
|---|---|---|---|---|---|
| ceiling | 99 / 98 % | 0.0085 | 0 | 0 | |
| **(c+g) dark-field side bars, switched** (four 0.3 m bars at r 0.45 m in the pupil plane, black room; a bar is off when a camera would see it) | **99 / 96 %** | 0.0086 | 0 (0) | 0 | reaches the ceiling, both rigs |
| (c+h) the same, static, only bars the plan never mirrors | 99 / 96 % | 0.0087 | 0 (0) | 0 | same, if the plan leaves two bars free |
| (c) the same four bars, static, all on | 76 / 29 % | 0.009 | 0 (sat.) | 6 of 36 | fails at 24° tilts: a bar's image blinds a stripe and drags the exposure down |
| (c) the bars in a grey room (ρ 0.2) / light room (ρ 0.5), against the black room | about 1 / 3 points lower | +8 / +20 % | 12 / 30 | | black is enough, need not be perfect |
| (e) grazing LED ring (24 LEDs, r 0.3 m, 50 mm above the pupils) | 99 / 97 % | 0.0073 | 0 (sat.) | 6 | the same idea in more parts; LED images in tilted views, so it needs switching too |
| (a) soft table, as rendered | 78 / 68 % (rendered 69 %) | 0.018 | 3 (157) | 23 | the present state |
| (a) soft table, exposure per pose or per view | 85–87 / 69–74 % | 0.016 | 3 (190) | 23 | half of the gain; its own mirror image caps the exposure |
| (b) white cell, as rendered | 73 / 66 % (rendered 67 %) | 0.022 | 51 | 0 | |
| (b) white cell + dark disc, exposure per pose | 91 / 81 % | 0.017 | 10 (144) | 0 | yield is fine, but 0.04–0.07 px of structured error rendered, the most power and an enclosure |
| (f) LEDs on the rig between the cameras | 96 / 86 % | 0.011 | 0 (sat.) | 34 | a glare spot in every view; biased neighbours; fallback only |
| (d) copy stand, bars 45° below the target | 40–70 % | | 0 (sat.) | 10–23 | 45° is inside the mirrored cone of these rigs |

The other ideas, by estimate:

- **(g) switching, what it costs.** A driver with two to four channels and a rule the pose plan
  already determines ("the bar the target leans toward is off"). It relaxes the one thing a
  static design cannot do: be dark-field at every tilt. Per camera switching is not needed.
- **(h) pose plan and light together.** With two bars on one axis, tilts about that axis are
  free up to 24° and tilts toward a bar are limited to about 10°. Whether a calibration can
  live with that is etendue's question; switching four bars avoids asking it.
- **(i) accept a uniform veil.** Cheap in noise (the table in section 1), but the cell's veil is
  not uniform and cannot be made so. Not a design route.
- **(j) HDR / several exposures.** Not needed: the sensor is not range-limited once nothing
  bright is mirrored. Its useful relative is **averaging N frames** (√N on noise, free at a
  standstill) and a **lower gain** (1.9–3.4× less noise), if the real noise floor matters.
- **(k) wavelength.** Stay at the laser's: the lenses' focal length and distortion change with
  colour, and the calibration is for the laser. This also rules out the reader's own front
  light, otherwise the neatest source of all (nothing outside to mirror). Worth one
  measurement: the e-ink's white returns only about 20 % at 405 nm; if that is an absorption
  edge, LEDs binned a few nm longer would raise signal against veil at no cost.
- **(l) ambient light and an enclosure.** A longer exposure does not improve the ratio of
  station light to room light; only power or blocking does. With a band-pass filter at the
  laser line on the cameras, room light is negligible and no enclosure is needed. Without one,
  at exposures of tens of ms a lit room can reach tens of percent of the signal (an estimate,
  not measured), arriving from below, that is as veil: then a black skirt or curtain is needed. Not a white box. One frame
  with the station light off at the working exposure answers it.
- **(m) more.** *Per-pose auto-exposure*, with any light (section 2). *A matte black mask on the
  rig's top and the base plate* within the mirrored cone: whatever the cameras see mirrored is
  then dark, under any concept. *Predict and mask*: the pose is known, so each light's mirror
  image on the pattern is known, and markers under it can be dropped in software instead of
  switching the light. *The display as its own reference*: an all-white and an all-black page
  at a pose measure veil and shading per pixel; it costs two page refreshes per pose and is not
  needed if the mirror is dark.

Robustness and practicalities of the leading concept (switched side bars):

- **Tilt and placement.** The 15 mm margin is in the glare test; bars are 100–200 mm outside the
  level poses' zone. The switching rule follows the planned pose, so a new plan needs no new
  hardware.
- **Laser frames.** Unaffected: at their exposure the station's light adds about 1 DN, and switched
  bars can simply be off.
- **Parts and power.** Four bars, one multi-channel driver, black card. About 5 W radiant
  (15 W electrical) at exposures of 15–55 ms; the table as rendered uses 6.9 W at 5.5 ms.
- **Inside the predictor's validated region?** Partly. Direct light from rectangles in an open
  room is its simplest case and its levels and veil are validated; but light arriving 70–80°
  from the normal loses 15–40 % at the cover's surface, which the model takes as an average
  (levels optimistic, exposure makes it up), and the yield above 110 DN is not validated.
- **What the model cannot see.** Grazing light shows dust, scratches and fingerprints on the
  cover as bright specks, and may show the front-light guide's texture. Only a real photo
  tells. Lower bars (60–70° from the normal) trade this against the mirrored zone.

## 5. Ranking

1. **Raise the exposure, per pose** (any light). Not a concept, but the largest predicted gain
   and free. Do it first; it also decides how much the rest is worth.
2. **Dark-field side bars, black surroundings, switched per pose.** At the ceiling for both
   rigs; the fewest parts; no enclosure if the cameras are filtered.
3. **Soft table with per-pose exposure.** What exists. Precision at the floor; yield capped
   below the ceiling by its own mirror image. A sound fallback, and the reference arm.
4. Grazing LED ring: concept 2 in more parts, with harder glare (compact sources).
5. White cell with a dark disc: more hardware and power for a structured error the others do
   not have. LEDs on the rig, the 45° copy stand: glare by construction.

## 6. Recommendation

- **Tune concept 2, with the table as the reference.** The search should vary: the bars'
  radius (0.3–0.6 m) and height (−150…+50 mm about the pupil plane), their length, aim and
  number (2, 4 or 6), the switching groups, and the reflectance of what stays in the mirrored
  cone. It should judge on yield and noise under per-pose exposure, test glare by the exact
  mirror image over the *full* pose plans (not the representative six and eight poses), and
  require at least two bars on at every pose. It should not vary wall finishes of a white box.
- **The one experiment.** A real photo on the station, room darkened: the target level at the
  six-camera rig's far end (175 mm), lit only by one LED bar or torch held low at the side
  (65–75° from the target's normal), exposure raised until the paper reads about 200 DN;
  count decoded markers against the present light at its present exposure. It tests at once the
  load-bearing extrapolation (yield follows the light level), the real detector under blur,
  and what the model cannot see (dust and the cover under grazing light). If a render is
  preferred: one six-camera realisation of the switched-bar instance at per-pose exposure;
  it tests only the first.
- **Not to pursue.** The white cell and searches built on it (reflectance of walls, floor and
  kit): its error is structure in the mirror, which the predictor gets wrong and a search would
  exploit. *(Corrected 2026-12-21: the white cell is not rejected on accuracy; it
  loses to the soft table on centre error, power and the walls' reflectance. See the correction
  at the top.)* HDR. A copy stand at 45°. Any light on the rig. A change of wavelength.

## 7. Outside illumination (not developed here)

The owner's exclusions cost little: with nothing bright in the mirror, polarisers would add
nothing, and a matte target would only remove the need for switching. What would matter more
than any light: showing **larger markers for far and blurred poses** (the reader can display
any pattern; the code band is what blur takes first); the detector's stages before decoding,
which lose blurred markers the contrast model keeps; calibration-rs's `distortion_aware`
centres (0.10 → 0.06–0.07 px against the truth on the six-camera renders); and, on real data,
the lens model (pupil walk, blur-gradient bias) and the display's own marker errors.

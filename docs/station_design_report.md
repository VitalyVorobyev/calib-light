# Calibration light station: one static station for three sensors

One static, all-on light station for calibrating three upward-looking sensors with a robot-held
e-ink display target. Each sensor is judged **only inside its own working range**, and a station
is ranked by its **worst** sensor. Stations are judged by what the ring-grid detector does on
rendered images. Every detector number here comes from synthetic renders: it ranks stations and
says nothing about accuracy on real images.

This version replaces the one of PR #24 ("the previous report" below; it is in the git history), which judged both real rigs over one 50 … 300 mm
envelope. That envelope was wrong: it took the six-camera ring far past its range (where it is
out of focus) and left out the long-range sensor. Section 9 lists what changed.

## 1. Answer

**One station × three sensors** (real six- and three-camera rigs, nominal long-range ring; clear
bonded cover; noise seed 11). A sensor's **loss** is its weighted share of severe views plus a
quarter of its weighted share of degraded views, in percent (0 is as good as clean light
everywhere). A station's **joint loss** is its worst sensor's loss. Power is electrical, for
20 ms target frames of the six-camera ring.

| rank | station | six-camera ring, 75 … 175 mm | three-camera rig, 155 … 200 mm | long-range ring, 175 … 275 mm | joint (worst) | gates | W |
|---|---|---|---|---|---|---|---|
| 1 | **soft table r 90 … 740 mm, 525 nm** (flat part covers the 20° mirror footprint) | **2.9** (0.9 / 8.1) | 0.7 (0.1 / 2.5) | 0.2 (0.0 / 0.9) | **2.9** | pass | 72 |
| 2 | table r 90 … 250, crossed wire-grid polarisers, 405 nm | 3.5 (1.2 / 9.1) | 1.0 (0.2 / 3.1) | 0.2 (0.0 / 1.0) | 3.5 | pass | 335 |
| 3 | soft table r 90 … 350, 525 nm | 3.9 (1.4 / 10.0) | 0.8 (0.1 / 2.7) | 0.2 (0.0 / 0.9) | 3.9 | pass | 16 |
| 4 | ring of 24 LEDs, r 200, 405 nm | 4.4 (2.0 / 9.7) | 1.3 (0.1 / 4.6) | 0.4 (0.0 / 1.5) | 4.4 | pass | 9 |
| 5 | bowl reflector r 90 … 350, rising 75 mm | 4.5 (1.5 / 11.7) | 0.9 (0.1 / 3.2) | 0.6 (0.0 / 2.5) | 4.5 | **FAIL** (8 mm clearance) | 46 |
| 6 | bowl reflector, rising 150 mm | 4.7 (2.3 / 9.7) | 1.0 (0.1 / 3.3) | 0.5 (0.0 / 2.0) | 4.7 | **FAIL** (1 mm) | 47 |
| 7 | ring of 36 LEDs, r 300 | 4.9 (2.4 / 10.1) | 1.8 (0.5 / 5.4) | 0.4 (0.0 / 1.4) | 4.9 | pass | 10 |
| 8 | bowl reflector, rising 40 mm | 4.9 (2.2 / 11.0) | 0.6 (0.1 / 1.8) | 0.6 (0.0 / 2.3) | 4.9 | pass | 46 |
| 9 | **soft table r 90 … 350, 405 nm (previous recommendation)** | 5.2 (2.3 / 11.6) | 0.9 (0.1 / 3.0) | 0.5 (0.0 / 1.8) | 5.2 | pass | 39 |
| 10 | soft table r 90 … 740, 405 nm | 5.2 (2.2 / 12.2) | 0.8 (0.1 / 2.5) | 0.4 (0.0 / 1.6) | 5.2 | pass | 189 |
| 11 | soft table r 90 … 250 | 6.0 (2.6 / 13.6) | 1.2 (0.1 / 4.4) | 1.1 (0.0 / 4.5) | 6.0 | pass | 22 |
| 12 | soft table r 125 … 350 (60 mm roll-off) | 6.8 (3.9 / 11.5) | 1.0 (0.2 / 3.2) | 1.0 (0.0 / 3.9) | 6.8 | pass | 44 |
| 13 | soft table r 150 … 740 | 10.0 (7.5 / 10.2) | 1.1 (0.2 / 3.4) | 0.4 (0.0 / 1.5) | 10.0 | pass | 208 |
| 14 | soft table r 150 … 350 | 12.5 (10.6 / 7.7) | 1.1 (0.3 / 3.4) | 1.2 (0.0 / 4.8) | 12.5 | pass | 37 |
| 15 | indirect cone r 157 … 295, 75 mm high | 13.0 (6.5 / 25.8) | 5.9 (3.3 / 10.7) | 3.9 (0.2 / 14.9) | 13.0 | **FAIL** (7 mm) | 40 |
| 16 | hard table r 125 … 350 (volume study, all on) | 13.4 (6.4 / 28.0) | 3.2 (1.3 / 7.6) | 3.9 (0.3 / 14.4) | 13.4 | pass | 51 |
| 17 | soft table r 250 … 740 | 30.2 (28.2 / 7.9) | 1.1 (0.3 / 3.2) | 1.2 (0.3 / 3.9) | 30.2 | pass | 219 |
| 18 | soft table r 200 … 350 | 39.4 (34.3 / 20.4) | 12.3 (7.6 / 18.8) | 2.4 (0.6 / 7.2) | 39.4 | pass | 32 |

Cells: loss (severe % / degraded %). Unless noted, 405 nm and soft roll-offs 100 mm wide at both
edges; the 740 mm tables are flat out to 640 mm. Station ids, gates, exposures and the
per-height tables are in the command's `summary.md` (Section 11).

**The six-camera ring decides every ranking.** For every station its loss is the largest, and it
comes from its near end (75 … 100 mm) with the target tilted 24°. The three-camera rig and the
long-range ring are close to clean light under every soft or polarised station (no severe view at
all on the long-range ring under the top twelve, at most one on the three-camera rig).

**Winner and margin.** The soft table r 90 … 740 mm at 525 nm has the lowest joint loss, 2.9 %
(2.9 % again with a second noise seed). Its margin over the second, the crossed-polariser table at
405 nm, is 0.6 points on seed 11 and 0.2 points on the mean of two seeds: **not resolved by this
model**. Its margin over the best stations at 405 nm without polarisers (ring 4.3, bowl 4.3 …
4.7, soft table 4.8 … 5.0 on the two-seed mean) is about 1.4 … 2.1 points, and over the same table
type at 525 nm but only 350 mm wide about 0.9 points (on both seeds).

**What to build:**

- **At 405 nm (the lasers' wavelength): nothing changes.** The soft-edged flat diffuser table r 90
  … 350 mm stays the recommendation. Nothing cheap at 405 nm beats it beyond the noise: the bare
  ring (cheaper, but it fails on an anti-glare or air-gap cover, Section 5 of the previous
  report) and the 40 mm bowl (more power, more build) are within 0.4 … 0.7 points of it on the
  two-seed mean; the crossed-polariser table is better by about 2 points for nine times the
  power. A table of 740 mm instead of 350 mm gains nothing at 405 nm (0.2 points, noise) for five
  times the power.
- **If the target frames can be taken at 525 nm**, that is the largest single gain of the study:
  the same 350 mm table drops from 5.0 to 3.8 (two-seed means) at 16 W instead of 39 W. The large
  table then adds another 0.9 points for 72 W. Two conditions, neither verified: the white ink's
  reflectance at 525 nm (0.42) is **assumed**, and the chromatic difference of the lenses between
  525 nm target frames and 405 nm laser frames is unmeasured. Measure both before choosing 525 nm.
- **A larger dark centre hurts** (r 150: 10 … 12.5; r 200 … 250: 30 … 39), entirely through the
  six-camera ring at 75 … 100 mm.
- **Flat is as good as a bowl and cheaper.** The bowls are within the noise of the flat table (4.3
  … 4.7 against 4.8 … 5.0 on two seeds), need a curved, evenly lit reflector, and the 75 mm and
  150 mm bowls come within 8 mm and 1 mm of the swept target housing (gate: 10 mm). Only the 40 mm
  bowl passes, and it is the closest to the flat table.
- **Fixed sector patterns do not help** (Section 6): on the best table each sensor's best
  pattern is no better than all sectors on, a gain of 0.0 points; at 405 nm the patterns are
  worse by 0.3 … 6.5 points.

## 2. What is measured, simulated and assumed

| item | status | source |
|---|---|---|
| six-camera ring: camera layout, focal length, distortion, Scheimpflug tilt | **measured** | its calibration export (only aggregate geometry in this report) |
| three-camera rig: camera layout, focal length, distortion | **measured** | its calibration export |
| long-range ring: everything | **nominal design** | etendue `examples/library/rigs/ring6_laser_long.json` (invented, not a real device) |
| working ranges 75 … 175 mm (six-camera) and about 155 … 200 mm (three-camera) | **stated by the owner** | heights from the plane of the entrance pupils (see below) |
| working range of the long-range ring, 175 … 275 mm, optimum 250 mm | **nominal design** | the etendue file |
| housing-to-pupil offset of the real rigs | **unknown** | every range is taken from the pupil plane |
| focus heights 140 mm (six-camera) and 175 mm (three-camera) | **assumed** | middle of the real procedures' envelopes, as before |
| lens apertures f/4 (six- and three-camera rigs) | **assumed** | no record; f/8 on the long-range ring is its nominal design |
| display: active area, pixel pitch, housing | datasheet | 9.7″, 139.4 × 202.8 mm active, housing 173 × 236 mm |
| cover thickness | measured | calibration data |
| cover finish (clear) and bonding | **assumed** | the previous report's Section 5: they reorder ring and table |
| ink reflectance at 405 nm: white 0.20, black 0.025 | **assumed** | |
| ink reflectance at 525 nm: white 0.42, black 0.028 | **assumed, not measured** | every 525 nm row rests on it |
| sensor quantum efficiency, full well, read noise | datasheet template | IMX287 |
| diffuser throughput 0.5, reflector 0.4, LED wall-plug efficiency 0.35 (405) / 0.30 (525) | **assumed** | every power number rests on them |
| every loss, severe and degraded share | **simulated** | ring-grid detector on synthetic renders, one noise realisation per view |

## 3. Sensors and working ranges

| sensor | kind | rig in the study | working range | focus | heights sampled | views | views the detector can use under clean light |
|---|---|---|---|---|---|---|---|
| six-camera ring | 6 tilted cameras, 405 nm line lasers | real calibration export | 75 … 175 mm, **never beyond 175** | 140 mm | 75, 100, 125, 150, 175 | 630 | 609 (108 of 126 at 75 mm) |
| three-camera rig | 3 nearly parallel cameras | real calibration export | 155 … 200 mm | 175 mm | 155, 170, 185, 200 | 504 (two patterns) | 497 |
| long-range ring | 6 tilted cameras, nominal | etendue `ring6_laser_long` | 175 … 275 mm | 250 mm (its optimum) | 175, 200, 225, 250, 275 | 630 | 627 |

**Heights are from the plane of the entrance pupils.** The owner's ranges are distances from
the sensor to the target; the offset between a sensor's housing and its entrance pupils is not
known, so each range is taken as starting at the pupil plane. If the housing face sits `d` mm
above the pupils, every range moves up by `d`, which helps the six-camera ring (its near end is
where it degrades).

**Long-range ring.** calib-light cannot import an etendue library rig, so the study builds it from
the file's numbers: entrance pupils on a 103.6 mm hexagon, axes 22.5° to the rig axis meeting
250 mm ahead of the pupils, 12 mm f/8 lenses (fx 1832 px), 720 × 540 px at 6.9 µm, k₁ −0.40,
k₂ 0.15, sensor tilted −10.35°, images read from outside the ring, focused at 250 mm. It is
shown the six-camera ring's 33 × 19 ring grid (it sees at 250 mm what the short ring sees at
150 mm).

**Poses.** For every height: the target level, and tilted 12° and 24° toward three azimuths, each
centred on the axis and at the largest lateral offset that keeps the active area inside a cylinder
of radius 150 mm (as before): 21 poses per height. Weights fall from 1 in the core to 0.4 at both
ends of each range (over a fifth of the range, the volume study's weight scaled to the range), to
0.5 at 24° tilt and to 0.5 at the lateral limit.

The working ranges are an input: `--sensors <json>` (the default is
[`assets/station_design/sensors.json`](assets/station_design/sensors.json)) or
`--range <sensor>=<min_mm>:<max_mm>[@<focus_mm>]`.

## 4. Method

As in the previous report (`calib-light station-design`, `crates/calib-light-core/src/station_design/`,
`crates/calib-light-eval/src/station_design_eval.rs`): analytic emitters; the display as Lambertian
ink under a bonded cover whose face mirrors the station, traced per target point and camera and
blurred by the lens pupil; each view rendered with the camera's distortion, tilted sensor,
defocus and noise, and given to the ring-grid detector next to the same view under clean light
with the same noise. One exposure per sensor: its brightest view fills 85 % of the well at the
90th percentile of white ink plus glare. A view is **severe** when the station keeps fewer than
80 % of the clean-light markers, adds more than 0.10 px RMS, shifts the mean error by more than
0.05 px or adds a wrong identity; **degraded** at 95 %, 0.03 px, 0.03 px (thresholds unchanged).
Views with fewer than 20 clean-light markers are left out.

New in this version:

- each sensor is evaluated on its own poses only, with its own clean-light references;
- the loss and the joint (worst-sensor) score: `loss = severe % + 0.25 × degraded %`. The weight of
  the degraded share is a choice; the tables give both shares so that another weighting can be
  read off. The degraded share has a floor of a few percent under any light (a fixed exposure
  leaves some views dimmer than clean light);
- a radial luminance window shared by the segments of a curved reflector (the bowl: a parabola
  `z = rise · ((r − 90) / 260)²` in 8 conical pieces, uniformly lit, throughput 0.4), and fixed
  azimuthal sector patterns with hard or raised-cosine edges.

**Noise.** One noise realisation per view. The top eight stations were run again on the
six-camera ring with a second seed: their losses moved by 0.0 … 0.8 points (largest: the
polarised table, 3.5 → 2.7; the 740 mm table at 405 nm, 5.2 → 4.4). Treat differences below
about 1 point as unresolved.

**Nominal rigs.** With the nominal six- and three-camera rigs in place of the calibration exports
(the committed station documents), the four exported finalists keep their order: joint loss 2.6
(table 740 at 525 nm), 2.9 (polarised table), 3.5 (ring), 5.0 (table 350 at 405 nm), the
six-camera ring worst under each.

## 5. Results by question

**Two-seed means on the six-camera ring** (the deciding sensor):

| station | seed 11 | seed 12 | mean |
|---|---|---|---|
| soft table r 90 … 740, 525 nm | 2.89 | 2.92 | **2.90** |
| crossed-polariser table r 90 … 250, 405 nm | 3.48 | 2.74 | 3.11 |
| soft table r 90 … 350, 525 nm | 3.85 | 3.72 | 3.79 |
| ring of 24 LEDs, r 200 | 4.40 | 4.23 | 4.31 |
| bowl, rising 75 mm (fails the clearance gate) | 4.45 | 4.20 | 4.33 |
| bowl, rising 40 mm | 4.91 | 4.38 | 4.65 |
| soft table r 90 … 740, 405 nm | 5.23 | 4.44 | 4.83 |
| soft table r 90 … 350, 405 nm | 5.22 | 4.84 | 5.03 |

**Larger dark centre.** Moving the inner edge out from 90 mm makes things worse at once, only on
the six-camera ring and only near: with r 150 the ring loses 54 … 68 % of its views at 75 mm as
severe, with r 200 … 250 almost all of them. At 75 … 100 mm the level target mirrors the middle of
the table (radii 8 … 225 mm, table below) into the cameras; a larger hole puts its roll-off across
the pattern. Keep the inner edge as close to the head as the head allows.

**Mirror footprint and the large table.** Radius at which the cover mirrors each sensor's views
onto the pupil plane (an 11 × 11 grid over the active area, every pose of the range):

| sensor | level: smallest | level: median | level: largest | 20°: median | 20°: 95 % | 20°: largest |
|---|---|---|---|---|---|---|
| six-camera ring | 8 | 89 | 225 | 170 | 546 | 1281 |
| three-camera rig | 7 | 97 | 254 | 196 | 429 | 815 |
| long-range ring (nominal) | 6 | 110 | 253 | 253 | 636 | 991 |

Covering every view at 20° would take a table of radius 1.3 m. The large candidate is flat out to
640 mm (95 % of the views of the three sensors at 20°) with a 100 mm roll-off beyond: r 90 …
740 mm, Ø 1.5 m. At 405 nm it gains nothing over the 350 mm table (5.2 against 5.2; 4.8 against
5.0 on two seeds) for 189 W against 39 W. At 525 nm it gains 0.9 points on both seeds. The
remaining loss sits where the large table changes nothing: the near end of the six-camera ring.

**Flat or bowl.** See Section 1. To the target a bowl is the same bright extended surface as a
table, tilted toward it; its mirror image in the cover has the same roll-offs. Flat is as good
within the noise, needs no curved reflector, keeps 16 mm to the swept housing at the six-camera
ring's 75 mm (a bowl rising 75 mm keeps 8 mm, one rising 150 mm 1 mm) and needs less power
(39 W against 46 W for the same luminance, diffuser 0.5 against reflector 0.4).

**405 or 525 nm for the target frames.** Whiter ink (0.42 against 0.20, assumed) halves the
glare relative to the pattern: every table improves, the 350 mm table by 1.2 points and the
740 mm table by 1.9 points (two-seed means), at a third to a half of the power. The lasers stay at
405 nm. The cost is a chromatic difference between the calibration of the target frames and the
laser frames, which this model does not contain, and the 525 nm reflectance is not measured.

**Rings, polarisers, cone, hard edges.** As before: crossed polarisers remove the mirror image
and are the best 405 nm option at nine times the power; a ring of bare LEDs is cheap and good on a
clear bonded cover only; the cone (which also fails the clearance gate) and every hard-edged table
are the worst.

## 6. Fixed sector patterns

Could a table cut into 16 sectors of 22.5°, with a **fixed** pattern per sensor (not per pose),
beat the best all-on station? For each sensor the volume study's geometric mask (sectors within
15° of a mirror ray off) is computed for every pose of its range; the 2, 4 or 6 sectors it
switches off most often (by pose weight) are off in the pattern, with soft edges (a raised cosine
11.25° wide) or hard ones (4 off).

| sensor | all on | 2 off, soft | 4 off, soft | 6 off, soft | 4 off, hard |
|---|---|---|---|---|---|
| six-camera ring, table r 90 … 740 at 525 nm | **2.9** | 3.3 | 3.2 | 4.4 | 4.6 |
| three-camera rig, same table | **0.7** | 0.8 | 0.7 | 0.8 | 1.0 |
| long-range ring, same table | 0.2 | 0.2 | 0.2 | 0.2 | 0.8 |
| six-camera ring, table r 90 … 350 at 405 nm | **5.2** | 5.5 | 6.1 | 8.8 | 11.7 |

**Joint loss with the best pattern per sensor: 2.9 %, the same as all on: a gain of 0.0 points.**
At 405 nm the best pattern is 0.3 points worse than all on and the hard one 6.5 points worse.
The six-camera ring's remaining loss is at 75 … 100 mm and 24° tilt, where the mirror image moves
with the tilt's azimuth; a fixed pattern cannot follow it and adds edges of its own. Per-pose
switching (the volume study) is a different question and was not evaluated here.

## 7. Where each sensor degrades

Severe share % / markers kept %, best station of the ranking and the 405 nm recommendation:

| sensor, station | by height | tilt 0° | tilt 12° | tilt 24° |
|---|---|---|---|---|
| six-camera ring, table 740 at 525 nm | 75: 5.9 / 95.7 · 100: 1.2 / 99.1 · 125 … 175: 0.0 | 0.4 / 99.3 | 0.0 / 99.8 | 3.0 / 98.2 |
| six-camera ring, table 350 at 405 nm | 75: 8.4 / 91.1 · 100: 4.2 / 96.1 · 125: 1.5 / 99.3 · 150 … 175: 0.0 | 0.0 / 98.5 | 0.5 / 99.4 | 7.6 / 93.4 |
| three-camera rig, table 350 at 405 nm | 155: 0.0 · 170: 0.4 · 185 … 200: 0.0 | 0.0 | 0.0 | 0.5 / 99.9 |
| long-range ring, table 350 at 405 nm | 175 … 275: 0.0 (kept 99.1 … 99.4) | 0.0 | 0.0 | 0.0 |

- **Six-camera ring, 75 … 100 mm, 24° tilt.** The only place where any station loses features.
  At 75 mm the detector also fails under clean light in 18 of 126 views (no station can change
  that), and the views that remain hold few markers. The pupil offset matters here: if the real
  75 mm is measured from the housing, the pupil-plane heights are larger and this end improves.
- **Three-camera rig**: a single severe view at most, at 24° tilt.
- **Long-range ring**: no severe view under any soft-edged or polarised station; its loss is the
  degraded floor (a fixed exposure). It needs long target frames (below).

## 8. Exposure, power, laser frames

At the drive that gives the six-camera ring a 20 ms target frame:

| station | six-camera ms | three-camera ms | long-range ms | LED optical W | electrical W |
|---|---|---|---|---|---|
| soft table r 90 … 740, 525 nm | 20 | 19.5 | 73.5 | 21.5 | 72 |
| soft table r 90 … 350, 525 nm | 20 | 20.6 | 81.4 | 4.7 | 16 |
| soft table r 90 … 350, 405 nm | 20 | 20.7 | 81.1 | 13.7 | 39 |
| crossed-polariser table | 20 | 22.6 | 85.1 | 117 | 335 |
| ring of 24 LEDs | 20 | 19.5 | 86.0 | 3.0 | 9 |

- **The long-range ring needs about four times the exposure** (f/8 against f/4, assumed for the
  short ring): 74 … 86 ms target frames at this drive, or four times the power for 20 ms. Whether
  the robot holds the target still that long is not answered here.
- **Laser frames** (six-camera ring, 90 µs, gain 4, station left on): with 20 ms target frames the
  station adds about 1.3 … 1.9 DN of background on white ink for the tables, against stripes of
  24 … 150 DN in the real laser frames. The previous report's advice stands: constant light with
  20 ms target frames, or one enable line to switch the station off for the laser frames;
  DC-dimmed drivers.

## 9. What changed against the previous recommendation

| | PR #24 | this report |
|---|---|---|
| poses | one 50 … 300 mm volume for both rigs (six-camera ring up to 300 mm, out of focus) | each sensor in its own range; the six-camera ring never beyond 175 mm |
| sensors | two real rigs | the two real rigs and the nominal long-range ring |
| score | per-group shares, ranked by eye | per-sensor loss, ranked by the worst sensor |
| recommendation at 405 nm | soft table r 90 … 350 | **unchanged** |
| new | — | 525 nm is the largest gain if its two open questions are answered; bigger tables help only at 525 nm; larger dark centres, bowls and fixed sector patterns do not help |

The previous report's "z = 250 … 300 mm, six-camera rig" and "z = 50 mm" degradations are gone:
both were outside the ring's range. What remains is its near end.

## 10. Build and bench

The previous report's bill of materials stands for the 405 nm table (aluminium LED plate Ø 720 mm
with a Ø 170 mm hole, 405 nm mid-power LEDs under an opal diffuser 40 … 50 mm above them, roll-offs
over the inner and outer 100 mm, matte black beyond, DC-dimmed constant-current driver with an
enable input, lens hoods, IEC 62471 assessment). For the 525 nm option, a plate of Ø 1.5 m (flat to
r = 640 mm) or the same Ø 720 mm plate.

Bench measurements, in order of value:

1. **Ink reflectance at 405 and 525 nm**, white and black, against a reference white: decides
   whether 525 nm is worth it and sets the power.
2. **The chromatic difference** of a rig's calibration between 525 nm and 405 nm target frames
   (focal length, principal point, distortion): decides whether 525 nm is allowed.
3. **Cover finish** (one bare LED's reflection: point, halo, or a double image): decides whether the
   ring is an option.
4. **The housing-to-pupil offset** of the six-camera ring: moves its working range and its worst
   end.
5. **Detection at the six-camera ring's worst poses**: 75 … 100 mm, 24° tilt.
6. **Exposure of the long-range ring** and motion blur at 74 … 86 ms.

## 11. Export and reproduce

`calib-light station-design --export <ids>` writes one `StationDocument` per station (frames,
emitters with absolute radiance or power, wavelength, panel, every sensor's rig, frame exposures,
predicted levels at named poses: per sensor the near end, focus height and far end of its range,
level, and the 24° pose at the focus height). Committed, nominal rigs:
[`docs/assets/station_design/`](assets/station_design) (`table_r90_740_z0_soft100_100_525.json`,
`table_r90_350_z0_soft.json`, `ring_r200_n24.json`, `table_r90_250_z0_hard_xpol.json`) and the
sensors, `sensors.json`. Real rigs: the same documents under the git-ignored `data/` folder. The
previous report's notes on etendue's light shapes still apply (a soft table is a stack of uniform
`Annulus` lights; rings, polarisers, bowls and sector patterns have no etendue form).

```bash
cargo run --release -p calib-light-cli -- station-design \
  --rig rig6=<rig_6cam_export.json> --rig rig3=<rig_3cam_export.json> \
  --variants --sector-patterns 16 --target-exposure-ms 20 \
  --stations table_r90_350_z0_soft,table_r90_740_z0_soft100_100,ring_r200_n24,table_r90_250_z0_hard_xpol,table_r125_350_z0_hard,table_r150_350_z0_soft100_100,table_r200_350_z0_soft100_100,table_r150_740_z0_soft100_100,table_r250_740_z0_soft100_100,bowl_r90_350_h75_soft,bowl_r90_350_h150_soft,bowl_r90_350_h40_soft,table_r90_250_z0_soft,table_r125_350_z0_soft,ring_r300_n36,cone_r157_295_h75,table_r90_350_z0_soft_525,table_r90_740_z0_soft100_100_525 \
  --out-dir out/station_design/joint        # the ranking, sector patterns (about 3 h on 12 cores)

cargo run --release -p calib-light-cli -- station-design --variants --target-exposure-ms 20 \
  --stations table_r90_740_z0_soft100_100_525,table_r90_350_z0_soft,ring_r200_n24,table_r90_250_z0_hard_xpol \
  --export table_r90_740_z0_soft100_100_525,table_r90_350_z0_soft,ring_r200_n24,table_r90_250_z0_hard_xpol \
  --export-dir docs/assets/station_design --out-dir out/station_design/nominal   # nominal rigs
```

The second seed: `--sensors <six-camera ring only> --seed 12`. Without `--rig` a sensor uses its
nominal rig.

## 12. Light transport from `etendue-radiometry`: before → after

Calib-light's light-transport and readout formulas moved to `etendue-radiometry` (ADR 0006
amendment, etendue ADR 0013) in commit `6b7a46f`. The numbers above (Sections 1–9) are from
the code before that commit. The same commands were run with the binary before (`origin/main`
at `8d9297f`) and after (`6b7a46f`); aggregates only. Expected movements, from etendue ADR 0013's
migration list:
- the e-ink material's cover (`LayeredDielectric`) was 1.8–2.3× too bright;
- the bare and air-gap panels were 15 % too bright (the ink's glossy front was missing);
- the Schlick form of Smith masking was low (×0.60 at 60°/60°);
- the SNR left out the dark current;
- the camera equation took the magnification at the target, not the working f-number at the
  focus setting (2.8 % more electrons at f = 8 mm, focus 0.15 m, target 0.20 m);
- mirror points move from the ink plane to the cover's top face (about 2 mm).

**The real-rig joint ranking (Section 1) was not re-run.** The tables below are the nominal rigs
(Section 11's second command) and the volume study.

**Nominal rigs, one station × three sensors** (joint loss %, worst sensor six-camera ring in
every row; electrical W for 20 ms target frames):

| panel | station | before: loss (rank) | after: loss (rank) | W before → after |
|---|---|---|---|---|
| clear | soft table r 90 … 740, 525 nm | 2.7 (1) | 3.2 (2) | 72 → 75 |
| clear | table r 90 … 250, crossed polarisers | 2.8 (2) | 3.1 (1) | 334 → 348 |
| clear | ring of 24 LEDs, r 200 | 3.5 (3) | 3.5 (3) | 9 → 9 |
| clear | soft table r 90 … 350 | 5.5 (4) | 4.9 (4) | 39 → 40 |
| anti-glare | crossed polarisers / 740 at 525 nm / 350 / ring | 2.4 / 2.7 / 3.3 / 19.3 | 2.6 / 3.0 / 3.8 / 18.6 | 345 / 72 / 42 / 9 → 359 / 77 / 44 / 9 |
| air gap | crossed polarisers / 740 at 525 nm / 350 / ring | 2.5 / 3.7 / 6.7 / 19.6 | 3.1 / 3.6 / 7.3 / 18.5 | 166 / 38 / 16 / 5 → 184 / 42 / 18 / 5 |

- The order is unchanged on the anti-glare and air-gap panels.
- On the clear panel, the top two swap by 0.1 points. That is well below the noise of about a
  point (Section 4), so the winner is not resolved, as before.
- Power rises 3–4 % on the bonded panel. That comes from the camera equation; the bonded
  panel's diffuse transfer is unchanged. Power rises about 10 % over an air gap, from the ink's
  glossy front.
- The committed station documents in `docs/assets/station_design/` are regenerated with the
  new code. Their emitter power and predicted levels follow the new camera equation, panel
  transfer and readout; the old ones were reproduced byte for byte by the old binary.

**Volume study** (`volume-study --candidates extended --sample-grid 17`, real rigs). Severe and
degraded shares are in %, worst target and sensor:

| candidate / policy | before: rank, severe, degraded | after: rank, severe, degraded |
|---|---|---|
| T1 table n16 m3 r400 / per-camera (upper bound) | 1, 0.0, 0.3 | 1, 0.1, 1.3 |
| T1 table n12 m2 r350 / per-camera (upper bound) | 3, 0.1, 1.1 | 2, 0.2, 3.4 |
| H1 table n8 m2 r350 + rim / all on (top single shot before) | 4, 0.4, 5.5 | 12, 5.7, 8.1 |
| recommended table 8×3 r350 / balanced oracle (top single shot after) | 6, 0.4, 2.4 | 6, 3.2, 9.3 |
| recommended table 8×3 r350 / all on | 10, 0.5, 6.9 | 14, 5.9, 9.4 |
| T0 single-channel table r350 / all on | 11, 0.5, 7.1 | 17, 5.9, 9.4 |
| crossed-polariser table n16 r400 / all on | 28, 8.2, 19.1 | 22, 8.6, 19.1 |
| bowl with side wall h34 / all on | 38, 23.2, 12.1 | 39, 31.3, 11.9 |
| direct ring r160 / all on | 56, 42.2, 28.4 | 60, 47.1, 25.7 |

- The volume study's e-ink material is the `LayeredDielectric` cover. Its diffuse light falls to
  ×0.53–0.56 while its specular rises ×1.02–1.09 (exact Smith). The glare-to-diffuse ratio
  roughly doubles, and the CNR at a fixed well fill drops.
- The severe shares of the leading single-shot designs rise from about 0.5 % to 3–6 %. The top
  single-shot design changes from the table with a rim (all on) to the recommended 8 × 3 table
  (balanced oracle).
- **The severity limits (Section 2.2 of `volume_study_report.md`: CNR 31.6, GDR 1.77, …) were
  fitted on detector runs under the old cover model. They must be refitted before this
  ranking is trusted.**

**Still calib-light's, awaiting the leaf:**
- C3: polarisers.
- C6: the revolved emitter family beyond a flat ring without windows, sectors or overlapping
  ramps.
- C7: the anti-glare lobe (Gaussian, not GGX).
- C8: radiosity on arbitrary patches. The box solver does not fit an annular station, so its
  12-sweep cap stays.
- The air-gap plate's specular reflectance and transmittance per direction (the leaf keeps
  `plate` private).
- A coated cover top face (`ar_reflectance_scale` now scales the specular reflection only).
- A print transfer for directional light in (the leaf's assumes diffuse light).

**Bonded panels take no ink front**, pending an etendue decision on `PrintTransfer::with_front`
under a bonded cover. It charges the 1.57/1.5 interface its hemispherical reflectance: 1.3 % a
pass, not "a few 1e-4" as its documentation says, which makes the ink 2.8 % darker at ρ = 0.2.

## 13. Limits

- **Synthetic detector results**, one noise realisation per view: they rank stations under one
  image model; differences below about a point are noise (Section 4).
- **The cover, the ink and the 525 nm reflectance are assumed.** The previous report's Section 5
  showed that the cover's finish reorders ring and table; that sensitivity was not rerun here.
- **The working ranges start at the pupil plane**; the real offset is unknown.
- **The long-range ring is a nominal design**, not a device.
- **Stray light is not modelled** (no flare, ghosts, blooming; this flatters the ring), nor the
  head's shadow, nor light from the room and the robot.
- **The table is ideal**: Lambertian, exactly the stated profile; the bowl is uniformly lit.
- **Power** rests on the apertures, the diffuser and reflector throughputs, the LED efficiency and
  the template's quantum efficiency: a factor of two either way.
- **Exposure rule**: one exposure per sensor; a procedure that adapts it to the height would do
  better at the dim end.
- **Not answered**: the chromatic difference between 405 and 525 nm; motion blur at long target
  frames; per-pose sector switching.

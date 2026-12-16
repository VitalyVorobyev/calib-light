# Calibration light station: static design for the real rigs

One static, all-on light station for calibrating the two real upward-looking rigs with a
robot-held e-ink display target. Stations are judged by what the ring-grid detector does on
rendered images, not by a glare ratio. Every detector number here is from synthetic renders: it
ranks stations and says nothing about accuracy on real images.

For a static station this report supersedes the recommendation of
[`volume_study_report.md`](volume_study_report.md) (a sector-switched flat table). Section 8 lists
what the model cannot answer.

## 1. Answer

**Build a flat diffuser table with soft edges.** An annulus of inner radius 90 mm and outer radius
350 mm in the plane of the entrance pupils, 405 nm, whose luminance rolls off smoothly over the
outer 100 mm and the inner 100 mm instead of ending at an edge. All LEDs on, one drive level.

| | value |
|---|---|
| emitter | opal diffuser, r = 90 … 350 mm, z = 0 (pupil plane), raised-cosine roll-off 100 mm wide at both edges |
| wavelength | 405 nm (the lasers' wavelength; no chromatic shift between target and laser frames) |
| radiance of the flat part | 9.9 W m⁻² sr⁻¹ for 20 ms target frames, 20 for 10 ms |
| LED optical power | 14 W for 20 ms frames (28 W for 10 ms), assuming 50 % diffuser throughput |
| electrical power | about 40 W for 20 ms frames (80 W for 10 ms), 0.011 W cm⁻² |
| exposure, six-camera rig | target frame 20 ms, gain 1; laser frame 90 µs, gain 4, light left on |
| exposure, three-camera rig | target frame 21 ms, gain 1 (same light) |
| clearance to the swept housing | 40 mm over the required volume (gate: 10 mm) |

- **Diffuser or reflector?** Diffuser. To the target both are a bright extended surface, and the
  clear cover shows its mirror image to the cameras. An indirect cone needs height inside the
  sweep (29 mm clearance against 40 mm), wastes light and was worse in every table below.
- **What actually breaks detection** is the *edge* of that mirror image crossing the pattern, as
  on the real cell. A hard-edged table loses 9.7 % of the six-camera views of the volume to it;
  a soft-edged one loses 5.4 % and makes a quarter of the wrong marker identities.
  Softening the edges is free; making the table larger does not help (Section 4).
- **Polarised?** Crossed polarisers on a table give the best images of all (3.0 % severe, and
  that remainder is the lowest height), under every cover variant. They cost about nine times the power of the recommended table:
  335 W electrical for 20 ms frames, and wire-grid film at 405 nm. Keep them as the fallback if
  the bench shows the soft table failing; they are not needed to start.
- **A ring of bare LEDs** is as good as the polarised table on a clear bonded cover for a
  twentieth of the power, because its mirror images are a few pixels wide and mostly outside the
  fields of view. It fails on an anti-glare cover or a cover with an air gap (8 % severe, 43 %
  degraded on the real procedure), and the cover's finish is unknown. It is the cheap alternative
  *after* the bench test of Section 7 shows a sharp reflection.
- **Constant light in laser frames** works only with long target frames (Section 6): at 20 ms the
  station adds about 1.5 DN to a laser frame whose stripe peaks at 24 … 150 DN.

## 2. Inputs

| item | value | provenance |
|---|---|---|
| six-camera rig | pupils on a hexagon of radius 66 mm, tilted 22.6° toward the axis, 720 × 540 px at 6.9 µm, 8 mm lens (f ≈ 1150 px), k₁ ≈ −0.41, Scheimpflug tilt ≈ −5° | calibration export (nominal values here) |
| three-camera rig | triangle of circumradius 41 mm, 4° convergence, f ≈ 715 px, k₁ ≈ −0.35, 494 × 433 px | calibration export |
| lens aperture, filter | f/4, no bandpass filter | `Assumed` (the "405 nm bandpass" of `annular_study_report.md` has no source) |
| target | 9.7″ e-ink display, 825 × 1200 px at 0.169 mm (active 139.4 × 202.8 mm), housing 173 × 236 mm | datasheet |
| cover | 1.5 mm, n = 1.5 | thickness from calibration data; **finish and bonding `Assumed`**: clear and bonded nominal |
| ink | white 0.20, black 0.025 at 405 nm (0.42 / 0.028 at 525 nm), front n = 1.57 with a 15° gloss lobe | `Assumed` |
| patterns | coded hex ring grids: 33 × 19 at 3.992 mm (six-camera), 25 × 15 at 5.323 mm and 16 × 10 at 7.984 mm (three-camera) | as displayed in the real procedures |
| volume | cylinder r = 150 mm, z = 50 … 300 mm, tilt ≤ 24°, the whole active area inside | requirement |

The rigs of the study are the real calibration exports; the committed station documents use
nominal rigs with the same layout. The focus distance of each rig is set to the middle of its real
working range, with the tilted sensor and the defocus blur from `etendue-optics`.

**Poses.** 126 poses of the required volume (heights 50 … 300 mm in 50 mm steps; tilt 0°, 12°,
24° at three azimuths; on the axis and at the largest lateral offset the cylinder allows, about
40 mm), weighted down toward the border (0.4 at the lowest and highest height, 0.5 at 24° tilt).
Next to them the envelopes of the two real procedures: 25 poses for the six-camera rig (90 …
194 mm, tilt 0° / 10° / 20°) and 8 for the three-camera rig (168 and 178 mm, 40 mm off the axis,
tilt 12° / 24°).

## 3. Method

`calib-light station-design` (`crates/calib-light-core/src/station_design/`,
`crates/calib-light-eval/src/station_design_eval.rs`):

1. **Light.** Emitters are analytic: a surface of revolution of uniform Lambertian radiance with
   optional raised-cosine edges (table, wall, cone), or a ring of LEDs with a cosine-power beam.
   The irradiance of the target is a quadrature over the emitters.
2. **Target.** The ink is Lambertian under a bonded cover that returns part of its light
   (reflectance factor 0.088 for a bare 0.20); the cover's face reflects with Fresnel
   coefficients. For every target point (0.6 mm grid) and camera the mirror direction is traced
   back to the station, blurred by the lens pupil and by the cover's scatter lobe. Crossed films
   are followed through the reflection with the s and p amplitudes; the ink depolarises 90 %.
3. **Image.** The renderer of the volume study draws each view with the camera's distortion,
   tilted sensor, defocus and noise (`render_camera_image_with_illumination`).
4. **Exposure.** A static station gets one exposure per rig: the brightest view of the rig fills
   85 % of the well at the 90th percentile of white ink plus glare. Smaller mirror images (an LED)
   saturate.
5. **Detector.** The ring-grid detector of `calib-light-eval` runs on each view and on the same
   view under clean light (uniform, no glare, 85 % of the well) with the same noise seed. A view
   is **severe** when the station keeps fewer than 80 % of the clean-light markers, adds more than
   0.10 px RMS or shifts the mean error by more than 0.05 px, or adds a wrong identity;
   **degraded** at 95 %, 0.03 px, 0.03 px. Views with fewer than 20 clean-light markers are left
   out (they say nothing about light).

Closed-form tests cover the pieces: on-axis irradiance of an annulus and of a wall, the radii of
the annulus' mirror image on a level target, the leak of crossed films at oblique incidence, the
point-source law of an LED.

The degraded share has a floor of 5 … 10 %: the polarised table, which has no glare left, still
shows it, because a fixed exposure leaves some views dimmer than clean light. Differences of a few
points in the degraded share are noise (one noise realisation per view).

## 4. Station families

Gates: all candidates keep 10 mm to the swept housing and show no emitter to a pupil inside the
field of view (a direct ring passes with 43° to spare; lens hoods are still advisable).

**Required volume and real procedures, clear bonded cover.** Shares of views, severe / degraded,
in %. Power for 20 ms target frames.

| station | six-camera procedure | three-camera procedure | six-camera volume | three-camera volume | wrong identities | electrical W |
|---|---|---|---|---|---|---|
| table r 90–250, crossed wire-grid films | 0.0 / 5.3 | 0.0 / 4.2 | 3.0 / 9.9 | 0.1 / 3.5 | 25 | 335 |
| ring of 24 LEDs, r 200 | 0.0 / 9.3 | 0.0 / 6.2 | 3.2 / 13.0 | 0.3 / 6.2 | 8 | 9 |
| ring of 36 LEDs, r 300 | 0.0 / 7.3 | 0.0 / 4.2 | 2.5 / 13.9 | 0.7 / 6.1 | 8 | 10 |
| ring r 200 with crossed films | 0.0 / 6.7 | 0.0 / 6.2 | 3.0 / 14.9 | 0.0 / 5.0 | 12 | 62 |
| **table r 90–350, soft edges** | **0.0 / 6.7** | **0.0 / 8.3** | **5.4 / 15.9** | **0.8 / 4.5** | **24** | **39** |
| table r 90–250, soft edges | 1.3 / 5.3 | 0.0 / 8.3 | 5.3 / 17.5 | 0.8 / 6.7 | 25 | 22 |
| ring r 200, LEDs behind 16 mm opal windows | 2.0 / 32.0 | 0.0 / 54.2 | 4.0 / 34.2 | 0.5 / 40.1 | 12 | 9 |
| table + 100 mm emitting wall (canopy) | 3.3 / 21.3 | 2.1 / 4.2 | 9.4 / 29.9 | 3.2 / 10.1 | 87 | 66 |
| indirect cone r 157–295, 75 mm high | 6.0 / 26.7 | 2.1 / 22.9 | 8.9 / 38.5 | 3.2 / 14.3 | 76 | 41 |
| table r 125–350, hard edges (volume study, all on) | 4.7 / 32.0 | 0.0 / 8.3 | 9.7 / 37.8 | 5.0 / 15.4 | 110 | 51 |

**Table variants on the real procedures** (six-camera / three-camera, severe / degraded %, clear
bonded cover):

| table | six-camera | three-camera | note |
|---|---|---|---|
| r 125–350 hard | 4.7 / 28.7 | 0.0 / 12.5 | reference |
| r 125–350 soft (60 mm) | 1.3 / 10.7 | 0.0 / 6.2 | |
| r 90–250 hard | 7.3 / 37.3 | 0.0 / 18.8 | |
| r 90–250 soft (50 mm) | 1.3 / 10.0 | 0.0 / 8.3 | |
| r 90–350 hard | 7.3 / 22.7 | 2.1 / 12.5 | |
| r 90–350 soft (100 mm) | 0.0 / 6.7 | 0.0 / 14.6 | |
| r 200–350 hard | 17.3 / 26.7 | 29.2 / 35.4 | a narrow ring of diffuser is the worst table |
| r 125–450 hard | 6.7 / 26.7 | 2.1 / 6.2 | larger does not help |
| r 125–350 hard, 40 mm below the pupils | 9.3 / 32.0 | 4.2 / 14.6 | lower does not help |
| indirect cone, 25 mm high | 8.0 / 34.7 | 8.3 / 41.7 | |
| r 90–250 hard, 525 nm | 2.0 / 14.7 | 0.0 / 4.2 | whiter ink halves the glare; see below |
| r 90–250, crossed dichroic film, 405 nm | 0.0 / 10.0 | 0.0 / 4.2 | 1200 W at 10 ms: the film absorbs at 405 nm |
| r 90–250, crossed dichroic film, 525 nm | 0.0 / 6.0 | 0.0 / 4.2 | 200 W at 10 ms |

Ranking and the reason for each place:

1. **Crossed polarisers on a table.** The cover's reflection keeps the polarisation and is
   blocked; the ink's light is depolarised and half of it passes. Nothing of the mirror image is
   left (glare 1 % of white). Price: 15 % of the light arrives.
2. **Ring of small LEDs.** The mirror image of a 3 mm source is a few pixels wide; on a level
   target the images lie on a circle outside the fields of view, and a tilted target brings one or
   two into view, each costing at most a marker. This holds only while the source stays small and
   the cover stays a mirror: behind 16 mm opal windows the same ring is worse (each image covers a
   marker and still saturates), and Section 5 shows what a scattering cover does to it.
3. **Soft-edged table.** The mirror image is still there (glare about a third of white on the median) but
   has no edge to cut a marker. Recommended because it is the only cheap station that survives
   every cover variant.
4. **Canopy, cone, hard-edged table.** All show a sharp-edged bright shape in the cover. The wall
   of a canopy adds edges; the cone is a narrower, less efficient table.

**525 nm** makes any table better (white ink 0.42 instead of 0.20, a third of the power), but the
lasers measure at 405 nm and the lenses' focal length and distortion differ between the two
wavelengths. Calibrate at 405 nm unless the chromatic difference is measured and found small.

### Where the recommended station degrades

Required volume, clear bonded cover, severe % / markers kept %:

| rig | z 50 | z 100 | z 150 | z 200 | z 250 | z 300 | tilt 0° | tilt 12° | tilt 24° |
|---|---|---|---|---|---|---|---|---|---|
| six-camera, soft table r 90–350 | 16.5 / 86.6 | 4.6 / 95.1 | 0.0 / 99.2 | 0.0 / 99.9 | 9.5 / 101.1 | 7.3 / 101.0 | 4.0 / 100.1 | 4.7 / 98.8 | 7.3 / 94.8 |
| six-camera, polarised table | 11.4 / 97.4 | 0.0 / 99.3 | 0.0 / 99.8 | 0.0 / 100.0 | 4.2 / 100.9 | 7.8 / 100.6 | 2.7 / 100.2 | 3.1 / 99.8 | 3.1 / 99.7 |
| six-camera, ring r 200 | 11.0 / 96.2 | 3.1 / 98.2 | 0.0 / 99.0 | 0.0 / 99.1 | 5.3 / 99.1 | 3.2 / 99.0 | 4.5 / 99.0 | 2.5 / 99.0 | 3.7 / 97.6 |
| three-camera, soft table r 90–350 | 2.2 / 98.1 | 4.3 / 99.8 | 0.0 / 100.0 | 0.0 / 99.8 | 0.0 / 99.7 | 0.0 / 99.8 | 0.0 / 100.1 | 0.9 / 99.7 | 1.0 / 99.5 |

- **z = 50 mm** is the bad end for every station, the polarised one included. The six-camera rig
  sees 20 markers or more in 97 of 126 views there even under clean light, and the three-camera
  rig in 47 of 126; the views that remain hold few markers, so one lost marker is a large share.
  The table probably adds its own cause: the annulus' mirror image is smallest there, so its
  inner roll-off lies on the pattern.
- **z = 250 … 300 mm, six-camera rig**: far outside its real working distance (80 … 194 mm) and
  out of focus. The severe views are single wrong identities among 300 … 400 markers, under every
  station. A calibration should gate identities there regardless of light.
- **Tilt 24°** costs the soft table about 5 % of the markers (the mirror image moves by twice the
  tilt and its roll-off reaches the pattern); 100 … 200 mm at up to 12° is clean.
- Lateral offset has no effect: the active area must stay inside the cylinder, which leaves 40 mm.
- Uniformity at the fixed exposure: white ink sits at 30 % of the well on the median and 9 % in
  the dimmest view (z = 50 mm). The glare, not the ink, sets the exposure.

Inside the envelopes of the two real procedures the recommended station has no severe view with
the real rigs and 1.3 % with the nominal ones.

## 5. Sensitivity to what is assumed

Real procedures, six-camera rig, severe / degraded %:

| cover and ink | soft table r 90–350 | hard table r 125–350 | ring r 200 | polarised table |
|---|---|---|---|---|
| clear, bonded, white 0.20 (nominal) | 0.0 / 6.7 | 4.7 / 28.7 | 0.0 / 6.7 | 0.0 / 8.7 |
| anti-glare (15° lobe), bonded | 1.3 / 3.3 | 0.7 / 5.3 | 8.0 / 43.3 | 0.0 / 6.0 |
| clear with an air gap (ink gloss exposed) | 2.7 / 14.0 | 8.0 / 36.7 | 8.0 / 44.7 | 0.0 / 8.0 |
| white ink 0.15 | 2.0 / 9.3 | 8.7 / 38.7 | 0.7 / 6.0 | 0.0 / 7.3 |
| white ink 0.25 | 1.3 / 9.3 | 6.7 / 19.3 | 1.3 / 6.7 | 0.0 / 8.7 |

- **The cover's finish decides between ring and table**, and it is unknown. An anti-glare cover
  turns the table's mirror image into a smooth veil (any table works) and each LED's image into a
  bright halo over many markers (the ring fails). The soft table is the choice that does not
  depend on it.
- **An air gap** under the cover is the worst case for the table: two reflecting faces and the
  ink's own gloss lobe double the glare (0.59 of white). The soft table still has 2.7 % severe
  views; the polarised table is unaffected.
- **Ink reflectance** scales power and the weight of the glare: at 0.15 the soft table needs a
  third more light and loses 2 % of the views.
- **Lens aperture** scales power with its square; f/4 is assumed.

## 6. Laser frames

In a laser frame the station's light is a background under the stripe. Its level relative to the
white of a target frame is fixed by the two exposures alone, whatever the station:

`background / white = (90 µs × gain 4) / (t_target × gain 1) = 0.36 / t_target[ms]`

| target frame | background in the laser frame, recommended table | electrical power |
|---|---|---|
| 1 ms | 28 DN of 255 | 780 W |
| 10 ms | 2.8 DN | 78 W |
| 20 ms | 1.4 DN | 39 W |

In the real laser frames the background is 0 DN and the stripe peaks at 24 … 150 DN (medians per
camera). The model's assumed laser (3 mW, 60° fan, 0.3 mm line at 150 mm) gives 7.6 DN on white
ink, so the real lasers are several times stronger than assumed and the comparison uses the
measured stripe.

**Recommendation: constant light, two exposure settings, target frames of 20 ms.** The background
is then 1.4 DN with a white-to-black step of about 1.2 DN printed into the baseline, 5 % of the
weakest stripe. The stripe itself is modulated eight to one by the same pattern, which matters
more for its centre than this baseline. With 1 ms target frames, as in the present procedure,
constant light is not possible: the background would exceed the weakest stripes, and the table
would need 780 W. If the robot cannot hold the target still for 20 ms, switch the LED driver off
for the laser frames (one enable line, not sectors) and budget the power for the shorter frame.

The driver must be DC-dimmed: any PWM is visible to a 90 µs exposure.

## 7. Build and bench

### Bill of materials

| part | specification |
|---|---|
| LED plate | aluminium, Ø 720 mm with a Ø 170 mm hole for the head; 405 nm mid-power LEDs on a 40 … 50 mm grid over r = 100 … 340 mm, 14 W optical for 20 ms frames (28 W for 10 ms): 80 … 120 LEDs of 0.25 W class at half current |
| diffuser | opal sheet Ø 720 mm, 40 … 50 mm above the LEDs, of a grade that transmits 405 nm (standard UV-blocking acrylic and polycarbonate absorb there: check the datasheet) |
| soft edges | no bright frame at either edge: thin the LEDs out over the outer and the inner 100 mm, or lay a printed gradient mask on the diffuser; matte black beyond r = 350 mm and between the diffuser and the head |
| surroundings | matte black, featureless: everything the cover can mirror into a camera within 50° of the axis |
| driver | constant current, DC dimming, 40 … 80 W, with an enable input |
| head | lens hoods; a matte collar around the head so no lens sees the diffuser's inner edge directly |
| fallback | wire-grid polariser film over the table and crossed analysers on the lenses; about nine times the LED power |

The alternative on a verified clear, bonded cover: 24 LEDs of 1 W class at 405 nm with clear 60°
lenses on a circle of radius 200 mm in the pupil plane, aimed at the axis 150 mm up (37° above
the horizontal), 0.13 W optical each for 20 ms frames (9 W electrical in all), 1.3 W each for 2 ms
frames. No diffusers on the LEDs.

405 nm at these powers needs a photobiological assessment (IEC 62471) and most likely a shroud.

### Bench measurements, in order of value

1. **Cover finish.** Reflect one bare LED in the display and photograph it with a rig camera: a
   sharp point means a clear cover, a halo an anti-glare one; two displaced images mean an air
   gap. This decides whether the ring is an option and how much the table's edges matter.
2. **Ink reflectance at 405 nm**, white and black, against a reference white: sets the power.
3. **The table's luminance profile** once built: flat within ±10 % over r = 190 … 250 mm and no
   step steeper than the modelled roll-off (a camera image of the table through a small aperture).
4. **Detection at the worst poses**: z = 90 mm and 20° tilt for the six-camera rig, 24° for the
   three-camera rig, against the same poses with half the table masked.
5. **Lens aperture and filters** as built, and the stripe peak and background of a laser frame at
   the chosen settings.
6. **Shadow of the head** on the target at the lowest heights (not modelled).

## 8. Export for an independent renderer

`calib-light station-design --export <ids>` writes one `StationDocument` per station:

- committed, nominal rigs: [`docs/assets/station_design/`](assets/station_design)
  (`table_r90_350_z0_soft.json`, `ring_r200_n24.json`, `table_r90_250_z0_hard_xpol.json`);
- real rigs: the same documents under the git-ignored `data/` folder.

A document holds the frame conventions (station frame right-handed, `+Z` up, table plane `z = 0`,
origin at the centroid of the pupils, `a_se3_b` transforms, target front normal `(0, 0, −1)`), the
emitters with absolute radiance or LED power, wavelength, polarisers, power, the panel, the rigs,
the exposure of each frame kind, and predicted levels at six named poses: per camera, at the
centre of the active area and of its quadrants, the irradiance, the radiance of white and black
ink and of the glare, and the expected electrons of each at the frame's exposure.

**etendue's light shapes** (`Point`, `Spot`, `Area`, `Annulus`, `IndirectAnnular`):

| station | expressible? |
|---|---|
| soft-edged table | yes, as a stack of uniform `Annulus` lights: the document lists 41 rings (5 mm steps through the roll-off) with their powers. An annulus with a radial radiance profile would be the direct form and is missing. |
| hard-edged table | one `Annulus`. |
| ring of LEDs | not exactly: a `Spot` has a cone with a blend, not a cosine-power beam, and its emitter size is not the LED's. Missing: a spot with a cosine-power or tabulated intensity. |
| crossed polarisers | no: no light or camera in etendue carries a polariser. |

A cross-check within 5 % needs the same ink model on the other side (Lambertian ink under a
bonded cover, reflectance factor 0.088) and the same lens throughput; the documents' assumptions
list both.

## 9. Limits

- **Synthetic detector results.** They rank stations under one image model. They do not predict
  detection rates or centre errors on real images.
- **The cover is assumed.** Finish, bonding and the ink's reflectances are not measured; Section 5
  shows that they reorder the ring and the table.
- **Stray light is not modelled.** A saturated LED image is drawn at its geometric size: no lens
  flare, ghosts or blooming. This flatters the ring. Light scattered by the head, the robot and
  the room is absent too, and so is the head's shadow.
- **The table is ideal**: Lambertian, exactly the stated profile, no hot spots over the LEDs.
- **Directional light on the cover** enters with the hemispherical transmittance; for the ring at
  z = 50 mm this overstates the signal by up to 17 %.
- **Power** rests on f/4 lenses, 50 % diffuser throughput, 35 % wall-plug efficiency and the
  sensor template's quantum efficiency; expect a factor of two either way.
- **One noise realisation per view**, and the classes' thresholds come from the volume study.
  Shares of a few percent rest on a handful of views.
- **Exposure rule.** One exposure per rig, set by the 90th percentile of the brightest view. A
  procedure that adapts the exposure to the height would do better at the dim end.
- **Not answered:** the chromatic difference between 405 and 525 nm for these lenses; whether
  20 ms frames are free of motion blur on the robot; the laser's real power.

## 10. Reproduce

```bash
cargo run --release -p calib-light-cli -- station-design \
  --rig6 <rig_6cam_export.json> --rig3 <rig_3cam_export.json> \
  --poses real --variants --out-dir out/station_design/real          # all candidates, procedures

cargo run --release -p calib-light-cli -- station-design \
  --rig6 <rig_6cam_export.json> --rig3 <rig_3cam_export.json> \
  --stations table_r90_350_z0_soft,ring_r200_n24,table_r90_250_z0_hard_xpol \
  --target-exposure-ms 20 --export table_r90_350_z0_soft \
  --out-dir out/station_design/volume                                # finalists, whole volume

cargo run --release -p calib-light-cli -- station-design \
  --rig6 <rig_6cam_export.json> --rig3 <rig_3cam_export.json> --poses real \
  --panels anti_glare,clear_air_gap,clear_white15,clear_white25 \
  --stations table_r90_350_z0_soft,ring_r200_n24 --out-dir out/station_design/panels
```

Without `--rig6` / `--rig3` the command uses the nominal rigs. A view takes about 0.3 s on eight
cores; the whole volume is 1710 views per station.

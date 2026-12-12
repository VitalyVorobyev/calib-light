# Engineering Handoff: Photometric Simulation & Optimization of Glare-Free Sectorized Light Table for Active E-Ink Calibration

**Target Agent:** Implementation / Simulation Agent (Opus / Neon)  
**Objective:** Implement a new scenario in the existing photometric simulation framework to model, validate, and optimize a flat, flush, 8-sector diffuse illumination table for a cobot-mounted active E-Ink calibration target (`ED103TC2`) viewed by an upward-looking Scheimpflug laser-triangulation sensor at **405 nm** and **525 nm**.

---

## 1. System Context & Problem Statement

* **Sensor:** Upward-looking laser triangulation head (one or more Scheimpflug cameras + laser line projectors) mounted flush at $z = 0$, looking toward $+z$. Cameras have narrowband bandpass filters (typically ~20 nm FWHM) matched to **405 nm** or **525 nm**.
* **Calibration Target:** Cobot-mounted slim "booklet" active E-Ink target (`ED103TC2`, bare rigid glass, no frontlight/touch/cover glass).
  * **Active area:** $209.66 \times 157.25\text{ mm}$ ($1872 \times 1404\text{ px}$, $112\text{ }\mu\text{m}$ pitch, 16 grayscale levels).
  * **Outer housing:** $288 \times 188 \times 9.6\text{ mm}$ (bezel-free optical face).
* **Acquisition Mode (Frame 1 — Target Pose):** Laser OFF, diffuse light table ON. Camera captures anti-aliased calibration rings on the E-Ink panel. *(Frame 2 turns the light table OFF, switches E-Ink to solid white, and captures the laser line; Frame 2 is not the primary bottleneck here, though 405 nm reflectance matters.)*
* **Core Optical Problem:** The bare E-Ink top PET anti-glare film exhibits a Fresnel specular reflection ($R_s \approx 4\text{–}9\%$) broadened into a $\pm 10^\circ\text{–}15^\circ$ specular lobe. Because E-Ink's native diffuse contrast is modest (~15:1), any bright light source falling inside the camera's specular reflection cone creates a veiling glare that degrades ring contrast and biases sub-pixel ring centroids.
* **Proposed Solution:** A **flat, coplanar, 8-sector diffuse light table** mounted flush at $z \le 0$ around the sensor. Because coplanar sectors have zero view factor to one another, turning OFF the 1–2 sectors hit by the camera's specular reflection ray (computed from the cobot's known pose) creates a true dark-field notch ($L_{\text{spec}} \approx 0$) while leaving 75–87.5% of the table active.

---

## 2. Coordinate System & Baseline Geometry

Define the world frame with the sensor optical window centered at the origin $(0, 0, 0)$ and optical axis along $+z$:

| Component | Baseline Dimensions | Placement / Constraints |
|---|---|---|
| **Light Table (Outer)** | $\varnothing 700\text{ mm}$ ($R_{\text{out}} = 350\text{ mm}$) | Top emitting surface strictly flush at $z = 0$ (no raised rim/skirt; at $Z = 100\text{ mm}$ and $\alpha = 30^\circ$, target edge clearance is only 28–53 mm). |
| **Central Sensor Well** | $\varnothing 190\text{ mm}$ ($R_{\text{in}} = 95\text{ mm}$) | Inner cutout around sensor head. Matte-black light baffle wall. |
| **Sector Partitioning** | $N = 8$ radial sectors ($45^\circ$ each) | Azimuthal boundaries at $\phi_k = k \cdot 45^\circ$ (or offset by $22.5^\circ$—test symmetry). Infinitely thin opaque black dividers between sectors underneath the diffuser (zero inter-sector crosstalk). |
| **E-Ink Target Plane** | Active: $209.66 \times 157.25\text{ mm}$ | Positioned by cobot at center $(x_t, y_t, Z)$ with surface normal $\vec{n}$ pointing generally toward $-z$. |

### Working Pose Envelope to Simulate
* **Height ($Z$):** $100\text{ mm}$ to $350\text{ mm}$ (sample at $100, 150, 225, 300, 350\text{ mm}$).
* **Tilt Angle ($\alpha$):** $0^\circ$ to $30^\circ$ from horizontal (sample at $0^\circ, 10^\circ, 20^\circ, 30^\circ$).
* **Azimuth ($\phi$):** $0^\circ$ to $360^\circ$ (at minimum $0^\circ, 22.5^\circ, 45^\circ$ to capture worst-case sector boundary alignment).
* **Lateral Offset $(x_t, y_t)$:** Centered $(0,0)$ plus worst-case off-axis shifts within the camera FOV.

---

## 3. Optical & Material Models

Implement spectral simulation separately at **$\lambda_1 = 525\text{ nm}$** and **$\lambda_2 = 405\text{ nm}$**.

### 3.1 Bare E-Ink (`ED103TC2`) Surface BRDF
Model the E-Ink surface as a two-lobe BRDF: **Lambertian diffuse pigment ($\text{TiO}_2$ / carbon black) + glossy microfacet specular (PET anti-glare film)**:

$$f_r(\vec{\omega}_i, \vec{\omega}_o; \lambda) = \frac{\rho_d(\lambda)}{\pi} + F(\theta_h, n_{\text{PET}}) \cdot f_{\text{spec}}(\vec{\omega}_i, \vec{\omega}_o; \sigma_{\text{AG}})$$

* **Index of refraction (PET film):** $n_{\text{PET}} \approx 1.57$ (use Schlick or exact unpolarized Fresnel).
* **Anti-glare roughness:** Microfacet GGX or Beckmann roughness calibrated so the specular lobe FWHM is **$\sim 15^\circ\text{–}20^\circ$** (run sensitivity sweep for $\sigma_{\text{AG}} \in [5^\circ, 15^\circ, 25^\circ]$ to cover smoother/rougher PET finishes).
* **Diffuse reflectance $\rho_d(\lambda)$:**
  * **At 525 nm:** White $\rho_{w} = 0.42$, Black $\rho_{b} = 0.028$ (native contrast $\approx 15:1$).
  * **At 405 nm:** Parameterize white reflectance as $\rho_{w} \in [0.15, 0.25]$ (due to rutile $\text{TiO}_2$ band-edge absorption and PET UV-cut roll-off), Black $\rho_{b} = 0.025$.

### 3.2 Light Table Emitter & Diffuser
* **Diffuser:** UV-transparent skived PTFE (0.8–1.0 mm) on low-iron glass. Model top surface as an **ideal Lambertian emitter** (cosine-weighted radiance $L_{\text{src}}$) when a sector is ON, and a matte white passive reflector ($\rho_{\text{PTFE}} \approx 0.85$ at 525 nm, $0.80$ at 405 nm) when OFF.
* *Note:* Verify in simulation that because the sectors are coplanar, direct inter-sector irradiance is zero, and secondary bounce from the target back to an OFF sector and back to the camera is negligible.
* **Central Baffle / Sensor Housing:** Matte black, $\rho \le 0.02$ (e.g., optical flock).

### 3.3 Camera & Bandpass Filter Model
* Use the actual Scheimpflug camera intrinsics/extrinsics from the existing simulation environment (or parameterize camera position $\vec{p}_c$, viewing rays, aperture $f/5.6$, pixel pitch $3.45\text{ }\mu\text{m}$).
* Include spectral transmission of the narrowband filter ($\text{FWHM} \approx 20\text{ nm}$):
  * 525 nm LED ($\text{FWHM} \approx 30\text{ nm}$) $\rightarrow \sim 60\%$ filter pass-through.
  * 405 nm LED ($\text{FWHM} \approx 15\text{ nm}$) $\rightarrow \sim 80\%$ filter pass-through.

---

## 4. Sector-Switching Algorithm (To Implement & Validate)

For each cobot pose $(R, \vec{t})$ and each camera $c$ at position $\vec{p}_c$:

1. Sample a grid of points $\{\vec{q}_j\}$ across the active E-Ink target area (e.g., $5 \times 5$ grid including corners and center).
2. For each point $\vec{q}_j$:
   * Compute incoming view vector from camera: $\vec{v}_j = \text{normalize}(\vec{q}_j - \vec{p}_c)$.
   * Compute specular reflection vector off the target plane (normal $\vec{n}$):
     $$\vec{r}_j = \vec{v}_j - 2(\vec{v}_j \cdot \vec{n})\vec{n}$$
   * Expand $\vec{r}_j$ into a cone of half-angle $\gamma_{\text{margin}}$ (baseline $\gamma_{\text{margin}} = 15^\circ$ to account for the PET specular lobe).
   * Intersect the cone with the light table plane $z = 0$ (for rays with $r_{j,z} < 0$).
3. Any sector $k \in \{0, \dots, N-1\}$ whose annulus region ($R_{\text{in}} \le r \le R_{\text{out}}$) overlaps the projected specular footprint of **any** target point $\vec{q}_j$ (for **any** active camera $c$) is switched **OFF** (`mask[k] = 0`). All other sectors remain **ON** (`mask[k] = 1`).
4. *Fallback rule:* If the specular cone covers all sectors (unlikely at $\alpha \le 30^\circ$), keep the sectors with the largest angular distance from $\vec{r}_j$ ON.

---

## 5. Simulation Outputs & KPIs

For every pose $(Z, \alpha, \phi)$ and wavelength $\lambda$, compute across the entire active E-Ink area:

1. **Glare-to-Diffuse Ratio (GDR):**
   $$\text{GDR}(x,y) = \frac{L_{\text{spec}}(x,y)}{L_{\text{diff, white}}(x,y)}$$
   * *Acceptance target:* $\max(\text{GDR}) < 0.05$ (less than 5% specular contamination anywhere on the active area).
2. **Effective Ring Contrast:**
   $$C_{\text{eff}}(x,y) = \frac{L_{\text{diff, white}} + L_{\text{spec}}}{L_{\text{diff, black}} + L_{\text{spec}}}$$
   * *Acceptance target:* $\min(C_{\text{eff}}) \ge 10:1$ at 525 nm (and $\ge 6:1$ at 405 nm assuming $\rho_w = 0.20$).
3. **Irradiance Uniformity across Target:**
   $$U = \frac{E_{\min}}{E_{\max}} \quad \text{and} \quad \text{CV} = \frac{\sigma_E}{\mu_E}$$
   * *Acceptance target:* $U \ge 0.70$ within any single pose; $\le 2.0\times$ mean irradiance variation across the full $Z \in [100, 350]\text{ mm}$ range (so a single fixed exposure or minimal exposure adjustment works across all poses).
4. **Required Radiance & Electrical Power:**
   * Back-calculate required emitter radiance $L_{\text{src}}$ ($\text{W}\cdot\text{sr}^{-1}\cdot\text{m}^{-2}$) and total electrical power (assuming LED wall-plug efficiency $\eta_{\text{LED}} \approx 0.30$ at 525 nm, $0.35$ at 405 nm, and cavity+PTFE efficiency $\eta_{\text{opt}} \approx 0.50$) to reach 70% sensor full-well at $t_{\text{exp}} = 20\text{ ms}$.

---

## 6. Optimization Parameter Sweep

Run a systematic sweep to find the minimum-footprint, highest-uniformity design that meets all KPIs:

| Variable | Sweep Range | Goal |
|---|---|---|
| **Outer Diameter ($2 R_{\text{out}}$)** | `500, 600, 700, 800 mm` | Find smallest diameter that maintains $U \ge 0.70$ and sufficient irradiance at $Z = 350\text{ mm}$. |
| **Sector Count ($N$)** | `6, 8, 12` | Trade off wiring/control complexity vs. percentage of table remaining ON during glare-notching. |
| **Radial Rings ($M$)** | `1 (single annulus) vs. 2 (inner/outer)` | Check if splitting into 2 concentric rings (e.g., $R \in [95, 210]$ and $[210, 350]\text{ mm}$) significantly improves uniformity at $Z = 100\text{ mm}$ or reduces lost flux when notching. |
| **Glare Margin ($\gamma_{\text{margin}}$)** | `10°, 15°, 20°` | Find tightest margin that keeps $\max(\text{GDR}) < 0.05$ across $\sigma_{\text{AG}} \in [5^\circ, 25^\circ]$. |
| **Baseline Comparison** | `All-ON (no switching)` vs. `Sector-Switched` | Quantify exact contrast gain of sector switching vs. a passive uniform diffuser. |

---

## 7. Expected Deliverables from Implementation Agent

1. **Simulation Scene & Script:** Reproducible scenario integrated into the existing photometric simulation codebase.
2. **Sector-Mask Controller Module:** Standalone function `compute_sector_mask(target_pose, camera_poses, table_cfg) -> bitmask` ready for reuse in the real calibration software.
3. **Optimization Report (Markdown + Plots):**
   * Heatmaps of $\text{GDR}$, $C_{\text{eff}}$, and $E(x,y)$ on the E-Ink target at worst-case poses ($Z = 100\text{ mm}, \alpha = 30^\circ$ and $Z = 350\text{ mm}, \alpha = 30^\circ$).
   * Trade-off table comparing `All-ON` vs. `6 / 8 / 12 sectors` and `1 vs. 2 radial rings`.
   * Final recommended geometry ($R_{\text{out}}$, $N$, $M$, $\gamma_{\text{margin}}$) and electrical power spec per sector for both 405 nm and 525 nm.
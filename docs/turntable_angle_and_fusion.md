# Turntable angle correction and 3D summing: algorithm spec

Status: spec only, written 2026-12-05, no code yet. Updated 2026-12-09: the turntable and tilt axes now come from the rim dots (A2). The numbers are estimates, not measured. Check them on the stage 1 rig.

> **Review 2026-12-05** (details: [`../../docs/review_2026-12-05.md`](../../docs/review_2026-12-05.md)). Changes in this file are marked *(review)*.
>
> **1. Pixel size.** Sections E, G and G8 use 0.119–0.12 mm per row. That is the 6 mm lens at 207 mm. But 207 mm is the laser's distance to the axis; the cameras are about 239 mm from the part, and the design lens is 4 mm (`../../docs/design.md`).
>
> | | Used in this spec | 6 mm lens at 239 mm | 4 mm lens at 239 mm (design) |
> |---|---|---|---|
> | mm per row | 0.119 | 0.137 | 0.206 |
> | View (across × along the line) | 130 × 173 mm | 150 × 200 mm | 224 × 300 mm |
> | Rows on a 100 mm tall part | 840 | 730 | 485 |
> | Samples per frame (2 cameras) | 1,680 | 1,460 | 970 |
> | Frames and scan time for the same number of samples | 1× | 1.15× | 1.7× |
> | Plain detail along the line (2.5 rows) | 0.30 mm | 0.34 mm | 0.5 mm |
>
> Read the numbers in E, G and G8 with this table until the lens is decided.
>
> **2. Two samples per row.** "Samples per frame = 2 cameras × rows" (G8) is true only when each camera makes its own points with the laser plane (D1). Stereo alone gives one point per row.
>
> **3. New parts:** A4 (laser plane), A5 (stepper error map), B10 (when the part hides the dots), D1 steps 2–3.
>
> **4. Order of work.** Sections G and H improve noise and detail. Do them after stage 1 has a measured accuracy ([`../../docs/calibration_plan.md`](../../docs/calibration_plan.md)).

Context:
- **No encoders on either axis (decided 2026-12-05).** The steppers move roughly (about ±0.1°), and the cameras measure the real turntable angle θ (B1–B8) and the tilt φ (B9) at every stop from **72 white dots on a 45° bevel round the rim** of the Ø210 turntable (changed 2026-12-05 from 36 dots at r = 72 on the top of a Ø160 disc). The dots sit at r = 102.5 mm, 2.5 mm below the top, every 5°, Ø4, with four Ø5.5 index dots at 0/90/180/270°, printed flush. The top stays clean. Visibility check: `house/quick_concept/check_dots.py`.
- Every frame gives **one laser profile**: one point per image row the line crosses, per camera.

## A. One-time calibration (per rig; again after a rebuild)

**A1. Cameras.** ChArUco calibration of both cameras gives the lens model (fx, fy, cx, cy, distortion) and the pose between the cameras (stage 1, experiment 4).

**A2. Turntable axis, tilt axis and dot table, all from the rim dots** *(changed 2026-12-09: was a ChArUco board on the turntable, with A2b and A3 as separate steps)*.
The board is now used only for the cameras (A1). The axes come from the same dots that every scan measures (B6, B9), so calibration and scanning share one reference. No board to place and no board thickness to measure. Once the motors are in, the scanner can run this by itself on an empty turntable ("automatic calibration" in the UI).
1. **Frames.** Empty turntable, laser off, 450 nm LED on. One marker frame per camera at every 5° of a full turn, at the tilts −30, −15, 0, +15 and +30° (5 × 72 = 360 stops). Stage 1 (no tilt): φ = 0 only, and the tilt axis is skipped.
2. **Dots.** Detect them as in B3, with the search band projected from the CAD values, and match them by the index dots (B5).
3. **Model.** For dot i seen by camera c at stop k:
   pixel = project_c( T_c←tilt · Rot_tiltaxis(φₖ) · T_tilt←tt · Rot_z(θₖ) · Xᵢ )
   Unknowns:
   - the tilt axis in the camera frame (direction and point);
   - the turntable axis on the tilt arm, T_tilt←tt (direction and point);
   - each dot's position Xᵢ in the turntable frame (3 values each; this replaces the old dot table step and removes the printing errors);
   - θₖ and φₖ at every stop.
   Fixed: the lens models and the pose between the cameras (A1). **The scale comes from A1** (the camera baseline); the dot positions are not trusted in absolute terms.
   Gauge: θ = 0 at dot 0; φ = 0 where the turntable axis is parallel to the laser plane (A4).
4. **Solve** everything at once (bundle adjustment): Levenberg–Marquardt with a sparse Jacobian (Ceres, or `scipy.optimize.least_squares`) and a robust loss (Huber, about 0.2 px). Start from the CAD values and the commanded angles. About 360 stops × 30 dots × 2 cameras ≈ 20,000 observations against about 950 unknowns: seconds on a PC (estimate).
5. **Sideways shift and wobble.** Keep the dots fixed and fit each stop again with a free 6-DoF turntable pose. Compare it with the model pose from step 4:
   - **a shift that grows with the tilt:** the tilt axis is off the turntable center, or the worm or the bearings have play. If it repeats, store it as a correction table per tilt and apply it in B9;
   - **a tilt that repeats once per turn:** the turntable bearing wobbles. Add the two wobble parameters (B9 step 7);
   - **small random differences:** noise; nothing to store.
   Repeat with a 1 kg load to see the arm sag.
6. **Turntable frame:** origin on the turntable axis at the top plane, z along the axis, x through dot 0. Top plane = the fitted dot plane + 2.5 mm (CAD); check it once with a laser profile across the empty top.
7. **Store:** camera→tilt transform, tilt axis, turntable axis, the dot table `{i: Xᵢ, size: small|big, σᵢ}`, the shift table if needed, the residuals and the date.
8. **Checks:**
   - dot reprojection rms under about 0.1 px, with no pattern over the turn;
   - closure: the stops at 0° and 360° agree within a few σ;
   - each dot's σ under about 0.01 mm;
   - **scale:** the mean fitted dot radius matches the CAD 102.5 mm within about 0.1 mm. A larger difference means the camera baseline is wrong: redo A1.
9. **First rig only:** cross-check once against the old method (ChArUco board lying on the turntable, one turn). The axis should agree within about 0.01° and 0.02 mm.

**A2b. Tilt axis:** now part of A2 *(changed 2026-12-09)*.

**A3. Dot table:** now part of A2 *(changed 2026-12-09)*.

**A4. Laser plane** *(review)*.
1. After A1, scan any matte object that fills the depth range, or a flat board held at several distances and angles.
2. Triangulate the peaks that both cameras see, as stereo.
3. Fit one plane n·X = d to all the points (RANSAC, then least squares). Store it in the rig frame.
4. Check the fit error. Under about 0.02 mm rms, a flat plane is fine. A pattern along the line (a "smile") means the line is bent: fit a slightly bent surface instead (second order along the line).
5. Refit the plane from the two-camera points of every scan and log the change. A jump means the laser or a camera has moved.
6. The plane need not contain the θ axis exactly. After A2, store how far the axis is from the plane.

**A5. Stepper error map** *(review)*, for the stops where the part hides the dots (B10).
1. Empty turntable. One full turn at the scan's stop positions. Measure θ from the dots at every stop (B).
2. Store the error e(θ_cmd) = θ_measured − θ_cmd. Expect a pattern that repeats every 7.2° (4 full steps), plus a slow part once per turn.
3. Do the turn twice. The difference between the two maps is the precision of the fallback (expected about 0.01–0.02°, to be measured).
4. At power-up, check a few stops against the stored map (the four index dots give the absolute angle). Measure the map again if they disagree.
5. Limit: the map is made without load. A tilted, off-center part twists the rotor against the motor's holding torque (about 0.7° at 60% of the holding torque), and the map does not show that.

## B. Angle at every stop

**B1. Move** the stepper to θ_cmd.

**B2. Marker frame:** settle, then take one frame per camera with the laser off and the 450 nm LED on.

**B3. Detect the dots.**
1. Search band: project the bevel's dot circle (r = 102.5 mm, 2.5 mm below the top, ± 4 mm) into the image and search only inside that band.
2. Threshold inside the band (Otsu or adaptive), then find connected components.
3. Keep blobs whose area matches the expected Ø4 or Ø5.5 (index) dot on the 45° bevel at that image position, that fit an ellipse well, that are convex, and that have enough contrast.
4. Sub-pixel center without perspective bias:
   - warp a small patch around each blob to a straight-on view of the bevel at that dot (local plane homography, `warpPerspective`);
   - take the intensity-weighted centroid there;
   - map that point back to the image.

   Target precision: about 1/20 px.

**B4. Predict the expected dot positions.** With the current guess θ̂ (θ_cmd at first), dot i sits at (rᵢ cos(φᵢ + θ̂), rᵢ sin(φᵢ + θ̂), zᵢ) in the turntable frame (zᵢ about −2.5 mm, from the dot table). Transform it to the camera and project it (`projectPoints`). Keep the dots that land inside the image and on the visible side of the disc.

**B5. Match** each detected dot to the nearest expected one within ±2° (about 3.6 mm; the dots are 5° apart). Index dots must match index dots. If they don't, or too few match: try θ̂ ± 5°, ± 10° … until the index pattern fits, and report lost steps.

**B6. Angle.**
1. Undistort each matched center (u, v) and form the ray d = K⁻¹ [u, v, 1]ᵀ.
2. Intersect the ray with the bevel cone (the dots' known r and z; or use the joint pose fit of B9 directly). Move X into the turntable frame.
3. Take the dot's polar angle αⱼ = atan2(y, x) and its single estimate θⱼ = αⱼ − φⱼ, wrapped to ±180°.
4. Combine with a weighted circular mean: θ = atan2(Σ wⱼ sin θⱼ, Σ wⱼ cos θⱼ). The weight wⱼ grows with the view angle to the surface and with the dot's size in pixels. Drop dots more than 3σ off and repeat.
5. Optional polish: Gauss–Newton on θ, plus two disc-tilt parameters for wobble, minimizing the pixel gap between projected and detected dots.
6. Uncertainty: σ_θ = spread(θⱼ) / √N.

**B7. Two cameras:** combine both estimates, weighted by 1/σ². If they differ by more than 3σ, report "camera moved or calibration off".

**B8. Store** θ, σ_θ, φ, σ_φ (B9), the number of dots used, and the commanded angles with the stop's laser profiles.

**B9. Tilt angle φ from the same dots (no tilt encoder).** The dots lie on a known circle round the turntable rim, so the marker frame gives the whole turntable pose, not only θ. (φ here is the tilt; φᵢ in B4–B6 are the dots' polar angles.)
1. Start from φ̂ = the commanded tilt (microsteps through the 50:1 worm, about ±0.05°) and θ̂ from the stepper.
2. Pose model: X_cam = T_cam←tilt · Rot_tiltaxis(φ) · Rot_z(θ) · X_dot, with the axes and X_dot from the dot table, all from A2. Apply the per-tilt shift table if A2 step 5 made one.
3. Detect and match the dots as in B3–B5, but project the search band and the expected dots with the current (θ̂, φ̂).
4. Solve θ and φ together (Gauss–Newton, both cameras at once), minimizing the pixel gap between projected and detected dots. Two to three iterations from the commanded values. This replaces B6 when the tilt is not 0; at φ = 0 it gives the same θ.
5. Uncertainty from the fit (covariance × reprojection rms). Expected σ_φ about 0.005–0.01° (estimate: a 0.01° tilt moves the dots at ±102 mm by about 0.1 px; about 0.05 px per dot, 15–30 dots over two cameras). To be measured.
6. Safety: no Hall sensor. If the dots aren't visible at power-up, home the tilt by TMC2209 StallGuard at low current against a printed stop. Software limits from the measured φ keep it in range. The worm is self-locking, so the tilt does not move when the motor is off.
7. Check: the plane through the dots must stay flat (residual under about 0.02 mm); a rise means the turntable wobbles on its bearings, which the fit can add as two small extra tilt parameters (as in B6 step 5).
8. Shift check *(2026-12-09)*: at stops with many dots (about 20 or more), also fit the free 6-DoF pose as in A2 step 5 and log how far it is from the model pose. A change against the calibration means play in the tilt or a knock: suggest recalibrating.
9. **Checked in CAD (2026-12-05, `house/quick_concept/check_dots.py`):** with no part or a round part up to Ø200, both cameras together see 24–42 dots at every angle and tilt −30…+30°. A 200 × 200 box hides them at some angles (enough dots at 72–100% of the angles, gaps up to 25°): B10 covers those stops. Estimate with approximate camera view angles; **to check on the rig**.

**B10. When the part hides the dots** *(review)*.
- Estimate (part standing on the turntable, no tilt, whole rim in view): each camera keeps 20 or more of the 36 dots up to about a Ø130 footprint. From about Ø150 no dot is visible. To be measured on stage 1 with real parts, and in stage 2 with tilt.
- **Update 2026-12-05:** that estimate was for the old Ø160 disc with dots on the top. The Ø210 disc with bevel dots keeps 24 or more dots for round parts up to Ø200 at every tilt (`house/quick_concept/check_dots.py`). Only parts with corners beyond the rim (the 200 × 200 box) still need this fallback, at 0–28% of the stops.
- At every stop, count the matched dots over both cameras:
  - **about 8 or more:** use B6 or B9 as written;
  - **fewer:** θ = θ_cmd + e(θ_cmd) from the map (A5). Store the stop as "angle from map", with σ_θ = the map's precision.
- **Tilt:** the worm does not move during a turn, so φ needs dots at only a few stops of that turn. Use the stops where enough dots are visible, and keep that φ for the rest.
- After fusion, refine the "angle from map" stops against the fused surface (D6).
- If this is not good enough: a marker ring larger than the part, markers on the holder, or a reduction on the θ motor.

## C. Checks over time
- **Closure:** after a full turn, the angle at the start position must agree with the first measurement within a few σ.
- **Per-dot residual** θⱼ − θ, averaged over many stops. A steady bias means the dot moved or was damaged: update φᵢ or drop the dot.
- **Reprojection error** (detected against predicted pixels). A slow rise means the cameras are drifting; suggest a recalibration.
- **Stepper against measured angle,** logged. A sudden jump means lost steps; a slow trend means wear.

## D. Summing: profiles into one surface

**D1. Profile per stop and camera.**
1. Find the line peaks per row (`../../oak4dpr/src/oak_scanner/laserline.py` logic: the half-maximum run centroid, plus the split, lopsided and width rejects).
2. *(review)* Find the peaks in the **raw** images (no rectification), undistort the peak positions and turn each into a ray. Use the laser plane (A4) to predict where the peak must be in the other camera, and search only a few pixels around that place.
3. *(review)* Make the points:
   - **both cameras see the spot:** triangulate the two rays as stereo. This does not depend on the plane. Check the point against the plane: farther than about 3σ, drop it as a reflection or a wrong match;
   - **only one camera sees the spot:** cut its ray with the laser plane. Keep the point with a lower weight (about 1.4× the noise, and it relies on the plane). Keep it only if it agrees with the fused surface from the other views (D4, D6);
   - the distance of the two-camera points from the plane, averaged over a scan, shows how far the plane has drifted (A4 step 5).
4. Each point keeps a weight from:
   - the peak quality (height, width);
   - the view angle to the surface (oblique is worse);
   - the distance to the edge of the image.

**D2. Into the turntable frame:** X_t = Rot_z(−θ_k) · T_cam→tt · X_cam, using the **measured** θ_k from B.

**D3. Fusion into a TSDF** (truncated signed distance field). Use a sparse voxel grid, about 0.05–0.1 mm voxels, with a truncation band of about ±0.5 mm (Open3D `VoxelBlockGrid` or a custom hash grid).
1. For every profile point, walk its camera ray ±truncation around the point.
2. In each voxel on the way, add the signed distance d (positive in front of the surface, toward the camera) with the point's weight w:
   D ← (W·D + w·d) / (W + w), W ← W + w
3. All profiles that hit the same small patch average there:
   - noise drops by about √N;
   - profiles at **new** angles also fill in between earlier ones, which gives more density.
4. *(implemented 2026-12-09, `app/src/scanapp/tsdf.py`)* Each sample on the ray (one per voxel length) is spread over its 8 neighboring voxels (trilinear weights) with the projective distance dot(center − point, ray). One voxel per sample left holes between neighboring stops. The ray of a two-camera point goes to the midpoint of the two cameras. Marching cubes runs only on cubes whose 8 corners were all observed. On the simulator (noise-free sphere, 0.25 mm voxels, 1° steps) this gives about 0.01 mm rms, and noise drops from 0.023 mm to 0.015 mm rms.

**D4. Outliers after fusion:** drop voxels with a low total weight (seen once) and voxels whose values disagree strongly (high variance).

**D5. Output:**
- **Mesh:** marching cubes at D = 0 with sub-voxel interpolation; remove small parts; export STL, OBJ, PLY.
- **Points:** the zero-crossing points with their weights; export PLY and XYZ.

**D6. Checks.**
- Measure each profile's distance to the fused surface. If one stop shows a sideways bias, its angle is off: refine that angle by 1D ICP against the fused surface and fuse again.
- Report the per-patch hit count. Under about 3 hits means a coverage gap: suggest an extra turn or tilt.

## E. How many frames per turn
- Spacing between neighboring profiles at radius r: s = r · Δθ (in radians).
- To match the spacing along the line (0.12 mm on the IMX296 rig) at r = 50 mm: Δθ ≈ 0.14° → **about 2,600 frames per turn**. One microstep (1.8° / 16 = 0.1125°) gives 3,200 stops and 0.10 mm at r = 50 mm.

| Smallest detail | Spacing (detail / 2.5) | Δθ at r = 50 mm | Frames per turn |
|---|---|---|---|
| 1 mm | 0.4 mm | 0.46° | about 790 |
| 0.5 mm | 0.2 mm | 0.23° | about 1,570 |
| 0.3 mm | 0.12 mm | 0.14° | about 2,620 (or 3,200 at one microstep) |

- Points closer to the axis are sampled more densely. The outer edge of the part sets the step.
- Profiles closer together than about 1/3 of the **laser line width** (0.5–0.7 mm) add little real detail: the line averages the surface across its width. They still reduce noise.
- **Time:**
  - step, settle, shoot (about 50–100 ms per stop): 3,200 stops take about 3–5 min per turn;
  - **continuous rotation** with triggered frames, the faster option: at 60 fps, a turn takes about 53 s. Motion blur at r = 50 mm with a 2 ms exposure is about 0.012 mm, which is negligible.
  - With continuous rotation, alternate laser frames and LED marker frames, and interpolate the angle between marker frames.

## F. More turns: density or averaging
- **More profiles at new angles** (finer steps, or a second turn offset by half a step): more density *and* averaging. The speckle changes when the lit spot moves by about the line width.
- **Repeats at exactly the same angles:** averaging only. The camera noise drops, but the **speckle stays the same** (same geometry, same pattern), so the gain is small.
- **Recommendation:** one turn with 2× finer steps rather than two turns at the same steps. If a second turn is used, offset it by half a step. The tilt arm (later) adds the most new views.

## G. Super-resolution: more real samples from turning and tilting

### G1. The idea
Camera super-resolution takes a frame, shifts the camera by a fraction of a pixel, takes another frame, and merges them. Here **the object moves instead of the camera**:
- every frame puts samples onto the object at known positions (from the measured turntable and tilt angles);
- all samples are summed into one 3D grid (the TSDF from D3);
- a sample that lands where samples already exist is **averaged** (lower noise);
- a sample that lands in a new spot **adds** a real new sample (finer detail).

The pixel grid stays fixed in the camera. Relative to the object it is shifted by every turn step and every tilt, so the object is sampled far more finely than one camera frame allows.

### G2. Which motion shifts what
| Direction on the object | Shifted by | How much | Limit |
|---|---|---|---|
| **Around** the part (horizontal) | **turntable steps** | any spacing: s = r·Δθ at radius r | the angle precision (about 0.002°, so about 0.002 mm) and the noise per sample. With an ideal thin line each sample is a point sample, so the pixel size doesn't limit this direction. |
| **Along the line** (vertical) | **tilt angles** | the camera rows sample heights h·cos φ (h = height above the tilt axis), so each tilt gives a new set of heights | **nothing new at a fixed tilt**: turning alone keeps sampling the same heights. Near the tilt-axis height (about ±3–5 mm for small tilts, about ±1 mm for ±20–30°), the heights barely move. |
| Depth | not needed | already sub-pixel (line center to about 1/10–1/20 px) | calibration and speckle |

Why the tilt shifts heights:
- The tilt axis runs through the part center and lies in the laser plane.
- Tilting by φ moves a sample at height h sideways by h·sin φ (first order, more horizontal samples) and changes its height in the object frame to h·cos φ (second order, a vertical shift of h·(1 − cos φ)).

| Tilt | Height shift at h = 5 / 20 / 50 mm |
|---|---|
| ±3° | 0.007 / 0.03 / 0.07 mm |
| ±10° | 0.08 / 0.30 / 0.76 mm |
| ±20° | 0.30 / 1.2 / 3.0 mm |
| ±30° | 0.67 / 2.7 / 6.7 mm |

Shifts of several pixels are fine: what matters is the leftover **fraction** of a pixel (the "sub-pixel phase"). With these tilts it is effectively random, so the tilts needed for coverage also give the vertical super-resolution.

### G3. Density against noise
- One sample has about 0.03 mm of depth noise (rig estimate).
- To see a feature, the noise in the spot must be clearly below its height: **hits per spot ≈ (2 × 0.03 mm / feature height)²**.
- Denser sampling means fewer hits per spot, so the total frame count sets the balance:

| Target detail (width × height) | Spacing (detail / 2.5) | Hits per spot | Frames per turn at r = 50 mm | Total frames (all turns) |
|---|---|---|---|---|
| 0.3 × 0.1 mm | 0.12 mm | 1 | 2,600 | 2,600 |
| 0.15 × 0.05 mm | 0.06 mm | 2 | 5,200 | 10,500 |
| 0.1 × 0.03 mm | 0.04 mm | 4 | 7,900 | 31,000 |

- Below about 0.05 mm, the calibration (about 0.01–0.02 mm) and speckle set the floor.

### G4. Algorithm
1. **Scan plan.**
   - Choose the target spacing s and the hits per spot (G3).
   - Choose the tilt set: coverage first (e.g. 0, ±15°, ±30°).
   - Choose the turntable step Δθ = s / r_max.
   - If more hits are needed, add turns, each **offset** by a fraction of a step (1/2, 1/4 …) so it lands new samples.
2. **At each stop or frame:** measure the turntable angle θ and the tilt angle φ from the rim dots (B, B9; about 0.002–0.005° and 0.005–0.01°). Take the laser profiles. Triangulate. Keep a weight per point (D1).
3. **Place** every point in the object frame with the measured angles: X_obj = Rot_z(−θ) · Rot_tilt(−φ) · T_cam→stage · X_cam.
4. **Sum into the TSDF** (D3) with a voxel size of about **s/2** (0.02–0.06 mm), so the grid does not throw the fine sampling away.
   - Memory: only a band of ±truncation around the surface is stored (sparse voxel blocks). A Ø100 × 100 part has about 47,000 mm² of surface:
     - 0.03 mm voxels with ±0.5 mm truncation: about 1.7 × 10⁹ voxels, **too much**;
     - **0.05 mm voxels with ±0.2 mm truncation: about 1.5 × 10⁸ voxels**, about 450 MB at float16 distance + uint8 weight. Feasible on a Pi 5 (8 GB), but slow; a PC can do the final fusion.
   - Alternative with memory set by the number of samples instead of the volume: **point-based fusion**. Keep every sample as a point with a normal and weight (10–30 M points, about 0.3–0.5 GB). Then make each output point the weighted average of its neighbors along the normal within about 2 × s (moving least squares). It suits super-resolution well, because it never resamples onto a grid.
   - Each sample updates the voxels along its camera ray within ±truncation, weighted by its quality and incidence angle.
   - An existing voxel averages (noise down); an empty one gets a new value (detail up).
5. **Extract** the surface at D = 0 with marching cubes at sub-voxel precision.
   - The result is sampled at the voxel size.
   - Real detail is limited by the sample spacing and noise, not by the voxel.
6. **Optional sharpening (deconvolution)** with the line profile measured at calibration: detail down to about FWHM/2 (G7, H, I); regularize, since noise gets amplified.
7. **Quality maps** (saved with the scan):
   - hits per patch: under about 3 means a coverage gap; suggest another turn or tilt;
   - **sub-pixel phase spread** per patch, from the heights and around-positions of its samples: low spread means no super-resolution there (e.g. the band at the tilt-axis height), and that patch's detail is the plain 0.3 mm;
   - residual of each profile to the fused surface: a sideways bias in one stop means its angle is off (refine it as in D6).

### G5. How to check it on the rig
- **Resolution target:** print (or machine) a test part with grooves and ridges 0.1, 0.15, 0.2, 0.3 and 0.5 mm wide, plus a sharp step.
  - Scan it around (horizontal grooves) and tilted (vertical grooves).
  - The smallest groove still visible at about half its real depth is the achieved detail.
- **Edge test:** scan a sharp edge. The width of the measured ramp (10–90%) is the effective resolution in that direction.
- Compare one tilt against 5 tilts, and half-step offsets against none. The quality maps should show where the gain comes from.

### G6. Expected result (estimate, to be measured)
| | Point spacing | Smallest detail | Accuracy |
|---|---|---|---|
| Horizontal (around) | 0.04–0.06 mm | **about 0.1–0.15 mm** | |
| Vertical (along the line, with 5 tilts) | about 0.06–0.08 mm | **about 0.15–0.2 mm** (0.3 mm at the tilt-axis height band, or where only one tilt sees the surface) | |
| Depth | | | about 0.035–0.05 mm single-shot class; about 0.015–0.02 mm after fusion, limited by calibration |

Scan time: 5 tilts × 2,600–5,200 frames, **about 4–8 min** at 60 fps (continuous rotation).

*(review)* These figures assume 0.12 mm rows and an ideal thin line. With the 4 mm design lens (0.206 mm rows) and a line 0.2–0.3 mm wide, expect about 0.2–0.3 mm detail and 1.7× the frames. Accuracy is set by calibration and the frame, not by this section.

### G7. Repetitions: many small tilt steps (calculated 2026-12-05)
Scan at many tilts, each with one turn, and fuse everything. Each tilt samples the heights at a new sub-pixel offset: the camera rows map to object heights h·cos φ. Each tilt also shifts samples sideways.

**Vertical sample spacing** (camera rows 0.12 mm; tilts −30…+30°; mean gap / worst gap):

| Height above the tilt axis | 5° steps (13 tilts) | 3° steps (21 tilts) |
|---|---|---|
| 2 mm | 0.015 / 0.045 mm | 0.010 / 0.030 mm |
| 10 mm | 0.016 / 0.038 mm | 0.010 / 0.052 mm |
| 20 mm | 0.016 / 0.049 mm | 0.010 / 0.044 mm |
| 60 mm | 0.016 / 0.048 mm | 0.010 / 0.030 mm |

- That's 7–12× denser than the plain rows, even 2 mm from the tilt axis, because tilts up to ±30° shift heights there by more than a pixel.
- **+φ and −φ give the same heights** (cos(−φ) = cos φ). 5° steps give 7 distinct height sets and 3° steps give 11; the negative tilts add averaging and coverage.

**Around the part: interleave the turns.** Start tilt k's turn at k/N of a turntable step. N tilts then interleave exactly, so each turn needs N× fewer frames.

**Scan plan (tilt sets):**

| | 5° steps | 3° steps |
|---|---|---|
| Tilts | 13 | 21 |
| Turntable step per turn (offset per tilt) | 0.6° (600 frames) | 1.0° (360 frames) |
| Total frames | about 7,800 | about 7,600 |
| Time at 60 fps (+ tilt moves) | about 2.5–3 min | about 2.5–3 min |

**Correction (2026-12-05):** an earlier version said this plan gives 0.04 mm spacing both ways with about 26–42 hits per spot. That was wrong: the dense heights of each tilt sit only at that tilt's own angles, so the samples do not stack. The real density is set by the total number of samples (G8): about 7,800 frames give **13 M samples, about 0.06 mm spacing** on a Ø100 × 100 part (0.042 mm on Ø50 × 50, 0.033 mm on Ø30 × 30). For finer spacing, add frames (G8); the tilt set only chooses how they are spread.

3° steps cost about the same time and spread the heights more evenly. Use 3° if the tilt moves quickly.

**What still limits the result:**
1. **Laser line width (across the line, around the part).** All the numbers above assume an ideal thin line. The line averages the surface across its width. With a symmetric (Gaussian) line, a feature of about **FWHM/2** keeps about 10% of its contrast and can be restored by deconvolution at our low noise; FWHM/4 keeps under 0.01% and is lost. So the smallest detail is about **line FWHM / 2**:
   - measured on the OAK tests (650 nm module, unfocused): FWHM about 1.5 mm at 18 cm, so about 0.75 mm detail;
   - focused diode, fast axis across the line, about 0.3 mm: about 0.15 mm detail;
   - single-mode line laser at the diffraction limit (450 nm, ±50 mm depth: 0.10–0.14 mm): **about 0.05–0.07 mm detail**.

   **The thinnest line is the answer.** Measure the 450 nm module's FWHM at the center and ±50 mm first.
2. **Pixel height (vertical).** Each row covers 0.12·cos φ ≈ 0.10–0.12 mm of height. Dense samples let the fusion partly undo that, giving about 0.06–0.08 mm vertical detail.
3. **Calibration and angles (accuracy).** With noise under 0.01 mm, the floor becomes the calibration (about 0.01–0.02 mm) and the angle precision (about 0.002–0.005° turntable, about 0.01° tilt).

**Expected (ideal thin line):** detail about 0.06–0.1 mm in both directions, at about the Artec Micro level (original: 0.029 mm spacing, about 0.07 mm detail). Accuracy about 0.01–0.02 mm, against Artec's 0.005 mm.

### G8. Data and compute (calculated 2026-12-05)
Updated estimates, scan modes (Fast, Detailed, Auto), the 200 × 200 × 150 box and the hardware choice: [`performance_estimates.md`](performance_estimates.md). The numbers below are the first pass (whole-cloud fusion).

Samples needed = surface area / spacing². Samples per frame = 2 cameras × the image rows on the part (0.119 mm per row). Frames = samples / samples per frame. 60 fps. Fusion time is from a benchmark: one MLS-like pass (30-neighbor search + local plane fit, Open3D) took 11.4 s for 5 M points on an M1 Max (10 cores); robust MLS needs about 3 passes; a Pi 5 is assumed about 5–6× slower (not measured).

**Ø100 × 100 part** (47,100 mm², about 840 rows, about 1,680 samples per frame):

| Spacing | Samples | Frames | Scan time | Raw images | Line profiles | Points (20 B) | Noise over a 0.06 mm spot |
|---|---|---|---|---|---|---|---|
| 0.06 mm | 13 M | 7,800 | 2.2 min | 25 GB | 0.14 GB | 0.26 GB | 0.030 mm |
| 0.04 mm | 30 M | 17,500 | 4.9 min | 56 GB | 0.30 GB | 0.59 GB | 0.020 mm |
| **0.024 mm** (0.06 mm detail / 2.5) | **82 M** | **48,700** | **13.5 min** | 154 GB | 0.85 GB | 1.6 GB | 0.012 mm |

**At 0.024 mm spacing, by part size:**

| Part | Samples | Frames | Scan time | Fusion, M1 Max | Fusion, Pi 5 (estimate) |
|---|---|---|---|---|---|
| Ø30 × 30 | 7.4 M | 14,600 | 4.1 min | about 50 s | about 5 min |
| Ø50 × 50 | 20 M | 24,300 | 6.8 min | about 2.5 min | about 13 min |
| Ø100 × 100 | 82 M | 48,700 | 13.5 min | about 10 min | about 50 min |

- **Raw images can't be kept** (190 MB/s, 25–150 GB). The Pi extracts the line live from every frame and keeps only the profiles.
- **Line profiles** (0.1–0.9 GB) fit in RAM; they are also written to disk during the scan (about 1 MB/s) so a crash doesn't lose the scan and the scan can be reprocessed later.
- **Fusion: leaning to the PC** (not decided): about 5–10× faster than the Pi. The browser downloads the profiles (under 1 GB) and a PC tool fuses them. The Pi keeps capture, line extraction and a quick 0.1 mm preview (about 1 min).
- If the fusion stays on the Pi: 8 GB fits the whole Ø100 cloud (peak about 6 GB); 4 GB needs fusion in tiles. Faster: thin flat areas to 0.1 mm before fusing (60–85% fewer points), and compute normals live from neighboring profiles (one pass less).
- Use point-based fusion: a TSDF at 0.024 mm would need about 1.2 × 10⁹ voxels (about 3.6 GB).

## H. Edges (planned 2026-12-05)
Downsampling and plain fusion (Poisson, TSDF, plain MLS) round sharp edges off; they don't improve them. Edges need their own steps, in pipeline order:

| # | Step | What it does | Gain |
|---|---|---|---|
| 1 | Keep edge samples, flagged | Rows where the line is split or lopsided (rejected today, `../../oak4dpr/FINDINGS.md`) are the edge. Keep them with an edge flag. | No hole at the edge |
| 2 | **Step fit with the known line profile** | At a step, the image is the step blurred by the line profile (measured at calibration). Fit the step position and height instead of a weighted center. | **Largest.** Edge placed far finer than the line width (about 0.02–0.03 mm expected, to be measured) |
| 3 | Weight by viewing angle | Weight each sample by the cosine of its angle to the surface; each face of an edge comes mostly from the view that sees it head-on. | Clean faces up to the edge |
| 4 | Edge-preserving fusion | Robust MLS (RIMLS) instead of plain MLS, Poisson or TSDF; it doesn't average across a normal jump. | No rounding in fusion |
| 5 | Sharp-edge rebuild (optional) | Find edges by the normal jump, fit a surface on each side and intersect them. Only where both sides are clearly flat, so rounded parts don't get fake edges. | Sharp mechanical edges and corners |
| 6 | Corner-keeping meshing | Dual contouring with normals instead of marching cubes or Poisson. | Corners survive into the STL |
| 7 | Adaptive output pitch | 0.025 mm near edges and curvature, 0.1 mm on flat areas (60–85% fewer points). | Smaller files, no detail lost |

Order of value: 2 > 1 > 3 > 5 > 4 > 6 > 7. Check with the edge test in G5 (10–90% ramp width of a sharp step, before and after).

## I. Line width: make it thin, then use it well (2026-12-05)
Precision comes from the line's center (sub-pixel); **detail** is limited to about FWHM/2 (G7). So:

**Thinner line on the object** (in order):
1. **Free:** turn the module so the diode's fast axis lies across the line; focus the waist at the turntable center. Expect 0.12–0.3 mm (OAK tests: about 1.5 mm, unfocused).
2. **Slit filter** (focus onto a slit, re-expand): near single-mode from a cheap diode, losing 70–90% of the power (50 mW → a few mW is enough). Cheap, fiddly to align.
3. **Single-mode fine-line laser:** 0.10–0.14 mm over ±50 mm (450 nm diffraction limit).
4. **Focus-tunable (liquid) lens:** refocus to where the preview says the surface is; ±10 mm depth per region gives 0.045–0.06 mm. Only to go past Artec level.

**Using the line well** (coded in `oak4dpr/src/oak_scanner/laserline.py`, `fusion.py`; tests pass):
- **3-point Gaussian peak** (`find_peaks(method="auto")`): the half-max centroid "pixel-locks" on lines under ~2–3 px wide; the Gaussian fit does not. Synthetic: FWHM 1.65 px, centroid 0.06–0.08 px error vs 0.005 px; FWHM 7 px, centroid is better (0.02 vs 0.05), so `auto` switches at FWHM 4 px.
- **Sub-pixel FWHM per row** (`Peaks.fwhm`): measured in every frame, about +0.2 px high from linear interpolation.
- **Width weight** (`pair_weight`, 1/FWHM²) in the fusion (`DisparityFusion.add(weights=...)`): sharp samples dominate, so with many views the result follows the thinnest line seen; this also covers the depth-of-focus problem.
- **Phase-bias table** (`PhaseBiasLUT`, `scripts/fit_peak_bias.py` on a flat target): removes the systematic locking bias left on the real rig. Information that locking destroyed can't be restored, so the Gaussian peak comes first.
- **Speckle** is averaged by the many views (each tilt and angle sees new speckle), so the line need not be kept wide for it.
- **Never let the line peak clip** (255 in 8-bit, 1023 in 10-bit raw). A flat-topped peak has lost its true center; no sub-pixel method (centroid, Gaussian, Steger) gets it back. `find_peaks` marks clipped rows (`Peaks.clipped`, checked in the raw image before background subtraction; `sat_level`) and **rejects them as `SATURATED` only on thin lines** (FWHM under 4 px, `sat_max_fwhm`) or with the 3-point Gaussian. Synthetic error vs the true center: 2 px line 0.005 px unclipped, 0.04–0.5 px clipped 1.2–3.9×; Gaussian on any clipped line 0.2–4 px; 7 px line with the centroid 0.013 px unclipped, 0.012–0.027 px clipped (the flat top stays centered, so wide clipped rows are kept). OAK flat1 (44% clipped): rejecting all clipped rows kept 27% of rows and gave 0.33 mm local noise vs 0.29 mm keeping them; with the thin-only rule 69% kept. `replay_frames.py` prints clipped and rejected shares, `laser_scan.py` shows the clipped share live (rejected rows magenta). Set the exposure or laser power so the peak stays under about 80% of full scale (calibration plan 2.2); over 1% saturated rows means shorten the exposure. Shiny parts: two exposures per stop and take the unclipped one per row (review). OAK replays: flat1 44% saturated, flat5 1–7%.
- **A Gaussian or centroid fit does not fix a thick line:** the blur is on the object, so detail stays about FWHM/2 whatever the peak finder. The centroid is best for wide lines, `gauss3` for 1–3 px lines; both give the center (precision), not detail. Against a thick line only a thinner line, width weights and the edge fits (H) help. Lens and line-width tables: `../../docs/lens_and_turntable_calcs.md`.
- Still to code (needs the rig): edge step fit and deconvolution (H), tuning on the 450 nm line.

**Check on OAK data** (`red650_flat5`, 7 px line, local noise to a 2 mm plane): centroid 0.118 mm, `auto` 0.118 mm (picks the centroid, as intended), forced Gaussian 0.392 mm (too few pixels on a wide line), bias table 0.118 mm (bias only 0.03 px peak-to-peak: nothing to fix), width weight 0.110 mm, same as unweighted (the width barely varies there). **The gains need a thin line; measure them on the rig.**

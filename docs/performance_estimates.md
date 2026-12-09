# Performance estimates: scan time, memory, compute

Status: **estimates only (2026-12-05), nothing measured on the rig yet.** The experiments decide; update this file with measured numbers. Detail figures assume a thin laser line (detail ≈ line FWHM / 2, see `turntable_angle_and_fusion.md` G7, I).

## Lens: read this first (review 3.6, `../../docs/review_2026-12-05.md`)
**Decided 2026-12-05: 4 mm lens** (see `../../docs/design.md`, Lenses; full 4 mm vs 6 mm and dot tables in `../../docs/lens_and_turntable_calcs.md`). The 6 mm row stays for the detail upgrade. The lens changes every number here:

| Lens | mm per camera row at 239 mm | View | Parts | Scan time vs the tables |
|---|---|---|---|---|
| 6 mm class | 0.137 (the tables use 0.119, the stage 1 bench at 207 mm) | 150 × 200 mm | up to about Ø130 | × 1.15 |
| 4 mm | 0.206 | 224 × 300 mm | up to 200 mm | × 1.7 |

- Fewer rows on the part means fewer samples per frame, so the same spacing needs more frames. Memory and fusion time depend on the number of samples only, so they stay the same.
- **The rim-bevel dots of the Ø210 turntable are visible only with the 4 mm lens** (`house/quick_concept/check_dots.py`: 24–42 dots with the 4 mm lens, **none** with the 6 mm lens, whose view does not reach r = 105). A 6 mm design needs the dots closer to the axis (a top ring at about r = 72, hidden by parts wider than about Ø130).
- The 200 × 200 × 150 box needs the 4 mm lens; its table below is already at 0.206 mm.

## Assumptions
- IMX296 rig: 0.119 mm per camera row (see the lens table above), 2 cameras, 60 fps, about 1 sample per row per camera.
- Samples needed = surface area / spacing². Smallest detail ≈ 2.5 × spacing.
- 20 bytes per sample in RAM; OS + app + web UI about 0.5 GB; fusion working memory about 0.3–0.5 GB.
- Fusion time: scaled from a benchmark on an M1 Max (one MLS-like pass, 5 M points, 11.4 s; robust MLS about 3 passes). Pi 5 assumed 5–6× slower than the M1 Max, Jetson Orin Nano about 10× faster than the Pi 5.
- "Wait" = time after the scan ends, with the faster fusion: neighbors from the scan's own structure (no search tree), per-tilt preparation during the scan, compiled code. Without it, multiply the Pi waits by about 4.

## Processing during the scan (decided)
- During the scan: line extraction, triangulation, angles from the dots, weights, sorting samples into spatial tiles. **Every sample is kept as it is.** No precision is lost.
- After the scan: angle refinement and outliers across views, final fusion (robust MLS), edges, mesh.
- **Never average samples during the scan** (no live TSDF or voxel merging): it bakes in early poses and the grid size and destroys super-resolution.
- Samples stay in RAM. Writing a copy to disk (about 2 MB/s) is optional: crash safety, reprocessing, fusion on a PC. On in development, a setting in the product.

## Parts at full detail (0.024 mm spacing, about 0.06 mm detail)

| Part | Samples | Scan | RAM total | Wait, Pi 5 | Wait, Jetson |
|---|---|---|---|---|---|
| Ø30 × 30 | 7.4 M | 4 min | about 1.0 GB | under 1 min | under 0.5 min |
| Ø50 × 50 | 20 M | 7 min | about 1.4 GB | about 2–4 min | under 1 min |
| Ø100 × 100 | 82 M | 13.5 min | about 2.6 GB | about 5–10 min | about 1–2 min |

## Largest part: 200 × 200 × 150 box (4 mm lens, 0.206 mm per row; about 200,000 mm², about 1,750 samples per frame)
Corrected 2026-12-05 after review 3.6: the first version used 0.119 mm per row (about 3,000 samples per frame), which the 6 mm lens can't do on a part this size.

| Spacing (detail) | Samples | Scan | RAM total | Wait, Pi 5 | Wait, Jetson | Total, Pi | Total, Jetson |
|---|---|---|---|---|---|---|---|
| 0.06 mm (about 0.15 mm) | 56 M | 9 min | about 2.1 GB | about 9 min | about 1–2 min | **about 18 min** | **about 11 min** |
| 0.04 mm (about 0.1 mm) | 125 M | 20 min | about 3.5 GB | about 20 min | about 2–4 min | about 40 min | about 23 min |
| 0.024 mm (about 0.06 mm) | 347 M | 56 min | about 7.9 GB | about 55 min | about 6–10 min | about 2 h | about 65 min |

With the 4 mm lens the plain detail along the line is about 0.5 mm (review 3.6); the fine spacings above rely on the tilt super-resolution (spec G) and a thin line. The review expects about 0.2–0.3 mm detail from the first prototype (review §5).

The scan time at full detail is limited by the cameras' 60 fps, not by the processor. The bottom face (about 20% of the area) sits on the holder, so real numbers are somewhat lower.

## Scan modes
| Mode | What it does | Typical use |
|---|---|---|
| **Fast** | 0.06 mm spacing over the whole part (about 0.15 mm detail) | large parts, quick checks, previews |
| **Detailed** | 0.024 mm spacing over the whole part (about 0.06 mm detail) | small and medium parts (up to about Ø100) |
| **Auto** (default) | A fast pass first. Small parts: continue in Detailed. Large parts: keep the fast result and add detailed passes only where needed (edges, high curvature, or regions the user selects), within a time budget (default about 20 min). | everything |

## Hardware
- **"Artec level" (about 0.06 mm detail)** needs the 6 mm class optics, a single-mode line laser and a metal optics bar (review §5).
- **Pi 5, 4 GB (about €100):** enough. Peak RAM is about 1–2.6 GB up to Ø100 at full detail and 3.5 GB for the largest box at 0.04 mm. 8 GB is needed only for the largest box at 0.024 mm (or spill samples to disk).
- **Jetson Orin Nano:** about 10× faster fusion; candidate for a single premium product (about €2,000, with a fine-line laser and about 5 MP cameras). Check that the IMX296 driver works on it before deciding.
- **Not useful:** NPUs (Hailo AI Kit/HAT+, Coral, Hexagon NPU): 8-bit neural networks, not floating-point geometry. The Pi 5 GPU (Vulkan compute) gives about 2–3× for a lot of work.
- Other options: RK3588 boards (about €100–150, about 2× the Pi with OpenCL on the Mali GPU).

## Ways to go faster
- **Adaptive density:** thin flat areas before fusion (60–85% fewer points on boxy parts). Cuts fusion time and RAM, not the scan.
- **Camera row window:** read only the rows around the line; the IMX296 runs faster with fewer rows. Shortens the scan. To check on the rig.
- **Detail where needed** (Auto mode).

## To measure on the rig (replaces the estimates above)
1. Line extraction CPU load at 60 fps on the Pi 5 (does it leave 2 cores free?).
2. Fusion time per million samples on the Pi 5 (and on a Jetson, if one is tested).
3. Peak RAM for a Ø100 Detailed scan.
4. Achieved detail with the resolution target (spec G5) in Fast and Detailed.
5. Maximum fps with a row window.

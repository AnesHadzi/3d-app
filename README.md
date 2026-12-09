# app: PC processing for the 3D scanner

The scanner (`../firmware/`) captures and writes one profile per stop (`profiles/stepKKK.ply`, rig frame). This package places the profiles in the turntable frame and fuses them into a mesh. Algorithm: `docs/turntable_angle_and_fusion.md` (D2 to D6).

## Setup
    uv run scanapp --help          # first run creates .venv (Python 3.12)
    uv run pytest                  # tests, no hardware needed

## Fuse a scan
Copy the project and the calibration from the scanner:

    rsync -a scanner@scanner3d.local:/var/lib/scanner/sessions/<project> .
    scp scanner@scanner3d.local:/var/lib/scanner/calib/calib.json <project>/

Add `turntable.json` (the turntable axis, spec A2) and either `angles.json` or `--step-deg` (needed for more than one stop; `--step-deg 0` if all stops are at the same angle), then:

    uv run scanapp fuse <project>                     # writes <project>/fused/
    uv run scanapp fuse <project> --step-deg 0.5 --voxel 0.3

Output in `fused/`: `raw.ply` (all placed points, with weight and step), `mesh.stl|ply|obj`, `points.ply` (mesh vertices with normals and hits), `report.json` (counts, coverage, per-stop residuals, flagged stops, warnings).

Choose `--voxel` close to the spacing between neighboring points: the camera rows (about 0.2 mm) and the stops (r·Δθ at the outer radius). If it is much smaller, the mesh has holes. With only a few stops there is no mesh, just `raw.ply` and a warning.

## Try it without a scanner
    uv run scanapp simulate /tmp/sim --shape box
    uv run scanapp fuse /tmp/sim

## Files
| File | Content |
|---|---|
| `profiles/stepKKK.ply` | From the scanner: `x y z` (mm, rig frame), `weight`, `source` (0 = cam0 only, 1 = cam1 only, 2 = both). The header must carry `comment source 0=cam0 1=cam1 2=both`; older files are refused (run `scanner profile` again) |
| `calib.json` | From the scanner: only `stereo.R` and `stereo.T` are used (cam1 center = -Rᵀ T) |
| `turntable.json` | `{"version": 1, "source": "...", "T_rig_from_tt": [16 numbers, row-major]}` |
| `angles.json` | `{"version": 1, "source": "...", "theta_deg": {"<step>": deg}}`, θ counterclockwise about z |

## Not yet
- Runs on the PC only; fusion on the scanner or in the browser may come later.
- Continuous rotation: one file per turn with a frame number per point and a frame-to-angle table; `scanapp` will get a reader for it.
- The turntable axis and the angles from the rim dots (spec A2 and B): a later plan.
- Tilt, refining one stop's angle against the surface (D6, ICP), sharpening (G4 step 6).

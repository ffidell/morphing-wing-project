# Phase 7: full-size flap in Fusion

**What it does:** Builds a Phase 3 design (run_011 Design 1 by default) as the full-size roller-belt flap in Fusion, with one central actuator, and exports the design for the 1:5.5 model (Phase 7m).  
**Needs:** MATLAB; Fusion. For the Phase 7m step: Python 3 with numpy and shapely (installed automatically the first time).  
**Run:** `export_fusion(1, 'run_011')` in MATLAB, then in Fusion: Shift+S > Scripts and Add-Ins > + > pick `fusion/BuildFlap` > Run.  
**Outputs:** `results/from_<run>/design_<k>/poses.json`, `current_design.json`, and a new (unsaved) Fusion design.

The Fusion scripts were written by Lucas Grossschupff; this copy has the fixes and the MATLAB link listed below.

## From Phase 3 to Fusion
1. `export_fusion(k, run)` loads design k of a Phase 3 run (as Phase 5 does), sizes its pins and links (`mw_hardware`), and writes every pose from -2 to +30 deg in 0.5 deg steps to `results/from_<run>/design_<k>/poses.json`.
2. It writes `current_design.json`, which `BuildFlap` and the Phase 7m scripts read. Without it, they fall back to `data/poses_run_011_design_1.json` (Lucas's run_011 Design 1 file).
3. If `s.run_small_model` is on (`fusion_settings.m`), it re-makes the Phase 7m model data and runs its clash check (-2 to +30 deg). The first time, it installs numpy and shapely with pip if they are missing (`s.auto_install`).
4. In Fusion, run `BuildFlap` here, or `BuildModel` in [`phase7m`](../phase7m/README.md).

Check (18 Dec 2026): `export_fusion(1, 'run_011')` gives the same pin and skin positions as `data/poses_run_011_design_1.json` at all 65 angles (largest difference 0.01 mm, the rounding). Pin and link sizes differ by at most 0.2 mm, because Lucas sized them with a fixed belt force of 1764 N; T and E are 0 because the tail and link 4 are one rigid plate. The 1:5.5 model made from it has no clashes from -2 to +30 deg.

**Limit:** `params/cad_params.json` places some parts by hand for run_011 Design 1 (central actuator and cross bar, rib positions, pin O cantilever). A very different design can put a link through a rib: run Fusion's interference check.

## Files
| File | What it is |
|---|---|
| `export_fusion.m`, `fusion_settings.m` | MATLAB link from a Phase 3 run to Fusion |
| `fusion/BuildFlap/` | Fusion script (the folder name must match the .py) |
| `params/cad_params.json` | Every size of the CAD model: skin, belt, ribs, actuator, layers. Edit, then re-run in Fusion |
| `data/sc20414.dat`, `data/poses_run_011_design_1.json` | Aerofoil, and the default design |


## CAD layout
| Item | Value |
|---|---|
| Actuation | One central actuator at mid-span (z 588 mm) pushing a steel cross bar (100 x 60 box, z 247-930 mm) that joins both pins A; screw stroke 49.5 mm from -2 to +30 deg |
| Bar guidance | Slots in the two inner ribs (z 426.7 and 855 mm) |
| Pin O | Cantilevered from one rib, because link CD crosses the O axis |

## What the build contains
- `Fixed wing`: skin, anchor laps, spars
- `Mechanism support 1 / 2`: ribs, bushings, pin O cantilever
- `Central actuator (fixed half)`: gearbox, motor, screw (diameter 63, lead 10), nut, guide pedestal, platform, and coloured rings at the nut's rear face for each angle (blue -2, green 0, yellow 10, orange 20, red 30 deg)
- `Flap +00 deg` ... `Flap -02 deg`: one per angle (belt, tail, two mechanisms, cross bar and actuator output). Only 0 deg is shown; switch with the eye icons.

## Switches and materials
`INCLUDE_FASTENERS = False` at the top of `BuildFlap.py` leaves out pins, bolts and nuts (the holes stay). Set it to True for drawings.
Fusion has no 6082-T6, PLA or TPU 95A, so stand-ins are set (Aluminium 6061, generic Plastic, Rubber). Set the real properties in ANSYS.

## Saved model
`results/from_run_011_belt_nolock/design_1/R011_D1_full_size.f3d` (18 MB) is the build of run_011 Design 1, made on 18 Dec 2026 with fasteners off. Open it in Fusion (File > Open > Open from my computer). `R011_D1_full_size.png` is a picture of it.

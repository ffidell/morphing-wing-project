# Phase 5: one design as a draggable SolidWorks assembly

**What it does:** Builds one design as a draggable SolidWorks assembly: one part per link, mates as joints.  
**Needs:** MATLAB, SolidWorks, Python 3 with pywin32; a Phase 3 run.  
**Run:** `run_solidworks(1, 'run_011')`  
**Outputs:** `results/from_<run>/design_<k>/`: parts, assembly, pose images.

Phase 5 builds one design from a Phase 3 run in SolidWorks: one part per link, pin holes at the pivots and
mates as joints, so the flap can be dragged through its range. It is a visualisation of the Phase 3 geometry.
Nothing in it feeds back into Phases 1-4.

## How to run
After `run_report` (Phase 3), with SolidWorks open:
```
cd ...\design-pipeline\phase5
run_solidworks(1)              % top design 1 of the newest Phase 3 run (2, 3, 4, 5 the same way)
run_solidworks(3, 'run_004')   % top design 3 of a chosen run
run_solidworks(0)              % the original linkage (Phase 3 baseline)
```
About a minute per design. If SolidWorks is not open, the script starts it. Running the same design again
replaces its files. Settings: `sw_settings.m`.

| Setting | Default | Meaning |
|---|---|---|
| `s.source_run` | `''` | Phase 3 run to read `top_designs.csv` from (`''` = newest run that has one) |
| `s.python_exe` | Python 3.13 x64 | Python with pywin32, which drives SolidWorks |
| `s.check_deltas_deg` | 0 10 20 | Flap angles checked against Phase 3 (the ends of `p.sweep` are always added) |
| `s.slider_x0_mm` | 1000 | Offset of the slider part, so the `Drive_slider` distance never changes sign |

## What it does
1. `run_solidworks.m` loads the design from `top_designs.csv` (or `o.x0` for the original linkage) and works out:
   - the neutral pose (`mw_pose` at 0 deg);
   - the sized hardware (`mw_evaluate`): pin hole diameters, lug radii (e/D 1.5) and bar widths;
   - pin A's position at the check angles.

   It writes these to `geometry.json` and the exact-pose table to `drive_values.csv`.
2. It then calls `sw_build.py`, which builds the six parts in the wing frame (origin at the leading edge,
   x along the chord, mm) at 0 deg flap, and the assembly:
   - the parts and the planes they move in: every link on its own Front Plane, each part on its own 20 mm layer;
   - the pivots: concentric pin holes at O, C, A, B, P and D;
   - the slider: its Top Plane on the ground's Top Plane.
3. **Check:** the script drives the slider to Phase 3's pin-A position at each check angle and reads the tail
   rotation back from SolidWorks. It agrees with Phase 3 to about 1e-12 deg (run_004: Designs 1 and 2 and the
   original linkage). If a line in the check does not match, the design did not assemble on the same branch.

| Part | Body | Layer (z, mm) |
|---|---|---|
| `_Link0_Ground` (fixed) | slider rail on the screw axis, pivots O and C | 0-20 |
| `_Link1_Slider` | carriage (nut and guide block), pin A | 20-40 |
| `_Link2_AB` | link AB | 40-60 |
| `_Link3_BOP` | link 3 (B, O, P) | 20-40 |
| `_Link4_PDT_Tail` | link 4 (P, D, T, E) with the solid tail | 40-60 |
| `_Link5_CD` | link CD | 60-80 |

The grey sketch in the ground part is the undeflected profile, so the flap can be seen moving away from it.
Not modelled: plate thickness, clevises, pins, bushings, the screw, the motor and the wing structure.
With option B (`p.fit.rigid_tail`, link 4 and the tail one plate) there are no pins at T and E: bars D-T, P-T and P-E stop where they enter the tail fitting, and the fitting is drawn from the outline Phase 3's `mw_tail_fitting` checks (it stays under the belt at every angle). `run_solidworks` prints its fit ratio. Elsewhere, a pin of size 0 gets no lug or hole.

## Using the assembly
- **Drag** any link: the linkage has one degree of freedom (the slider position).
- **Exact angle:** unsuppress the mate `Drive_slider`, set its value from `drive_values.csv`, Ctrl+Q. Suppress it
  again to drag.
- **No stroke limit:** a limit mate locked dragging in SolidWorks 2025, so keep the flap inside -2 to +30 deg
  by eye when you drag. Past that, the linkage carries on to its dead point.
- The parts are not parametric (fixed sketch coordinates). To change the design, change it in Phase 3 and run
  `run_solidworks` again.

## Output files (in `results\from_<Phase 3 run>\design_<k>\`, or `original\`)
File names start with `R<run>_D<k>` (e.g. `R004_D2`), or `Original`, so designs from different runs can be
open in SolidWorks at the same time.

| File | Content |
|---|---|
| `<prefix>_Assembly.SLDASM` | the assembly, saved at 0 deg with `Drive_slider` suppressed |
| `<prefix>_Link0_Ground.SLDPRT` ... `_Link5_CD.SLDPRT` | the six parts |
| `<prefix>_flap-2.png`, `_flap+0.png`, `_flap+30.png` | front view at the ends of the range and at 0 deg |
| `drive_values.csv` | flap angle, `Drive_slider` value and slider travel, every 2 deg |
| `geometry.json` | what `sw_build.py` builds from |

## Files
| File | Purpose |
|---|---|
| `run_solidworks.m` | Runs everything: `run_solidworks(k)` |
| `sw_settings.m` | Settings |
| `sw_build.py` | Builds the parts and the assembly in SolidWorks (called by `run_solidworks`) |

The first version, built by hand for run_004 Design 1, is in `design-pipeline\solidworks\run_004_design1\`.
`run_solidworks(1, 'run_004')` gives the same model.

## Skin type in run names (1 Dec 2026)

Phase 3 and 3m run folders now end with their skin type (`run_009_rubber_slot`, `mrun_002_rubber_slot`). You can still type the short name (`'run_006'`, `'mrun_001'`). New outputs go to `results\from_<full run name>\`, e.g. `from_run_009_rubber_slot`; the file prefix stays short (`R009_D1_`, `Rm001_D1_`).

Run names now also end with the lock (`_nolock`, `_lock-link3`), e.g. `run_009_rubber_slot_nolock`; the short name still works.

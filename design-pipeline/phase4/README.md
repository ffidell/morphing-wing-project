# Phase 4: kinematics of the top designs (MATLAB)

**What it does:** Kinematics of the top designs by the hand-derived loop-closure equations: positions, rates, dead point, check against Phase 3.  
**Needs:** MATLAB; a Phase 3 run.  
**Run:** `run_kinematics(1, 'run_011')`  
**Outputs:** `results/from_<run>/`: kinematics sheets (PDF, CSV, LaTeX).

Phase 4 takes the top designs from a Phase 3 run and works out their kinematics with the method of the hand sheet ([`docs/hand_derivation_kinematics_1.jpeg`](../../docs/hand_derivation_kinematics_1.jpeg) and [`_2`](../../docs/hand_derivation_kinematics_2.jpeg)): vector loops, projection on the fixed frame, elimination of the passive angles, two loop-closure equations F1 and F2. It adds what the hand sheet stops short of: solving them over the flap range, the rates (first and second derivatives), the dead point, and checks against Phase 3.

## How to run
```
cd ...\design-pipeline\phase4
run_kinematics
```
`run_kinematics([1 3 4])` analyses only those rows of `top_designs.csv` (they keep their design numbers), and `run_kinematics([1 3 4], 'run_005')` takes them from that Phase 3 run. Phase 3's `run_all` uses this to skip the designs that fail the XFOIL check.

**Physical-model runs (Phase 3m, added 1 Dec 2026).** A run name starting `mrun_`, e.g. `run_kinematics([1 2], 'mrun_001')`, reads `..\phase3m\results\mrun_001` instead, with the model inputs saved in that run's `model_setup.mat` (TPU skin, no air load, model size). Everything is then **at model size** (mm at 1/5), and the first sheet is the run's **starting design** (the followed Phase 3 design x scale) instead of the original linkage. A `run_` name works exactly as before.

About 4-5 minutes for the original linkage and 5 designs. It uses the Phase 3 code directly (it adds `..\phase3` to the MATLAB path), so there is only one copy of the geometry. Settings: `kin_settings.m`.

| Setting | Default | Meaning |
|---|---|---|
| `k.source_run` | `''` | Phase 3 run to read `top_designs.csv` from (`''` = newest run that has one, e.g. `'run_004'`). A name starting `mrun_` reads a Phase 3m run |
| `k.phase3m_dir` | `..\phase3m` | Where Phase 3m results are (for `mrun_` names) |
| `k.n_designs` | 5 | How many top designs |
| `k.include_original` | true | Also analyse the original linkage (the Phase 3 baseline = the hand sheet x 5.7) |
| `k.delta_range_deg` | `[]` | Flap range; `[]` = the Phase 3 working range `p.sweep` (-2 to +30 deg) |
| `k.delta_step_deg` | 0.5 | Step of the sweep |
| `k.sheet_delta_deg` | 30 | Pose drawn on the sheet (all angles are 0 at neutral, so a deflected pose shows them) |
| `k.table_deltas_deg` | -2 0 10 20 30 | Angles in the tables |
| `k.dead_max_deg`, `k.dead_step_deg` | 180, 0.25 | Dead-point search beyond the working range |

## The method (same as the hand sheet, written for any design)
Bodies: 0 ground, 1 slider, 2 link AB, 3 link B-O-P, 4 link P-D-T-E (carries the tail), 5 link CD. Joints: slide along x0, pivots A, B, O, P, D, C. Two independent loops, one degree of freedom (the screw position x_A). Mechanism frame: origin O, x0 along the slider rail. theta = angle of link 3 (OP) and phi = angle of link 4, both 0 at neutral and anticlockwise positive; flap angle delta = -phi. beta and gamma are the angles of AB and CD.

Loop 1, O-A-B: `OB = OA + AB`, with `OA = x_A x0 + H_A y0`, `OB = L_OB [cos(theta + aB) x0 + sin(theta + aB) y0]`, `AB = L_AB x2`. Projected on x0 and y0, then cos^2 beta + sin^2 beta = 1:

    F1(theta, x_A) = (L_OB cos(theta + aB) - x_A)^2 + (L_OB sin(theta + aB) - H_A)^2 - L_AB^2 = 0

Loop 2, O-P-D-C: `OP + PD = OC + CD`, with `OP = L_OP x3`, `PD = L_PD [cos(phi + aD) x0 + sin(phi + aD) y0]`, `OC = x_C x0 - OC y0`, `CD = L_CD x5`. Eliminating gamma:

    F2(theta, phi) = (L_OP cos(theta) + L_PD cos(phi + aD) - x_C)^2 + (L_OP sin(theta) + L_PD sin(phi + aD) + OC)^2 - L_CD^2 = 0

aB = angle BOP and aD = angle from the tail chord to PD (Phase 3 variables `ang_BOP_deg`, `ang_PD_deg`). With aB = aD = 90 deg, x_C = 0 and the hand sheet's lengths (20, 50, 80, H_A = OC = 20, L_CD = sqrt(4100)) these are exactly the hand sheet's F1 and F2. These are also the equations Phase 3's `mw_pose` solves in closed form; Phase 4 solves them separately, by Newton's method, so each checks the other.

**Position** (`kin_pose`, `kin_solve`): for each flap angle, Newton's method on F1 = F2 = 0 for theta and x_A, starting at neutral and following the linkage step by step (at most 0.5 deg per Newton solve) so it stays on the same assembly. beta and gamma follow from the positions of A, B and C, D.

**Rates** (`kin_rates`): with the screw position x_A as input and ' = d/dx_A, differentiating F1 and F2:

    theta'  = -F1_x / F1_th
    phi'    = -F2_th theta' / F2_ph
    theta'' = -(F1_thth theta'^2 + 2 F1_thx theta' + F1_xx) / F1_th
    phi''   = -(F2_thth theta'^2 + 2 F2_thph theta' phi' + F2_phph phi'^2 + F2_th theta'') / F2_ph

(F1_th = dF1/dtheta and so on, all analytic). beta and gamma come from the fixed lengths AB and CD: beta' = (u_x u'_y - u_y u'_x) / L_AB^2 with u = B - A, and the same for gamma with v = D - C. The flap rate is d(delta)/dx_A = -phi'.

**Speeds and accelerations** are left as a function of the screw motion: for screw speed v = dx_A/dt and acceleration a = d2x_A/dt2,

    d(angle)/dt = angle' v        d2(angle)/dt2 = angle' a + angle'' v^2

so `*.csv` gives angle' and angle'' for every angle and flap position, and any screw speed can be put in later.

**Dead point** (`kin_deadpoint`): the linkage is followed past the working range until the screw can no longer drive it: AB in line with OB (dF1/dtheta = 0, the slider stops and reverses), CD in line with PD (dF2/dphi = 0), or no further pose. Then refined to 0.01 deg.

**Checks** (in every sheet footer and in `kinematics_summary.csv`):
1. Loop residuals |F1|, |F2| / L_AB^2.
2. Agreement with Phase 3 `mw_pose` (theta and x_A at every angle).
3. The analytic rates against finite differences of the solved positions (the 1e-4 level is the finite-difference error of the 0.5 deg step, not an error of the rates).
4. Energy balance with Phase 3's force solution (load case `p.primary_case`): screw force x screw travel + work of the air load on link 4 = 0, using the Phase 4 rates. This ties the kinematics to the forces Phase 3 computed.

## Results for run_004 (25 Nov 2026)
Original linkage plus the 5 top designs, flap -2 to +30 deg:

| | Screw stroke (mm) | Link 3 turns (deg) | Flap rate (deg per mm of screw) | First dead point |
|---|---|---|---|---|
| Original linkage | 28.45 | 14.42 | 0.991-1.314 | +95.3 deg, CD in line with PD |
| Design 1 | 35.60 | 19.22 | 0.845-1.018 | +175.4 deg, CD in line with PD |
| Design 2 | 35.60 | 19.76 | 0.885-0.945 | +121.7 deg, CD in line with PD |
| Design 3 | 38.59 | 21.32 | 0.815-0.872 | +126.1 deg, CD in line with PD |
| Design 4 | 28.21 | 16.54 | 1.115-1.199 | +130.0 deg, CD in line with PD |
| Design 5 | 27.37 | 19.12 | 1.154-1.218 | +161.0 deg, CD in line with PD |

- All checks pass for every design: loop residuals below 1e-15, agreement with Phase 3 to 1e-13 mm and 1e-14 deg, energy balance to 2e-15.
- The original linkage's flap rate rises by a third over the range (the screw moves less per degree as the flap goes down). In the new designs it varies by 5-20 % (Design 2: 0.885-0.945), so a constant flap speed needs a more even screw speed.
- The new designs need up to 35 % more screw stroke (Designs 1-3) or about the same (Designs 4-5).
- The first dead point of every top design is 90-145 deg past +30 deg, so the Phase 3 reach rule (no jamming up to +40 deg) did not limit any of them.

## Output files (in `results\from_<Phase 3 run>\`)
Running again with the same source run replaces them. Model runs save to `results\from_mrun_###_<mode>_<skin>\`, at model size.
Since 1 Dec 2026 the folder carries the Phase 3 run's full name, skin type included: `from_run_004_stretch`, `from_run_006_belt`,
`from_mrun_001_follow_rubber_slot` (Phase 3m runs also carry free/follow; the older folders were renamed). You can still type the short run name (`'run_009'`).

| File | Content |
|---|---|
| `kinematics_<design>_sheet.pdf` | 3-page sheet: (1) the linkage with points, link numbers and angles, the frames, the graph of links; (2) the loop equations in general form and with the design's numbers, the rate formulas, a table at selected angles, the dead point and the checks; (3) all quantities against flap angle, original dashed |
| `kinematics_<design>_page1.png` ... `_page3.png` | The same pages as images |
| `kinematics_<design>.tex` | The equations (align) and the table (booktabs) for the report: needs `\usepackage{amsmath,booktabs}` |
| `kinematics_<design>.csv` | Every flap angle: angles, stroke, all first and second derivatives, transmission angles, trailing-edge position and travel per mm of screw, joint positions, residuals |
| `kinematics_summary.csv`, `kinematics_summary.tex` | One line per design, with the checks |
| `kinematics_comparison.png`, `.pdf` | Stroke, flap rate, theta and beta of all designs on one page |

**Lock in every run name (1 Dec 2026).** After the skin type comes the cruise lock (`p.lock.type`): `_nolock`, `_lock-link3` or `_lock-screw`, e.g. `run_009_rubber_slot_nolock`, `run_006_belt_lock-link3`. Runs 000-002 come from before the lock existed (`_nolock`); 003-008 used the link-3 lock. Phase 3m runs never use a lock (`mrun_002_free_rubber_slot_nolock`). Short names (`'run_009'`, `'mrun_002'`) still work everywhere.

## Files
| File | Purpose |
|---|---|
| `run_kinematics.m` | Runs everything |
| `kin_settings.m` | Settings |
| `kin_pose.m` | Newton solution of F1 = F2 = 0 at one flap angle |
| `kin_rates.m` | First and second derivatives, passive angles, transmission angles |
| `kin_solve.m` | Sweep over the flap range, following the same assembly |
| `kin_deadpoint.m` | First dead point beyond the range |
| `kin_equations.m` | F1, F2 and the vector loops written with one design's numbers (sheet and LaTeX) |
| `kin_sheet.m` | The 3-page sheet |
| `kin_compare.m` | All designs on one page |

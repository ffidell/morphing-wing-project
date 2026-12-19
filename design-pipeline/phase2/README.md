# Phase 2: morphing-flap model (MATLAB)

**What it does:** The first complete MATLAB model of the mechanism: pose at any flap angle, fit in the aerofoil, air loads, pin forces and stresses. Frozen as it was in Nov 2026; Phase 3 is the live model.  
**Needs:** MATLAB.  
**Run:** `main_morphing_wing`  
**Outputs:** `results/` (not published).

Run `main_morphing_wing.m`. Edit only `mw_params.m`: every input is there.

## What it does
1. **Kinematics.** Your loop equations F1 and F2 from `Moprhing_wing.m` (now `design-pipeline/solidworks/Moprhing_wing.m.txt`), solved for each flap angle (down positive, delta = -phi).
2. **Fit.** Places the scaled linkage in the SC(2)-0414 profile and measures the gap from every pin and link to the skin over the whole sweep.
3. **Air loads.** Pressure on the solid tail and on the free flexible skins, from the XFOIL tables in `data/aero_tables.csv`.
4. **Forces.** 15 equilibrium equations give every pin force and the actuator force.
5. **Sizing.** Axial, bending (sigma = M*y/I) and buckling loads in each link, pin shear and bearing, reported as the section each part needs.
6. **Self-check.** Compares the force solve with the virtual work principle.

## Files
| File | Purpose |
|---|---|
| `mw_params.m` | All inputs |
| `main_morphing_wing.m` | Runs everything, prints tables, saves CSV files, draws 4 figures |
| `mw_setup.m` | Airfoil, linkage scale, placement, loads tables |
| `mw_pose.m` | Joint positions for a flap angle |
| `mw_skin.m` | Outer shape: fixed front, free skins, solid tail |
| `mw_fit.m` | Gaps to the skin |
| `mw_aero.m` | External loads on link 4 |
| `mw_statics.m` | Pin and actuator forces |
| `mw_stress.m` | Link and pin sizing |
| `mw_plots.m`, `mw_selfcheck.m` | Figures and checks |
| `data/sc20414.dat` | Airfoil coordinates |
| `data/aero_tables.csv` | Air-load coefficients |
| `results/` | Output tables from the last run |

## Modelling assumptions
- Quasi-static, ideal pins, no friction.
- The tail is solid and bolted to link 4 at T (lower skin) and E (upper skin).
- The flexible skins are free: they are not attached to link 3. Their air load is shared between the fixed structure and the tail's front edge like a simply supported strip.
- Skin stiffness is a straight spring between the fixed structure and the tail (off when `p.skin.E_MPa = 0`).
- Links 3 and 4 are checked arm by arm as cantilevers from their hub, which is conservative.
- Material values are typical handbook 6061-T6.

## Air-load tables
- Columns: flexible start and end (fraction of chord), regime (0 landing, 1 cruise), model (0 attached, 1 viscous), flap angle, then coefficients.
- Forces are per (q x chord x span), moments per (q x chord^2 x span).
- Landing: Mach 0.2, angle of attack 5 deg. Cruise: Mach 0.707, section lift coefficient 0.68.
- Grid: flexible start 0.60 to 0.75, end 0.80 to 0.90. Values between grid points are interpolated. Outside it the nearest values are used and a warning is printed.
- The tables assume the reference tail motion of the baseline linkage. 7 viscous cruise points that did not converge are filled with the attached values (column `filled`).
- `gen/aero2.py` regenerates the tables (needs Python and XFOIL).

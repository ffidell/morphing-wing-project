# Phase 8: airflow around the wing section (Ansys Fluent)

**What it does:** Calculates the airflow around one Phase 3 design (run_011 Design 1 by default) at several flap and wing angles.  
**Needs:** MATLAB; Ansys Student 2026 R1 with Fluent; Python 3.13 with `ansys-fluent-core`, `numpy`, `shapely` and `matplotlib` (`pip install --user ansys-fluent-core numpy shapely matplotlib`).  
**Run:** `run_cfd(1, 'run_011', 'mesh_check')` in MATLAB. Fluent opens and closes by itself; close any other Fluent window first.  
**Outputs:** `results/from_<run>/design_<k>/`

**Status (22 Dec 2026):** all 8 shapes passed their checks. Landing, solved on three meshes: flap +30 deg, wing angle 4 deg, with 41,758, 71,117 and 127,961 cells. Lift is 1.649, 1.643 and 1.630, and the flow separates at 74 % chord on all three. From coarse to fine, lift changes by 1.1 %, drag by 2.7 % and the tail force by 2.6 %. Solving takes 2.3, 3.4 and 4.8 min. Cruise (Mach 0.707), solved on three meshes: flap 0 deg, wing angle 2 deg. Lift is 0.768, 0.773 and 0.774, with a shock wave at 41 % chord on all three, local Mach number 1.33 just outside the skin layer, and no separation. The cruise set (flaps -2 and 0 deg, wing angles -6 to 4 deg, medium mesh) is also solved: 8 of 12 cases settled. The other four (flap 0 at -6 and 4 deg, flap -2 at -6 and -4 deg) keep swinging, with the flow separated behind a strong shock; their loads are one moment of the swing, not an average. One extra cruise case, flap 0 deg at 3 deg (`cruise_peak`), settled at lift 0.951 with the shock at about 49 % chord and a little separation behind it. No other landing case has been solved.

## Results so far

**Cruise (Mach 0.707, flap 0°, wing angle 3°).** The air speeds up over the top of the wing, then slows down suddenly in a shock wave at about 49 % chord. It is the sharp edge between yellow and green in the first picture, and the steep drop of the top-skin line in the second.

![Cruise: speed around the wing, with the shock wave](results/from_run_011_belt_nolock/design_1/cases/cruise_flap+00_alpha+03_medium/flow.png)

![Cruise: pressure along the wing](results/from_run_011_belt_nolock/design_1/cases/cruise_flap+00_alpha+03_medium/pressure.png)

**Landing (Mach 0.2, flap +30°, wing angle 4°).** The flow leaves the top skin at 74 % chord, just behind the start of the flap, and leaves a large area of slow, circulating air behind it. There is no shock wave at this speed.

![Landing: speed around the wing, with the separated flow](results/from_run_011_belt_nolock/design_1/cases/landing_flap+30_alpha+04_fine/flow.png)

![Landing: pressure along the wing](results/from_run_011_belt_nolock/design_1/cases/landing_flap+30_alpha+04_fine/pressure.png)

**Cruise lift against wing angle.** Hollow points did not settle: the lift keeps swinging, so they show one moment, not an average.

![Cruise lift against wing angle, flap 0° and -2°](results/from_run_011_belt_nolock/design_1/cruise_lift.png)

The same pictures for every solved case are in `cases/`, and all the numbers are in `results.csv`.

## Commands
| Command | What it does |
|---|---|
| `run_cfd(1, 'run_011', 'shapes')` | Draws and checks the wing shapes. Fluent is not opened |
| `run_cfd(1, 'run_011', 'check_tools')` | Makes one mesh and applies the settings in Fluent, without solving |
| `run_cfd(1, 'run_011', 'coarse_only')` | Solves only the coarse +30 deg case |
| `run_cfd(1, 'run_011', 'landing')` | Solves one set of cases. The sets are in `cfd_settings.m` |
| `run_pipeline('cfd', true)` | Runs the pipeline, then the sets in `s.default_sets` |

Finished cases are skipped, so the same command carries on after a stop. A case is solved again if its shape or its settings change.

## How it works
1. The fixed front (0 to 70 % chord) comes from `phase7/data/sc20414.dat`; the skin and tail come from the Phase 7 `poses.json`.
2. The aerofoil file is rounded to 0.38 mm steps at this chord, which gives small waves. A smoothing spline removes them and stays within 0.38 mm of every source point.
3. Each shape must be closed, not cross itself, and have no kink above 1 deg where the skin meets the fixed front or the tail. Otherwise the run stops.
4. Fluent's 2D mesher makes one mesh per flap angle and mesh level: 6 um first cell, small cells in a rectangle around the wing and its wake, air region of 30 chords.
5. The wing angle is set by turning the airflow, so all wing angles share the mesh.
6. Each case runs until lift, drag and moment are steady. A case that keeps swinging is marked `oscillating` or `not settled`.

## Files
| File | What it is |
|---|---|
| `cfd_settings.m` | Every setting: case sets, flow, mesh, solver, `student` or `full` licence |
| `run_cfd.m` | MATLAB command |
| `cfd_run.py` | Runs the cases in order; writes `results.csv` and the cruise lift graph |
| `cfd_geometry.py`, `cfd_step.py` | Smooth shapes and their checks; the STEP file for the mesher |
| `cfd_mesh.py`, `cfd_solve.py` | The mesh; the flow settings, solving and saving |
| `cfd_post.py` | Skin pressures, separation point, Phase 3 load coefficients, pictures |

## Limits
- The tail loads include the pressure on the blunt trailing edge; Phase 3 leaves it out.
- 2D section: no sweep, no 3D wing effects. The steady turbulence model is less reliable with large separation.
- `full` licence only uses more cores for now. The hybrid turbulence run is not written.
- The Student limit in `cfd_settings.m` (1 million cells) is from memory, not checked with Ansys.
- The Fowler flap and the link that sends CFD loads back to Phase 3 are later steps.
- Fluent's scratch files and logs go to `%TEMP%\phase8_fluent`.

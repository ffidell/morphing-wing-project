# Phase 3: design search (MATLAB)

**What it does:** Design search: sensitivity study, genetic algorithm, pattern-search polishing, XFOIL re-check on each design's own shape, scorecard.  
**Needs:** MATLAB with the Optimization and Global Optimization Toolboxes; XFOIL for the re-check.  
**Run:** `run_all` (about 30-60 min)  
**Outputs:** `results/run_###_<skin>_<lock>/`: `top_designs.csv`, figures, `design_scorecard.html` (published: run_011).

This folder is a complete copy of the Phase 2 model, extended, plus the search tools. Phase 2 is unchanged.

## How to run
| Step | Command | What it does | Time |
|---|---|---|---|
| 1 | `run_sensitivity` | Changes one variable at a time on the baseline | 10 s |
| 2 | `run_search` | Broad search, saves every design it tries: genetic algorithm (default) or 40 000 random designs | about 14 min (ga) or about 6 min (random) |
| 3 | `run_refine` | Polishes the best 8 (`patternsearch` by default, or `fminsearch`), re-checks them with the full model, saves the top 5 | 8-10 min |
| 4 | `run_report` | Compares baseline and top designs, draws the figures | 1 min |
| optional | `run_xfoil_check` | Air loads on each top design's own shape from XFOIL, and a re-check with them (`run_xfoil_check(true)` also re-polishes) | 1-2 min per design (needs XFOIL) |
| optional | `run_spar_sweep` | Best design for several rear spar positions, from the same search | 8-10 min per position |
| any time | `main_morphing_wing` | Full Phase 2 style output for one design | 10 s |

**All in one go: `run_all`.** Runs steps 1 to 4, then `run_xfoil_check`, then `run_scorecard` (comparison of the top 5), each step starting as soon as the previous one ends. Since 30 Nov 2026 it does **not** run Phase 4 (kinematics sheets) or Phase 5 (SolidWorks): pick designs from `design_scorecard.html`, then run `run_kinematics([..], 'run_###')` (phase4) and `run_solidworks(k, 'run_###')` (phase5) for those; `run_all` prints the exact commands at the end. At the end it asks whether to run the improvement step `run_xfoil_check(true)` (y/N, about 5-10 min more). About 30-60 min in total (the search is most of it; run_004's took 34 min).
- Every step runs inside its own function, so variables left in the Command Window cannot break a step.
- If a step fails, `run_all` says which one and why and stops; continue later with `run_all('refine')` (or `'sensitivity'`, `'search'`, `'report'`, `'xfoil'`, `'scorecard'`), which starts at that step and uses the newest results of the earlier ones. If only the XFOIL check fails (for example XFOIL is missing), the scorecard still runs, with the table loads.
- A summary with each step's time is printed and saved as `run_all_log.txt` in the run folder.
- Started as a background MATLAB (`matlab -batch "run_all"`), it skips the question and says how to run the improvement step later.
- Keep the computer plugged in and awake.

**Physical model: Phase 3m (added 1 Dec 2026).** To re-optimise a design for the 3D-printed / aluminium model (TPU skin, no air loads, real M5+ bolts, long screw stroke), use `..\phase3m\run_model_search` (see `phase3m\README.md`). It uses this folder's code; the only changes here are two small hooks: `mw_hardware.m` sizes the model's hardware when `p.hw_model` is set (never set by Phase 3), and `mw_tail_fitting.m` accepts the model's plate-zone bar widths and no longer stops if the tail-plate outline collapses to a line. Phase 3 results are unchanged (checked on run_009 D5: same stroke and score).

To look at a top design in detail, set `p.design.use = 1` (or 2 to 5) in `mw_params.m` and run `main_morphing_wing`. Set it back to 0 for the values typed in the file. The design is read from the newest run that has a `top_designs.csv`; the Command Window says which run.

## Where results go: numbered run folders
Results are no longer overwritten. Each run gets its own folder: `results\run_001_<skin>`, `results\run_002_<skin>`, ...

**Skin type in every run name (1 Dec 2026).** Run folders end with the skin attachment type they were made with (`p.skin.type`): `run_009_rubber_slot`, `run_010_belt`, `run_007_roller_slot`, `run_004_stretch`. All older runs were renamed from their own `settings_mw_params.txt` (`run_000`, which has none, used the stretch skin). **The short name still works everywhere**: `run_kinematics([1 3], 'run_009')`, `run_scorecard('run_009')`, `s.source_run = 'run_006'` and so on find `run_009_rubber_slot` (`mw_run_path.m`). `run_006_repolish_belt` is a copy, not a numbered run. Old `run_log.txt` files still mention the short names.

- **A step goes into the newest run folder**, so running steps 1 to 4 in order puts everything in one folder.
- **A step starts a new run folder** when:
  - the newest folder already has that step's results, or the results of a later step (re-running `run_search` after `run_report` starts a new run, so a new search never sits next to a comparison built on the old one), or
  - `mw_params.m` or `mw_opt_settings.m` changed since that run started. Changing only `p.design.use` does not count.
- **Steps read their inputs from the newest run that has them.** `run_refine` uses the newest search results; `run_report` uses the newest `top_designs.csv` and the search those designs came from (`search_source.txt`). So re-running only steps 3 and 4 after changing the weights works: the new run holds the new top designs and report, and points back to the earlier search.
- **Each run folder has** `run_log.txt` (which steps ran, when, and which earlier run they used) and a copy of both settings files (`settings_*.txt`), so you can always see what produced a result.
- **`main_morphing_wing`** writes its CSV files and its four figures (as PNG) to `model_design<k>` inside the run the design came from (`model_design0` = the values typed in `mw_params.m`, in the newest run). Running the same design again in the same run replaces those files. `mw_skin_export` writes `skin_interface.csv` to the same sub-folder.
- **`results\run_000_stretch`** holds the files from before this change (17 Nov), moved unchanged. They are out of date.

To start a clean run on purpose, change nothing and just run the steps: the first step that would repeat a result opens a new folder.

**Lock in every run name (1 Dec 2026).** After the skin type comes the cruise lock (`p.lock.type`): `_nolock`, `_lock-link3` or `_lock-screw`, e.g. `run_009_rubber_slot_nolock`, `run_006_belt_lock-link3`. Runs 000-002 come from before the lock existed (`_nolock`); 003-008 used the link-3 lock. Phase 3m runs never use a lock (`mrun_002_free_rubber_slot_nolock`). Short names (`'run_009'`, `'mrun_002'`) still work everywhere.

## Where to change things
| What | File |
|---|---|
| Chord, layout, span per mechanism, minimum gap, load cases | `mw_params.m` |
| Skin type (sliding or stretching), friction, bending force, stretch stiffness | `mw_params.m` |
| Material and safety factor | `mw_params.m` |
| Pin, bushing and lug hardware (material, double shear, bushing wall, lug e/D and thickness) | `mw_params.m` (`p.pin`, `p.bush`, `p.lug`) |
| Fit rule: sized hardware or old thickness fraction, skin thickness, clearance, triangle-bar shape | `mw_params.m` (`p.fit`, `p.sec.strut_aspect`) |
| XFOIL location and settings | `mw_params.m` (`p.xfoil`) |
| Load model (load factor or fixed), aircraft mass per case, stall angle, wing data and section-lift ratio | `mw_params.m` (`p.aero.loads`, `p.cases(k).mass_kg`, `p.aero.alpha_max_deg`, `p.wing`) |
| Rear spar position, rule on/off, screw body length | `mw_opt_settings.m` |
| Mechanical lock type and angle, which cases are locked | `mw_params.m` |
| Screw guide friction | `mw_params.m` |
| AB lean limit for the screw | `mw_opt_settings.m` |
| Which variables the search may change, and their limits | `mw_opt_settings.m` |
| Required reach, tail-path tolerance, transmission-angle limits | `mw_opt_settings.m` |
| What counts as "better" (weights on actuator and pin force) | `mw_opt_settings.m` |
| Search and polish method (`o.search_solver`, `o.polish_solver`), ga population and generations | `mw_opt_settings.m` |
| Number of designs tried, number polished | `mw_opt_settings.m` |

After changing a rule or a load, re-run steps 2 to 4. After changing only the weights, re-run steps 3 and 4.

## The design variables
| Name | Meaning |
|---|---|
| `L_OB` | Crank arm O to B on link 3 |
| `ang_BOP_deg` | Angle at O from OP round to OB (90 = original) |
| `H_A` | Height of the slider rail above O |
| `L_OP` | O to P on link 3 |
| `L_PD` | P to D on link 4 |
| `ang_PD_deg` | Angle at P from the tail chord round to PD (90 = original) |
| `xC` | Ground pivot C: distance aft of O (negative = ahead) |
| `OC` | Ground pivot C: distance below O (negative = above) |
| `L_AB` | Link 2, slider pin A to B |
| `yO_frac` | Height of O through the wing thickness (0 lower skin, 1 upper skin) |

Link CD is set automatically so the linkage closes at neutral. Lengths are in mm at full scale.

## The rules a design must pass
1. It assembles, with the stroke always increasing, from -2 deg up to the required reach (+40 deg).
2. Every pin and link fits inside the skin from -2 to +30 deg, with its real size (see "Sized hardware in the fit check"). Link 4 is built as two triangles, P-D-T and P-T-E (D-T replaced D-E on 22 Nov 2026), and its bars D-T, P-T and P-E are checked too. Bars ending at T or E end on the skin, so the last 20 % of them (`p.fit.attach_skip`) is not checked.
3. The tail's front face stays within 10 % of the flexible length of the reference path. This is the flap shape the air loads were computed for. Without this rule the search lowers the actuator force by dropping the whole tail, which is a different flap.
4. Transmission angles: link AB leans at most 15 deg from the slider rail (the screw constraint below; it was 45 deg until 24 Nov 2026), and the angles at B (AB on OB) and at D (CD on PD) stay between 40 and 140 deg. Without this rule the search runs the slider link almost square to its rail, which gives a low actuator force on paper but a rail side load several times larger and a near lock-up.

5. Rear spar (24 Nov 2026, replaces the slider zone removed on 20 Nov): every point fixed to the structure, pivot C and the slider's whole travel (plus `o.screw_ahead_mm` of screw body), sits aft of the rear spar at `o.spar_frac` of chord (default 0.65), and the slider stays ahead of the flexible section. See "Rear spar rule and sweep".

## How a design is failed: the violation equations
Each rule becomes a number that is 0 when the rule is met and grows the worse it is broken. They are added up:

| Rule | Violation |
|---|---|
| Moves from -2 to +40 deg | A pose cannot be solved before 40 deg: `viol = 5 x (1 + (40 - reach)/42)`. The slider reverses (toggle): `viol = 5`. The check stops here. |
| Fit | `ratio = gap to the skin / gap needed` at every pin and every checked point along each bar, at every checked angle. Gap needed = lug radius (pins) or half the width (links) + skin thickness + clearance. `v_fit = max(0, 1 - smallest ratio)`. (Old rule, `p.fit.mode = 'fraction'`: gap needed = 0.10 x local thickness.) |
| Tail path | `v_shape = max(0, largest distance from the reference path / allowed distance - 1)` (allowed = 57 mm at full scale) |
| Link angles | `v_trans = max(0, AB lean - lean limit)/45 + max(0, 40 - worst angle at B or D)/45` |
| Rear spar | `v_fwd = 10 x max(0, spar position - most forward fixed point)`, `v_aft = 10 x max(0, most aft slider position - start of flexible section)`, both as fractions of chord. Applied by `run_refine`, not by `run_search`. |

`viol = v_fit + v_shape + v_trans + v_fwd + v_aft`. A design passes only if `viol = 0`. In the fast search, a design with `viol > 1.5` is marked "far from fitting" and its forces are not computed. Example (run_002 baseline): smallest gap ratio -0.21 gives `v_fit = 1.21`, worst angle at D 36.3 deg gives `v_trans = 0.08`, so `viol = 1.29` and it fails.

Then, for the designs that are scored: `score = screw force / ref_force_N + w_pin x pin force / ref_pin_N` (limit cases, lower is better). Since 30 Nov 2026 a third term is added: `w_pinsum x (sum of the six pins' own peak forces) / ref_pinsum_N` (`o.w_pinsum = 0.25`, `o.ref_pinsum_N = 500e3`; 0 switches it off). Each pin A, B, O, P, D, C is taken at its own worst pose, because each lug is sized by its own peak. Outputs `M.sumPin` and `M.pinPeaks`. Polishing minimises `score + 100 x (viol + max(0, 1.05 - smallest gap ratio))`, so breaking a rule always costs more than any force saving.

## Mechanical lock (added 24 Nov 2026)
Set in `mw_params.m`, section "Mechanical lock". Load cases with `p.cases(k).locked = true` (the two cruise cases) are held by the lock, at `p.lock.angle_deg` (0 deg) only.

| `p.lock.type` | What holds the flap in cruise | What carries the cruise load |
|---|---|---|
| `'none'` | The screw | Everything, including the screw. The cruise cases are checked at their own angles (-2 and 0 deg). |
| `'screw'` | A brake on the screw or slider | Link AB, the slider guide and links 3, 4, 5. Not the screw. |
| `'link3'` (default) | A bolt from the fixed structure into link 3 at pin B, in a slot pointing at O, so it only stops link 3 turning | Links 4, 5 and 3, pin O, pin C and the bolt. Not link AB, the slider or the screw. |

- The screw is then sized only by the moving (flaps-down) cases. With run_002's Design 1 the peak screw force drops from 67 kN to 38 kN.
- The lock force is a new output: `peakLock_N` in the search and top-design files, `Lock kN` in the report and in `main_morphing_wing`, `lock_N` in the force files. For `'link3'` it is the bolt force, which is also added to pin B (the bolt goes through the lug at B) and to the bending of the OB arm.
- The self-check adds a force and moment balance of the locked pose.
- Not modelled: the lock's own stiffness and free play, and whether the bolt and its slot fit (the bolt sits at pin B, which is already checked for fit).

## Screw actuator constraint (added 24 Nov 2026)
The actuator is a screw. A screw may only be loaded along its axis, so a separate guide must carry the side load from link AB, and that guide's friction adds to the screw force.

- **Lean limit:** `o.max_rail_angle_deg = 15` in `mw_opt_settings.m` (was 45). The side load on the guide then stays below tan 15 deg = 27 % of the AB force. All five run_002 designs (16-45 deg) fail this rule; that is expected.
- **Guide friction:** `p.screw.mu_guide = 0.10` in `mw_params.m` (PTFE plain slide; about 0.005 for a rolling rail). Screw force = |force along the rail| + mu x |side load|.
- **"Actuator force" in every output is now this screw force**, and the score uses it.
- To reproduce run_002 exactly: `p.lock.type = 'none'`, `p.screw.mu_guide = 0`, `p.fit.mode = 'fraction'`, `p.aero.loads = 'fixed'` in `mw_params.m`; `o.max_rail_angle_deg = 45`, `o.use_spar_rule = false`, `o.search_solver = 'random'`, `o.polish_solver = 'fminsearch'` in `mw_opt_settings.m`. (Checked on 24 Nov 2026: identical to every printed digit.) For the same printed pin sizes also set `p.lug.e_over_D = 2.0` (the bearing allowable depends on it); the forces and rules do not depend on it in `'fraction'` mode.
- Not modelled: screw efficiency, torque and buckling of the screw shaft (the stroke is reported so the screw can be chosen).

## Load factor and section lift (added 24 Nov 2026)
Before, every case used the same aerodynamic setting whatever its load factor: angle of attack 5 deg for the landing cases and section CL 0.68 for the cruise cases. `n_g` only multiplied the tail weight (0 kg). Now (`p.aero.loads = 'load_factor'`) each case's load factor sets the lift:

1. Wing lift coefficient: `CL_wing = n_g x mass x g / (q x S)`, with `p.cases(k).mass_kg` and `p.wing.S_m2` (122.4 m2).
2. Section lift coefficient at the station: `cl = k_section x CL_wing`. `p.wing.k_section = 'schrenk'` (default) uses Schrenk's approximation: the lift per unit span is proportional to the average of the real chord (3.8 m) and an elliptic chord of the same wing area at the station (37 % of the half span), giving k = 1.06. It ignores sweep, the fuselage and partial-span flaps; give a number instead if you have a better value (for example from a vortex-lattice model such as AVL or XFLR5).
3. The angle of attack that gives this cl at the current flap angle is found from `data/aero_tables_alpha.csv` (XFOIL over angle of attack, landing -12 to +12 deg, cruise -6 to +4 deg), and all load coefficients are taken at that angle.
4. If the cl is not reached below `p.aero.alpha_max_deg` (12 deg landing, 4 deg cruise), the section is taken as stalled: loads at the highest lift below that angle, flagged ("lift not reached below stall" in `main_morphing_wing`, `M.nStall` in `mw_evaluate`). The aircraft cannot pull more lift than at stall, so this is the real limit of that case.

| Case | n | Mass | Section cl needed |
|---|---|---|---|
| Limit, flaps down (VFE 177 kt) | +2.0 | 64.5 t (maximum landing weight) | 2.16 |
| Limit, cruise (VMO 350 kt) | +2.5 | 78 t (maximum take-off weight) | 0.83 |
| Typical approach (136 kt) | +1.0 | 64.5 t | 1.83 |
| Typical cruise (M 0.78, FL370) | +1.0 | 65 t | 0.60 |
| Limit, cruise -1 g (VMO 350 kt), new | -1.0 | 78 t | -0.33 |

- The -1 g case reverses the section lift (cl -0.33, angle of attack -4.2 deg), but not the load on the flap: the supercritical airfoil's rear loading keeps the tail load positive, so the lock and pin loads keep their direction and are smaller than in the +2.5 g case (baseline pin 137.6 against 172.6 kN). It only runs with the load-factor model.
- Compared with the fixed model: the flaps-down attached-flow load drops at large flap angles (the old 5 deg gave cl 3.2 at +30 deg, far above 2 g), and the cruise limit load rises (0.83 instead of 0.68).
- Still a 2D section estimate: the cruise cases use the cruise Mach number (0.707 normal to the sweep) even at VMO near sea level; there is no spanwise flap effect on k_section.
- Tables: made with the same XFOIL build and the same geometry and pressure integration as `data/aero_tables.csv` (checked: identical values at 5 deg). Script `phase3\gen\aero3.py`, gap filling `phase3\gen\fill3.py`; the `filled` column marks points where XFOIL did not converge (interpolated along angle of attack, or held at the last converged angle beyond stall).
- `p.aero.loads = 'fixed'` gives the old behaviour (and reproduces run_002).

## Sized hardware in the fit check (added 24 Nov 2026)
Before, every pin centre and link centreline had to stay 10 % of the local thickness from the skin, whatever the parts' real size. Now (`p.fit.mode = 'sized'`) each part needs its own size plus `p.fit.skin_t_mm` (5 mm) of skin and `p.fit.clearance_mm` (3 mm since the second 24 Nov change, 5 mm before) of free space:

- **Pins** (`p.pin`, `p.bush`, `p.lug`; materials researched in `design-pipeline\phase1\pin_materials.md`): 15-5PH H1025 stainless pins, double shear (clevis), nickel-aluminium bronze bushings (2 mm wall) in 6061-T6 lugs. Pin diameter = largest of shear, bearing on the lug (lug thickness = pin diameter) and pin bending in the clevis; pin bending usually decides. Hole = pin + 2 x bushing wall. Lug outer radius = e/D x hole (`p.lug.e_over_D`, 1.5 since the second 24 Nov change, 2.0 before), or more if a lug check needs it (see "Lug and bar sizes changed" below).
- **Links AB and CD**: solid round bars, from axial stress and buckling (as before).
- **Links 3 and 4** are triangles (B-O-P; P-D-T and P-T-E), so they are sized as pin-jointed bars from their axial forces (`mw_link3_truss`, `mw_link4_truss`), for stress and Euler buckling, with width = `p.sec.strut_aspect` x plate thickness (1 = square bar since the second 24 Nov change, 2 before). The old cantilever-arm bending table in `main_morphing_wing` is still printed; it is much more conservative and is not used for the fit.
- The sizes depend on the forces, so `mw_evaluate` now does: centreline check with skin + clearance only (quick filter), then forces, then sizes, then the real fit check. `main_morphing_wing` prints the sizes ("Sized hardware used in the fit check") and uses them in its fit table.
- Effect on run_002 (24 Nov check): every run_002 design fails the sized fit (gap ratio 0.39-0.60). The limiting items are the lugs at pins D and B near the thin rear of the section: about 37-47 mm lug radius + 10 mm, where the old rule asked for 12-20 mm. A new search is needed.
- First test search (24 Nov, 6 000 designs, all new rules): none passed, and polishing reached a gap ratio of 0.8 at best. Relaxing one thing at a time on run_002 designs (span per mechanism 0.5 m, lug e/D 1.5, zero clearance, 25 deg lean) did not make them fit either. Whether any full-scale design fits with real hardware is the open question for the next full run.
- Safety factor: the sizing still uses 1.5 on yield at the case loads (see the review of item 9 before changing to the CS-25 rules).

**Lug and bar sizes changed (24 Nov 2026, second change).** With e/D 2.0, flat 2:1 bars and 5 mm clearance no design fitted: the best ga design had 79 % of the room it needed, limited at the same time by the lugs at A, B and D along the upper skin and by bar P-T near the lower skin, so changing only one of them did nothing. Now:

| Setting | Before | Now | Why |
|---|---|---|---|
| `p.lug.e_over_D` | 2.0 | 1.5 | Aircraft lugs are commonly designed down to 1.5; the lug outer diameter drops from 4 to 3 hole diameters |
| Lug checks (`mw_hardware`) | bearing only | bearing, shear-out (tear-out) and net-section tension | Below e/D 2 bearing is no longer sure to fail first. The lug is enlarged if shear-out (e >= D/2 + F / (2 t Fsy/1.5)) or net section (e >= D/2 + F / (2 t Fty/1.5)) needs it; `main_morphing_wing` prints which one sets each lug |
| Lug bearing allowable | 386 MPa (e/D 2.0) | 342 MPa at e/D 1.5 (`p.mat.Fbry_eD15_MPa`, interpolated in between by `mw_bearing_allowable`) | 386 x 54/61, the e/D 1.5 / 2.0 ratio of the 6061-T6 forging bearing yields in NASA's Materials Data Handbook: Aluminum Alloy 6061 (1972), table 7.4113 |
| `p.sec.strut_aspect` | 2 (flat) | 1 (square) | Same buckling strength, narrower in the drawing plane (bar P-T: 37 to 26 mm) |
| `p.fit.clearance_mm` | 5 | 3 | Tighter, with some margin left for the skin flexing under air load |
| `p.lug.t_over_d` | 1.0 | 1.0 (unchanged) | 0.9 would balance pin bending against bearing at e/D 2.0, but with the lower bearing allowable at e/D 1.5 the balance point is about 0.96, so 1.0 stays |

Effect on the closest designs from the 24 Nov searches (same designs, not re-searched): best ga design (population 200) gap ratio 0.79 to 1.04, **passes**; ga population 100 best 0.76 to 1.00 (just short); random-search best 0.72 to 0.95. Every lug is still set by e/D (the shear-out and net-section checks do not enlarge any of them), and the pins are the same size (pin bending still sets them). A new search under these rules is needed for the real top designs.

`run_report` now also draws every design with its real hardware size (`fig_hardware_fit.png`, each design at its tightest flap angle) and Design 1 through its movement (`fig_hardware_design1_motion.png`), using `mw_draw_fit`.

## Rear spar rule and sweep (added 24 Nov 2026)
The A320 rear spar position is not public; typical transport rear spars sit at 55-70 % of chord, about 65 % most often. Rather than guess one value, the search is spar-free and the rule is applied afterwards:

- `run_search` does not apply the rule. It records the most forward fixed point (`front_chord`: pivot C or the slider's most forward position, whichever is further forward, minus `o.screw_ahead_mm`) and the most aft slider position (`back_chord`).
- `run_refine` applies the rule with `o.spar_frac` (default 0.65): only designs that pass it are polished, and the polish keeps to it.
- `run_spar_sweep` runs `run_refine` for several spar positions (default 0.60, 0.62, 0.65, 0.68) from the same search and writes `spar_sweep.csv`: best design, screw force, pin force, stroke, front position at each. This turns the unknown spar position into a result for the report.
- `o.screw_ahead_mm` (default 0) adds the screw body length ahead of the slider when you know it.

## Search and polish solvers (added 24 Nov 2026)
Set in `mw_opt_settings.m`, section "Solvers". Both toolbox solvers need the Global Optimization Toolbox (which needs the Optimization Toolbox); if it is missing, `mw_solver` warns and uses the original method.

| Step | `'ga'` / `'patternsearch'` (default) | `'random'` / `'fminsearch'` (original, reproduces run_002) |
|---|---|---|
| Search (`o.search_solver`) | Genetic algorithm: 200 designs per generation, up to 150 generations, stops early after 50 without improvement. About 14 min. | 40 000 random designs (`o.N`). About 5-6 min. |
| Polish (`o.polish_solver`) | `patternsearch`, with the variable limits as real bounds, first steps 10 % of each range | `fminsearch` (simplex), values outside the limits clipped |

How the genetic algorithm works here:
1. Generation 0: random designs within the variable limits, plus the baseline.
2. Each design is scored with `mw_objective`, the same value the polish uses: `score + 100 x (viol + max(0, 1 - gap ratio))`. So a design that breaks fewer rules, or breaks them by less, always ranks higher, whatever its forces.
3. The best 10 designs go to the next generation unchanged. The rest are children of two parents picked by small tournaments: 80 % made by mixing the parents' variables, the rest by small random changes (mutation), always within the limits.
4. Repeat. Every design tried is saved in `search_part_000001.csv`, with the same columns as the random search, so `run_refine`, `run_report` and `run_spar_sweep` work unchanged (the rear spar rule is still applied afterwards by `run_refine`). A design that appears twice is not evaluated twice.

The random seed `o.seed` makes the ga repeatable: the same settings give the same designs.

**Comparison (24 Nov 2026, all current rules, rear spar rule off as in `run_search`):**

| Search | Time | Designs tried | Designs given the full force solve | Pass every rule | Least-violating design |
|---|---|---|---|---|---|
| Random, 40 000 designs | 318 s | 40 000 | 2 683 | 0 | viol 0.281 (gap ratio 0.72, all other rules met) |
| ga, population 100, stopped at 318 s | 318 s | 5 251 | 4 537 | 0 | viol 0.242 (gap ratio 0.76) |
| ga, population 100, no time limit | 495 s (converged, stopped at generation 152) | 8 067 | not counted | 0 | viol 0.242 (gap ratio 0.76) |
| ga, population 200, 150 generations (the default) | about 805 s | 15 103 | 13 552 | 0 | viol 0.209 (gap ratio 0.79) |

- In the same time the ga gets closer to a passing design than the random search: it spends almost all its time on designs near the passing region (86-90 % reach the force solve, against 7 % for random designs).
- With population 100 the ga converged on one region after about 100 generations and stopped by itself, so the default is population 200, which keeps improving to generation 150.
- No design passed in any search: the sized-hardware fit (pin lugs near the thin rear of the section) is still the limit. The best design found has 79 % of the room its hardware needs. A better solver does not change that; it shows how close this layout can get.
- `patternsearch` on 8 starting designs from the population-100 ga run lowered the objective of 7 of them (by up to 9, for example 71.3 to 62.0), but not the best one, where the ga had already reached the bottom of that region. With the full model their gap ratios were 0.69-0.76, so none passed.
- Time correction: before 24 Nov this README gave about 45 min for the random search. That was wrong: 94 % of random designs are rejected in about 5 ms each, so the whole search takes about 5-6 min.

## XFOIL on each design's own shape (added 24 Nov 2026)
The air-load tables were made by XFOIL for one reference flap shape (the original linkage). A design that bends its flexible section differently (up to the 57 mm tail-path tolerance) has different air loads. `run_xfoil_check` fixes this for the finalists:

1. Writes each top design's bent outline (`mw_skin`) at every table angle, runs XFOIL with the table settings (`p.xfoil`: Mach, Reynolds number, angle of attack 5 deg landing, CL 0.68 cruise) and integrates the pressures exactly as the table generator did (`mw_xfoil_coeffs`).
2. Writes `xfoil_coefficients.csv` (table against own coefficients) and `xfoil_summary.csv` (screw force, pin force, lock force, gap ratio, rules, score with table loads and with own loads).
3. Saves each design's own loads as `xfoil_loads_design<k>.mat`. To use them in `main_morphing_wing`: `s = load('...\xfoil_loads_design1.mat'); p.aero.own = s.own;` after `p = mw_params();`.
4. `run_xfoil_check(true)` re-polishes each design with its own loads, then runs XFOIL again on the polished shape and re-checks it (`xfoil_repolished.csv`).

A failed or unconverged XFOIL run keeps the table value for that angle. Checked 24 Nov 2026: on the baseline (which is the reference shape), the MATLAB XFOIL pipeline reproduces the tables to 3-4 significant figures with the XFOIL build that made them. The Windows `xfoil.exe` splits the load between tail and skins slightly differently (tail force up to about 9 % different at +30 deg, total lift within 0.3 %), so by default (`p.xfoil.calibrate = true`) XFOIL is also run on the baseline and each design's loads = table + (XFOIL on the design - XFOIL on the baseline). The baseline then reproduces the tables exactly and only the effect of the design's own shape is added.

**XFOIL must be installed**: download XFOIL 6.99 for Windows (free, MIT: web.mit.edu/drela/Public/web/xfoil), unzip, and put `xfoil.exe` in `phase3\data`, or on the PATH, or set `p.xfoil.exe` to its full path.

## New files
| File | Purpose |
|---|---|
| `mw_opt_settings.m` | All search settings |
| `mw_apply_design.m`, `mw_load_design.m` | Put a design into the parameters |
| `mw_evaluate.m` | Checks the rules and scores one design (fast or full) |
| `mw_ref_path.m` | Reference tail path for rule 4 |
| `mw_objective.m` | Value minimised during polishing |
| `mw_search_table.m`, `mw_readcsv.m` | Read the saved results |
| `mw_link4_truss.m` | Axial force in each bar of link 4 (P-D, D-T, P-T, P-E, T-E), printed by `main_morphing_wing` |
| `mw_draw_geometry.m` | Geometry figure |
| `mw_case_deltas.m` | Flap angles for a load case, and whether the lock holds it |
| `mw_hardware.m` | Pin, lug and link sizes from the force envelope, for the sized fit |
| `mw_link3_truss.m` | Axial force in the three sides of link 3 (triangle O-B-P) |
| `mw_xfoil_coeffs.m` | Runs XFOIL on one pose of one design and integrates the loads |
| `run_xfoil_check.m` | XFOIL on every top design's own shape, comparison and re-check |
| `run_spar_sweep.m` | Best design for several rear spar positions |
| `mw_solver.m` | Checks the chosen solver can run (licence), otherwise falls back to the original method |
| `mw_bearing_allowable.m` | Lug bearing yield at the chosen e/D (interpolated between the e/D 1.5 and 2.0 values) |
| `mw_roller.m` | Roller-slot skin: lengths, slot travel, upper skin tension, carbon bending over the flap range |
| `mw_rubber.m` | Hidden-rubber skin table over the flap range (strips sliding in both slots, rubber straps, bending) |
| `mw_tail_fitting.m` | Fit check of the tail fitting (option B), and its outline for Phase 5 |
| `mw_draw_fit.m` | Draws one design with its real hardware sizes (used by `run_report`) |
| `mw_polish.m` | Polishes one design with `patternsearch` or `fminsearch` (used by `run_refine` and `run_xfoil_check(true)`) |
| `run_all.m` | All steps in one go, then the XFOIL check and the scorecard (no Phase 4 or 5) |
| `run_scorecard.m`, `scorecard_template.html`, `scorecard_settings.m` | Design comparison page, PDF and CSV (see "Picking a design: the scorecard") |
| `run_*.m` | The four steps above |
| `mw_run_folder.m`, `mw_run_list.m`, `mw_find_result.m` | Numbered run folders |

## Picking a design: the scorecard (added 26 Nov 2026)
`run_scorecard` (or `run_scorecard('run_006')`) compares the top designs on 18 measures in 7 categories and writes, in the run folder of the top designs:
- `design_scorecard.html`: open it in any browser (no internet needed). Sliders set how much each category matters (0-10), ticks take single measures in or out, and the ranking, colours and notes update at once. A button saves the current scores as a CSV.
- `design_scorecard.pdf`: the colour table and the ranking with the default weights, for the report (no PNG copies since 30 Nov 2026).
- `design_scorecard.csv`: every measure for every design, the category scores and the total.

| Category | Measures (better) |
|---|---|
| Loads | peak screw, pin and lock force (own XFOIL loads when `run_xfoil_check` has been run for these designs), side load on the screw guide (lower) |
| Robustness | spare fitting room (gap ratio), worst transmission angle (higher) |
| Kinematics | screw stroke, flap-rate unevenness (lower); dead-point margin beyond +30 deg (higher, anything over 30 deg counts as equal) |
| Size | link mass, largest lug radius, largest pin diameter (lower) |
| Precision | free play, deflection under load, distance from the reference tail path (lower) |
| Skin | roller belt (`p.skin.type = 'belt'`): rubber peak strain, carbon curvature change (lower). Roller slot: upper skin length change, carbon curvature change (lower). Stretch skin: bottom-skin slack margin (higher), top-skin stretch (lower), both with the pre-stretch |
| Tolerance | flap-angle error at the screw positions for 0 and +30 deg if each length, the slider height and pivot C are 1 mm off, one at a time, root sum square (lower) |

Scoring: each measure gets 100 for the best ranked design, falling to 0 at 30 % worse (`c.scale`); flap-rate unevenness uses percentage points and the bottom-skin margin a fixed 5 % reference, since their best values can be near zero. Category = mean of its measures, total = weighted mean of the categories. The page also has a "best = 100, worst = 0" mode, which exaggerates small differences. The original linkage, and any top design that failed the XFOIL check, are shown greyed and not ranked. The notes say what each design is best and weakest at, whether another design beats it on every measure (then no weighting would pick it), and which variables sit at their search limits. Default weights (all 1), the 30 % and the 1 mm are in `scorecard_settings.m`, kept apart from `mw_params` and `mw_opt_settings` so changing them never starts a new run folder. About 20 s.

run_006 with equal weights: Design 3 (92), Design 5 (88), Design 1 (87), Design 4 (87), Design 2 (86). No design is beaten on every measure. Weighting Kinematics at 5 puts Design 5 first (smoothest flap rate, shortest stroke). Every top design has a rubber peak strain of 45-47 %, more than twice the 21 % limit (`o.use_belt_rules` is off, so the search did not apply it); the original linkage has 20 %.

## Result files (in each `results\run_###` folder)
| File | Content |
|---|---|
| `sensitivity.csv`, `fig_sensitivity.png` | One-at-a-time study |
| `search_all.csv` | Every design tried: variables, which rules it broke, forces, score |
| `top_designs.csv` | The top designs after polishing |
| `phase3_comparison.csv` | Baseline against the top designs, including the +30 % load check |
| `force_curves.csv` | Actuator and pin forces against flap angle for each design and load case |
| `fig_tradeoff.png`, `fig_actuator_force.png` | Figures |
| `fig_geometry_baseline.png`, `fig_geometry_design1.png` ... | The linkage inside the airfoil, one image per top design |
| `fig_hardware_fit.png`, `fig_hardware_design1_motion.png` | Every design with its real lug and bar sizes at its tightest flap angle; Design 1 at -2, 10, 20 and 30 deg |
| `run_log.txt`, `settings_*.txt`, `search_source.txt` | What ran, with which settings, from which search (the log also records the rear spar position used) |
| `xfoil_coefficients.csv`, `xfoil_summary.csv`, `xfoil_loads_design<k>.mat`, `xfoil_repolished.csv` | `run_xfoil_check` |
| `design_scorecard.html`, `.pdf`, `.csv` | `run_scorecard`: comparison of the top designs (in the run folder of the top designs) |
| `spar_sweep.csv` | `run_spar_sweep` (in the last of its run folders) |
| `model_design<k>\` | Output of `main_morphing_wing` (and `mw_skin_export`) for design k |

## Skin model
`p.skin.type` in `mw_params.m` chooses the skin:

| Type | What it is | Worked out by |
|---|---|---|
| `'belt'` (default since 26 Nov 2026) | Roller belt (Attempt 3, Lucas): two carbon strips (IM7/8552 +-45, 14 plies, 1.834 mm) fixed at 70 % chord top and bottom, running over the flexible zone and most of the tail, joined by a natural-rubber section round a roller in the trailing edge. The carbon only bends; the rubber takes the change in total length. No friction. | `mw_belt.m` |
| `'roller_slot'` (29 Nov 2026) | See "Roller-slot skin" below | `mw_roller.m` |
| `'stretch'` | Soft skin (silicone-type) fixed at both ends; it stretches and pulls on the tail (tension = E x t x span x strain, with pre-stretch, tension only). Team decision 21 Nov 2026, replaced by the belt on 26 Nov 2026. | `mw_aero.m` |
| `'sliding'` | Stiff skin with one sliding end at the tail (air load normal to the skin, friction `p.skin.mu`, bending cost `p.skin.bend_force_N`). Not used. | `mw_aero.m` |

A stiff carbon skin cannot be fixed at both ends with the reference tail path: the gap it spans changes by about +16 % (upper) and -10 % (lower) at +30 deg, against a failure strain of 1.66 % for IM7/8552.

## Roller-slot skin (added 29 Nov 2026)
Set `p.skin.type = 'roller_slot'` in `mw_params.m`. Settings: `p.skin.roller` (mw_params.m), `o.roller_len_tol` and `o.roller_shape_rule` (mw_opt_settings.m). Nothing changes for the other skin types.

- **Upper skin:** carbon, fixed at 70 % chord (U0) and at the tail front (E), so it only bends. The search keeps its length within `o.roller_len_tol` (0.2 %) of the cruise length at every flap angle. Any stretch left pulls on E: tension = E x t x span x strain, with E = 21 200 MPa (+-45 laminate from the ply data in the material handover, laminate theory, x 1.12 cold-dry), tension only. That is about 39 kN per metre for every 0.1 %, so the stretch has to stay very small.
- **Lower skin:** carbon, fixed to the tail at T. Its front end slides in and out of a straight slot at 70 % chord, along the fixed lower skin, held by rollers with **no friction** (team assumption). It carries no force along itself at the slot.
- **Moulded at 0 deg:** both strips are stress-free in the cruise shape; the part inside the slot is moulded straight.
- **Bending:** U = 1/2 D11 x span x integral of (curvature - moulded curvature)^2 over both strips, with each piece of the lower strip tracked as it moves through the slot. It enters as a moment on link 4 equal to dU/d(delta), so its virtual work is exact (checked: the extra screw force equals dU/dx to 0.1 N).
- **Slot sizing (outputs):** slide-in at +30 deg, pull-out at -2 deg, strip inside the slot (pull-out + 20 mm margin at 0 deg), pocket length, bending moment at the mouth and the roller-pair force it causes with the roller spacing (for sizing the rollers only).
- **Fit:** hardware keeps 1.83 mm (carbon) + 3 mm clearance from the skin, and also keeps clear of the slot pocket (a box along the lower skin forward of 70 % chord, `p.skin.roller.pocket_h_mm` deep).
- **Rules (roller slot only):** upper skin length within +-0.2 %; carbon curvature change of both strips <= 5 /m. The tail-path rule is **off** (`o.roller_shape_rule = false`), because a constant-length upper skin needs a different tail path from the reference one. The air-load tables are for the reference shape, so check the top designs with `run_xfoil_check` (`run_all` does).
- **Wider bounds (roller slot only):** `yO_frac` up to 0.95, `L_OP` up to 600 mm, `OC` up to 300 mm, `L_PD` down to 20 mm (set in `mw_opt_settings.m`, which reads the skin type from `mw_params.m`). A constant-length upper skin needs O high in the section: a probe (`results\notes\roller_probe_2026-11-29.m`, length rule only, no fit check) reached 0.005 % length change with yO_frac 0.82 and L_OP 510 mm, against 1.4 % at best inside the old bounds.
- **Search penalty (roller slot only):** the length violation is compressed with log1p, and a design that does not assemble or toggles gets 20 more, so it always ranks below one that assembles. (run_007, 29 Nov, was searched before this fix: the ga drifted to toggling designs and nothing passed. Ignore it.)
- **Outputs:** `main_morphing_wing` prints a roller-slot block and saves `roller_slot.csv`; `run_scorecard` scores upper skin length change and carbon curvature change in the Skin category.
- **Check on run_006 Design 1 (a belt design, 29 Nov 2026):** slides 55.6 mm in at +30 deg and 5.5 mm out at -2 deg; pocket 101 mm; curvature change 2.1 (upper) / 3.2 (lower) per m; carbon bending adds 754 N of screw force at +30 deg (the material handover gives 748 N for this skin); roller-pair force about 1.4 kN; the pocket does not clash with its hardware. Its upper skin gets 16 % longer, so it fails the length rule by far: a new search with the roller slot is needed.
- **Estimates:** roller diameter 12 mm, roller pairs 60 mm apart, pocket 30 mm deep. Not modelled: roller and bearing sizing, the seal at the slot mouth, the shape the strip would really take (the cubic skin curve is assumed, as for the other skin types).

## Hidden-rubber skin (added 30 Nov 2026)
Set `p.skin.type = 'rubber_slot'` in `mw_params.m` (the default since 30 Nov 2026). Settings: `p.skin.rubber`. Worked out by `mw_rubber.m`. The belt and roller-slot models are unchanged and still selectable.

- **Layout:** both skins are carbon strips (as the belt and roller slot), fixed to the tail at E (upper) and T (lower). Their front ends slide in and out of slots at 70 % chord, one under the upper and one inside the lower fixed skin. Each slot follows the fixed skin's curve (a straight slot along the tangent would leave the airfoil on the convex upper surface). The slots are lined (no rollers).
- **Rubber straps inside the wing:** each strip is pulled back into its slot by a rubber strap anchored further forward on the fixed structure, so the strips stay taut while their free length changes. The rubber never touches the air.
- **Why:** with the bottom-only roller slot, the upper carbon skin fixed at both ends must keep its length within 0.2 %, and no design that fits inside the wing can do that (run_007 and run_008, 29 Nov). Here both skins may change length, so there is no constant-length rule.
- **Rubber length:** sized per design and per strip: unstretched length = free-length range / (`strain_max` - `prestretch`) (21 % and 2 %, the belt rubber values). Tension = E x t x span x strain (E 2.47 MPa, 2 mm, x3 in cold cases).
- **Slot friction** (`p.skin.rubber.mu` = 0.1, liner): normal force = bending pinch at the mouth (2 x mouth moment / 60 mm guide) + the strip's air-load share at its front end. It acts against the sliding: it adds to the strip's pull on the tail while the strip is drawn out, and takes from it while it slides in (`p.skin.motion`).
- **Bending:** both strips moulded at 0 deg, the part in the slot to the slot's curve, each tracked through its slot (as the lower strip of the roller slot). Enters as a moment on link 4 equal to dU/d(delta).
- **Rules (hidden rubber only):** strip kept in the slot + stretched rubber + anchor must fit between each slot and the anchor limit `p.skin.rubber.anchor_frac` (55 % chord); carbon curvature change <= 5 /m; the linkage keeps clear of both slot + rubber pockets (30 mm deep). The tail-path rule stays on.
- **Outputs:** `main_morphing_wing` prints a hidden-rubber block and saves `rubber_slot.csv`; the scorecard's Skin category scores the rubber space used and the carbon curvature change.
- **No search has been run with it yet** (30 Nov 2026). Check on run_006 Design 1 (a belt design): free length upper 567-670 mm (travel 99 mm), lower 525-588 mm (61 mm); rubber 523 mm upper and 322 mm lower; space needed 772 mm upper (room 572 mm along the skin, does not fit) and 490 mm lower (room 580 mm, fits); curvature change 2.3 / 3.2 /m; rubber tension up to about 1.06 kN each (room temperature); peak screw force 38.2 kN (37.6 kN with the belt); self-check passes. It fails the fit because pin B enters the upper pocket at +30 deg (gap ratio 0.18; 1.07 without the pockets). A search is needed to find designs with a smaller upper-skin travel.

## Tail fitting check (added 28 Nov 2026)
With option B (`p.fit.rigid_tail = true`), link 4 and the tail rib are one plate, and E and T are rigid points with no pins. `mw_fit` leaves the last `p.fit.tail_trim_mm` (70 mm) of bars D-T, P-T and P-E out of the fit check, because that part of each bar becomes the tail fitting. `mw_tail_fitting.m` checks the fitting itself.

1. **One shape for every angle.** The fitting is rigid with link 4, so the check works in link 4's own frame (the 0 deg pose). The skin of every pose in the sweep is moved into that frame.
2. **Envelope.** At each chordwise station of the end zone: the lowest upper skin and the highest lower skin over all poses, each moved inwards by the skin thickness and clearance (`mw_fit_skin(p) + p.fit.clearance_mm`, the same allowance as `mw_fit`).
3. **Rule.** The depth between the two envelopes must carry the bars the fitting gathers at that station: depth >= sum of each bar's vertical width (bar width / |cos(bar angle)|, widths from `mw_hardware`). The ratio depth / needed is added to the fit rule (`minGapRatio`), so a design fails if the fitting does not fit.
4. **Pull-in (information).** How far each bar's outer edge has to move in from its own line to stay under the belt. The fitting gives that material back on the inboard side.

`main_morphing_wing` prints a `Tail` line in the fit table and the pull-in of each bar. The fitting outline (convex hull of the bar strips in the end zone, each cut to the envelope) is returned as `T.poly`; Phase 5 draws it in SolidWorks.

Results (28 Nov 2026, current belt model): run_006 Design 1 ratio 1.30 (113.6 mm depth against 87.4 mm needed, at the tail face), Design 3 1.36, run_004 Design 1 1.59. The tail face is always the tightest station. Each design's overall fit is unchanged (the linkage itself is tighter than the fitting).

## What the model does not check
- Links passing over each other or over pins. The links must be stacked in different planes in CAD.
- Skin supports, skin wrinkling, friction in the pins, fatigue and flutter. (Friction in the screw guide is included.)
- Air loads are 2D estimates for the reference flap shape (run `run_xfoil_check` for the finalists' own shapes). The mass, tail rotation and free-play values are estimates for comparing designs, not for sizing.
- The lug checks are simple hand formulas (shear-out from the hole edge, net section across the hole, yield with the 1.5 factor), without the efficiency factors of a full lug analysis; the clevis plates are assumed half as thick as the lug, each carrying half the load. The bushing wall itself is not checked.
- Parts against each other: lugs and bars of different links may overlap in the drawing plane (they must be stacked in different planes in CAD).

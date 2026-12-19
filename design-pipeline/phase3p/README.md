# Phase 3p: a new mechanism for the required tail motion (MATLAB)

**What it does:** Designs a mechanism whose tail follows a required path at every flap angle, without a cruise lock.  
**Needs:** MATLAB with the same toolboxes.  
**Run:** `run_tail_search`  
**Outputs:** `results/prun_###/` (not published).

Phase 3p ("p" for tail **p**ath) designs a new internal mechanism that moves the rigid tail through **the same
positions** as KIN_v01 Design 1 at every flap angle (±0.5 mm), so the skin and belt stay exactly the same, **without a
cruise lock**. The mechanism is **Phase 3's own linkage, laid out exactly as in every Phase 3 run**: same links, same
connections, same 10 variables. Full scale, mm, airfoil axes (x from the leading edge, y up), flap down +.

## How to run

```matlab
cd ...\design-pipeline\phase3p
run_tail_search            % full search, about 10-20 min -> results\prun_001_belt_nolock, prun_002_..., ...
run_tail_search('test')    % 30-second check that everything runs -> results\prun_test_belt_nolock
```

Keep MATLAB free while it runs. It prints progress every 5 generations.

## The required motion

KIN_v01 Design 1 is **Phase 3 run_004 design 1**: its tail passes through the spec's E/T table to 0.06 mm. Phase 3p
takes the full motion from it with `mw_pose`, every 0.5° from −2° to +30° (the spec asks for every 1°). With that
motion, reproduced by this code from the Attempt 3 belt settings in Phase 3's `mw_params.m`:

| | Spec | Phase 3p |
|---|---|---|
| Upper skin | 571.3 → 645.6 mm | 571.3 → 645.6 mm |
| Lower skin | 586.7 → 502.4 mm | 586.7 → 502.5 mm |
| Net belt change | −8.9 to +1.0 mm | −8.9 to +1.0 mm |
| Carbon / rubber lengths | 1136 / 1060 / 134 mm | 1136 / 1060 / 134 mm |
| Rubber peak strain | 22.0 % | 22.0 % |
| Carbon peak strain | 0.305 % | 0.305 % |
| Belt tension | 247–611 N/m | 247–612 N/m |
| Bend force on the screw at +30° | 1743 N | 1775 N per m of span for KIN_v01 (the derivative step differs slightly); every new design reports its own value |
| KIN_v01 limit flaps-down screw force | 68.1 kN | **68.1 kN with run_004's old stretch-skin settings**; 62.0 kN per m with the Attempt 3 belt |

## The layout (Phase 3's, unchanged)

Screw-driven slider A on a horizontal rail at height `H_A` below O, link AB, link 3 (B-O-P) pivoting on ground pin O,
link 4 = the tail (P-D-T-E, one rigid part with the tail; E and T are theoretical points), link 5 (C-D) on ground pin C.
O sits on the 70 % chord line at the height set by `yO_frac`, and O-P and the rail are horizontal at 0°, as always.

What that means for the search:

- **Fixed at KIN_v01's values:** `yO_frac` (so O = (2660, 61)) and `L_OP` (192 mm, so P = (2852, 61)). In Phase 3's
  layout, O on the 70 % line plus O-P horizontal plus the tail's motion leaves only one place for O and P.
- **Free (searched), with Phase 3's own bounds from `mw_opt_settings`:**
  - `L_PD`, `ang_PD_deg`: where D sits on link 4 (the tail part)
  - `L_OB`, `ang_BOP_deg`: the crank on link 3
  - `H_A`: the rail height
  - `L_AB`: the connecting rod
- **Derived:** `xC`, `OC`. Under the required motion D traces a known path; C is the centre of the best circle through
  it, giving xC = C_x − O_x and OC = O_y − C_y (Phase 3's definitions). C must stay inside Phase 3's bounds for xC and
  OC (rule `v_box`). `L_CD` is 'auto' as in Phase 3 (closes the loop at 0°).

Because the swing is only 32°, D's path is very close to a circle almost anywhere on link 4: a grid check put 94 % of
D positions within 0.5 mm (the exception is D on the line O-P, where the four-bar locks up). So the tail rule rarely
limits the search; the fit, rod angles, C's box and the spar/actuator rules do.

Everything else is Phase 3's own code (one copy, `..\phase3` on the path): poses, belt model, air loads with the
load-factor model, statics, pin and lug sizing, the fit check, tail fitting, transmission angles, dead points. Each
design goes through Phase 3's `mw_apply_design` with its 10 variables, exactly like a Phase 3 design.

**Speed: what is reused.** The belt table and the air-load coefficients depend only on where the tail is, and every
design moves the tail the same way (to ±0.5 mm). So they are computed once, from KIN_v01, and reused during the search
(hooks `p.skin.belt_cache` and `p.aero.cache` in Phase 3's `mw_setup.m` and `mw_aero.m`, never set by Phase 3 itself).
Each design's own statics, lug sizing, fit and the bend force through its own screw travel are still computed every
time. The final top designs and KIN_v01 are re-checked **without** reuse, and those are the reported numbers; the run
prints the largest difference. About 0.11 s per design instead of 0.27 s.

## Rules (section 4 of the spec)

| Rule | Setting | Value |
|---|---|---|
| E and T within ±0.5 mm of the required positions at every angle | `tol_mm`, `check_step_deg` | 0.5 mm, every 0.5° |
| Nothing within 2 mm of the inside of the belt (flexible skin and tail), with real lug sizes | `clearance_mm` | 2 mm (+ carbon and liner 2.1 mm) |
| No pins or lugs on the skin line; link 4 + tail one part | Phase 3 `rigid_tail` | on |
| Screw stroke ≥ 25 mm, more is better | `min_stroke_mm`, `w_stroke` | 25 mm |
| Actuator fits: body 590 mm (L16 = 118 mm at 1:5) behind the slider, back end aft of the 50 % spar; slider stays ahead of 70 % chord (the 757 mm space); body inside the wing | `act_length_mm`, `spar_frac`, `slider_aft_frac`, `act_half_h_mm` | 590 mm, 0.50, 0.70, 50 mm |
| Actuator stroke not exceeded | `act_max_stroke_mm` | 250 mm (L16-50) |
| No ground pivot ahead of the 50 % spar | `spar_frac` | O and C aft of x = 1900 |
| C inside Phase 3's bounds for xC and OC | `mw_opt_settings` | same as Phase 3 |
| Rod angles at B and D ≥ 40° | `trans_min_deg` | 40° |
| AB within 15° of the screw axis | `rail_max_deg` | 15° |
| No dead point from −2° to +30° (and assembles to +40°) | `reach_deg` | 40° |
| No cruise lock | `lock` | 'none': every case, cruise included, is carried by the screw |

**Span and the actuator:** the model span is 1267 mm (chord/3) with two identical mechanisms (z = 317 and 950 mm), so
each mechanism carries **633.5 mm** of span. All forces in the outputs are **per mechanism** for that span (multiply by
1/0.6335 for "per metre", which is what Phase 3 and KIN_v01's 68.1 kN use). One central actuator drives both through a
cross bar, so the **actuator force = 2 × the screw force**.

## Goal

score = 1.0 × peak screw force / 100 kN + 0.5 × peak pin force / 150 kN + 0.3 × 100 mm / stroke (lower is better).
The peak is over all limit cases. Without a lock that usually means the high-speed cruise case, not flaps-down; both
are reported.

## Checks (2 Dec 2026, Phase 3 layout)

- KIN_v01 rebuilt through this phase's variables: the same 10 Phase 3 values, D and C identical to Phase 3's poses,
  tail error 0.0000 mm.
- **KIN_v01 without a lock fails** here: its actuator body would reach x = 1557 mm, ahead of the 50 % spar. Per
  mechanism (633.5 mm span): screw 87.4 kN (cruise limit governs), flaps-down 39.3 kN, stroke 35.6 mm, gap ratio 1.21.
- Test run (20 designs × 3 generations, not a real search): ran end to end, reuse difference 2e-7 %, no passing design
  yet (expected in a test).

An earlier free-pivot version (O and P anywhere) gave `results\prun_001_belt_nolock` (it passed, but with a rearranged linkage).

## What you get (in `results\prun_###_belt_nolock\`)

| File | Content |
|---|---|
| `summary.txt` | The run in a few lines: belt values, KIN_v01 without lock, each top design (tail error, stroke, screw force at the limit flaps-down case and overall, actuator force, pins, fit, bend force at +30°, O, C and all 10 Phase 3 variables), and the lock statement |
| `top_designs.csv` | **Phase 3's 10 columns first** (same names and order as any Phase 3 `top_designs.csv`), then O, C, L_CD and every result |
| `reference_KIN_v01.csv` | The same columns for KIN_v01 without lock |
| `fig_new_vs_KIN_v01.png`, `.pdf` | KIN_v01 (grey) and design 1 (blue) at −2°, 0° and +30°, the required E and T (red), the spar and the actuator body |
| `designs.mat` | `X10` (Phase 3's 10 variables per design), `P{k}` (full Phase 3 parameters), `X` (the 6 searched values) |
| `search_all.csv` | Every design the search tried (the 6 searched values) |
| `tail_setup.mat`, `settings_*.txt` | The exact inputs of the run |

Because `top_designs.csv` has Phase 3's columns, a design can be fed to Phases 4, 5 and 6 by the same route as a Phase 3
run; those phases still look for runs in `phase3\results` only, so pointing them at `phase3p\results` is a small
change not made yet.

## Files

| File | Purpose |
|---|---|
| `run_tail_search.m` | Runs everything |
| `pp_settings.m` | Settings (`s.vars`: the 6 searched variables) |
| `pp_build.m` | Phase 3 inputs, the required motion, KIN_v01 in this phase's variables, bounds from `mw_opt_settings` |
| `pp_design.m` | 6 variables → Phase 3's 10 (C from the circle fit of D's path) → `mw_apply_design` |
| `pp_tail_error.m` | Fast check of the tail error from the four-bar O-P-D-C alone |
| `pp_eval.m` | Phase 3's evaluation plus this phase's rules |
| `pp_objective.m` | Score + 100 × broken rules |
| `pp_exact.m` | Switches the reuse off for the final check |
| `pp_plot.m` | The figure |

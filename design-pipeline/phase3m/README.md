# Phase 3m: design search for the physical model (MATLAB)

**What it does:** Re-optimises a Phase 3 design for the 1:5.5 physical model (model-size bolts, plates, TPU skin, clearances).  
**Needs:** MATLAB with the same toolboxes; a Phase 3 run to follow.  
**Run:** `run_model_search`  
**Outputs:** `results/mrun_###_<mode>_<skin>_<lock>/` (published: mrun_006).

Phase 3m ("m" for model) re-optimises the linkage for the **3D-printed / aluminium physical model** instead of the
aircraft. It runs the whole analysis **at model size** (1/5.5 by default, chord 691 mm), because the things that matter on the
model do not shrink with the scale: bolts stay M3 or bigger (M5 before 13 Dec 2026), plates come in stock thicknesses, the TPU skin is
1.0 mm, and the clearances are real millimetres.

What changes compared with Phase 3:

| | Phase 3 (aircraft) | Phase 3m (model) |
|---|---|---|
| Size | chord 3.8 m | chord x `s.scale` (760 mm at 1/5), span per mechanism x scale |
| Air loads | landing and cruise cases | **none**: one case with only skin bending, strap tension, slot friction and the tail's weight |
| Skin | carbon strips (IM7/8552), `p.skin.type` in `mw_params.m` | **TPU strips** (E 26 MPa, 1.5 mm) in the layout `s.skin_type`: hidden rubber (default), roller belt or roller slot |
| Straps (hidden rubber) | natural rubber, 21 % strain limit | natural rubber, **50 %** strain limit (a model does a few hundred cycles, not an aircraft's life); slots lined with UHMW-PE or PTFE tape, friction 0.25 |
| Pins and links | sized from the forces, bushings, e/D 1.5 | **bolts snapped to M sizes (M3 minimum since 13 Dec 2026, M5 before; strength sizing still applies)**, hole + 0.2 mm, lug = hole/2 + 2 mm rim, **3 mm aluminium plate**, bars as wide as the lugs (as Phase 6 draws them) |
| Goal | small screw and pin forces | **long screw stroke** (easier to adjust by hand), a little force, and (follow mode) staying close to the design being followed |
| Extra rules | | screw force under 300 N; slider, screw and pivot C between 40 % chord and the flexible section |

Everything else is Phase 3's own code (it adds `..\phase3` to the MATLAB path): the same geometry, poses, skin
and strap model, force solve, fit check with the real hardware sizes, tail fitting, transmission angles and the
tail-path rule. There is only one copy of that code.

## How to run

```matlab
cd ...\design-pipeline\phase3m
run_model_search            % the real search -> results\mrun_###_<mode>_<skin>_nolock (a new folder every time)
run_model_search('test')    % 1-minute check that everything runs -> results\mrun_test_<mode>_<skin>_nolock (overwritten each time)
run_model_search('', 'follow_run', 'run_012', 'follow_design', 3, 'mode', 'follow')   % override any mm_settings value for one call (run_pipeline uses this)
```

The follow search took 7 minutes for mrun_001 (genetic algorithm, stopped early once converged, then 5 polishes);
free mode searches a much bigger space, so expect 30-60 minutes.
At the end it prints the next commands:

```matlab
cd ..\phase4;  run_kinematics([1 2], 'mrun_001')    % kinematics sheets of designs 1 and 2, at model size
cd ..\phase6;  run_model(1, 'mrun_001')             % SolidWorks model of design 1
```

Run folders end with the search mode (`s.mode`: free or follow), the skin type (`s.skin_type`) and the lock (always none here): `mrun_001_follow_rubber_slot_nolock`,
`mrun_002_free_rubber_slot_nolock`, `mrun_004_free_belt_nolock`. The short name (`'mrun_001'`) still
works in Phases 4 and 6. The SolidWorks file prefix stays short (`Rm001_D1_`).

**Lock in every run name (1 Dec 2026).** After the skin type comes the cruise lock (`p.lock.type`): `_nolock`, `_lock-link3` or `_lock-screw`, e.g. `run_009_rubber_slot_nolock`, `run_006_belt_lock-link3`. Runs 000-002 come from before the lock existed (`_nolock`); 003-008 used the link-3 lock. Phase 3m runs never use a lock (`mrun_002_free_rubber_slot_nolock`). Short names (`'run_009'`, `'mrun_002'`) still work everywhere.

## First result: mrun_001_follow_rubber_slot_nolock (1 Dec 2026, follow run_009 D5, ±5 %, 7 min)

| | Stroke | Screw force | Gap ratio | Verdict |
|---|---|---|---|---|
| Start: run_009 D5 x 0.2 | 5.85 mm | 196 N | 0.04 | **fails**: link AB runs into the upper strap pocket once real M5 lugs are drawn |
| Design 1 | **6.64 mm (+13 %)** | 191 N | 1.02 | passes every rule, all bolts M5, 3 mm plates |
| Design 2 | 6.62 mm | 191 N | 1.02 | passes |

- 2,893 designs tried, 660 passed. The longest passing stroke found anywhere in the box was about 6.6 mm.
- **Why the stroke stays short:** stroke ≈ crank O-B x rotation of link 3. The crank cannot grow, because pin B's
  lug must stay clear of the upper strap pocket (10 mm deep under the skin) in a section only 63 mm thick at 70 %
  chord. The search instead **shortened** the crank (22.2 → 13.3 mm) and made link 3 turn further (16.9° → 29.5°).
- Pivots moved (model mm): C 31.4 (it moved up to about the height of O), B 9.8, A 7.3, D 2.5, P 1.2, O 0.4; E and T
  not at all (`follow_comparison.csv`). So the flap end of the mechanism is D5's; the drive end was re-arranged.
- Design 1: TPU strain 1.3 % (limit 5 %), straps use 76 % of their room, AB leans at most 5.8° from the screw,
  transmission angle at least 50.9°, no dead point up to 180°.
- **For easier adjustment, pick the screw pitch** rather than chase stroke: 32° of flap over 6.6 mm is about
  4.8°/mm on average (2.8 to 7.0°/mm along the range), so an M5 threaded rod (0.8 mm per turn) gives about 4° of flap
  per turn and about 8 turns for the whole range; M4 (0.7 mm) or M3 (0.5 mm) give finer steps.
- Ways to a longer stroke, if wanted: shallower strap pockets (`pocket_h_mm`), `s.mode = 'free'`, a bigger
  `follow_tol`, or a bigger scale.

## Skin type (`s.skin_type`, added 1 Dec 2026)

| Value | Layout | Notes at model size |
|---|---|---|
| `'rubber_slot'` (default) | Hidden rubber: both TPU strips slide into lined slots at 70 % chord, rubber straps inside the wing pull them back | **The only one Phase 6 can build** (`run_model` stops with a message for the other two). Settings `mu_slot` ... `strap_anchor_frac` |
| `'belt'` | Roller belt (Lucas): strips fixed at 70 % chord, running over the tail, joined by a rubber section round a trailing-edge roller | Settings `belt_*`. The belt limits are off by default, as in Phase 3 (`use_belt_rules`). Scaled run_009 D5: gap ratio 0.95, screw 302 N, rubber peak strain 62 % |
| `'roller_slot'` | Upper strip fixed at both ends, lower strip slides through rollers in a slot | Settings `roller_*`. The upper strip may stretch `roller_len_tol` = 2 % (TPU stretches; full size allows 0.2 % for carbon), and the tail-path rule is off as in Phase 3. Phase 3's wider bounds for this skin are used. Scaled run_009 D5 (a hidden-rubber design) would stretch it 11.7 % and needs 3.7 kN: following D5 with this skin will struggle; try `s.mode = 'free'` |

`'stretch'` and `'sliding'` are not offered. The strip settings (`skin_E_MPa`, `skin_t_mm`, `skin_strain_max`) apply to
all three. Every run records its skin type in `summary.txt` and `model_setup.mat`, so Phase 4 always analyses a
model run with the skin it was searched with, whatever `mm_settings.m` says now. If the followed Phase 3 run was
searched with a different skin type, the search warns you (it still runs).

## Free search or follow a design

| Setting | Default | Meaning |
|---|---|---|
| `s.mode` | `'follow'` | `'follow'` = stay near one chosen Phase 3 design. `'free'` = new search over Phase 3's whole design space (bounds x scale); the chosen design is still one of the starting designs |
| `s.follow_run` | `'run_009'` | Phase 3 run the design comes from |
| `s.follow_design` | 5 | Row of that run's `top_designs.csv` (D5) |
| `s.follow_tol` | 0.05 | How far each value may move, as a fraction of the **model** chord: 0.05 x 760 = 38 mm for every length. The two angles are converted so the end of their arm moves about the same (at most 45°), and the height of O so O moves about the same. **0 = no change at all: the design is only scaled** |
| `s.w_follow` | 0.2 | Pull back toward the followed design inside that box (0 = only the box) |

`follow_tol` does **not** limit the stroke directly. It limits the pivots; the stroke is whatever their new
positions give (stroke ≈ crank O-B x rotation of link 3).

## Settings (`mm_settings.m`)

All in mm at model size. Values marked [EST] in the file are estimates to replace with measurements.

| Group | Settings | Notes |
|---|---|---|
| Size | `scale` 1/5, `n_mech` 2 | |
| Links | `bolt_sizes`, `bolt_min` 5, `pin_clear` 0.2, `rim` 2, `plate_t` 3, `bar_w` 'auto', `tail_web_w` 3, `shear_planes` 1 | Aluminium 6061-T6 values from Phase 3's `mw_params.m`. `bar_w` 'auto' = one lug diameter (9.2 mm for M5). In the last 14 mm before E and T the link-4 bars merge into the tail-rib plate, so there only strength (and `tail_web_w`) sets their width |
| Skin type | `skin_type` 'rubber_slot' | or 'belt', 'roller_slot' (see above) |
| TPU skin | `skin_E_MPa` 26, `skin_t_mm` 1.5, `skin_strain_max` 0.05, `mu_slot` 0.25, `liner_t_mm` 0.2, `motion` 'deploy' | **Measure E on your own spool**: published "95A" values run from 9 to 67 MPa. The 5 % strain limit sets the curvature-change limit (2 x 0.05 / 1.5 mm = 67 /m) |
| Belt | `belt_rubber_E_MPa` 2.47, `belt_rubber_t_mm` 1.5, `belt_prestretch` 0.05, `belt_margin_mm` 5, `belt_liner_mm` 0.2, `use_belt_rules` false, `belt_strain_max` 0.5 | Only for `'belt'` |
| Roller slot | `roller_len_tol` 0.02, `roller_d_mm` 6, `roller_spacing_mm` 20, `roller_margin_mm` 5, `roller_pocket_h_mm` 10 | Only for `'roller_slot'` |
| Slots and straps (hidden rubber) | `slot_guide_mm` 20, `slot_margin_mm` 5, `pocket_h_mm` 10, `strap_E_MPa` 2.47, `strap_t_mm` 2, `strap_width_mm` 20, `strap_prestretch` 0.02, `strap_strain_max` 0.5, `strap_anchor_mm` 10, `strap_anchor_frac` 0.55 | Same hidden-rubber layout as Phase 3 and Phase 6 |
| Fit | `fit_clear_mm` 1 | Gap between any link or lug and the inside of the skin (Phase 6's `fit_clear`) |
| Loads | `tail_mass_kg` 0.05 | No air load at all |
| Screw | `max_screw_force_N` 300, `screw_mu_guide` 0.1, `use_front_limit`, `front_limit_frac` 0.40, `screw_ahead_mm` 0, `use_shape_rule` | |
| Goal | `w_stroke` 1, `ref_stroke_mm` 'start', `w_force` 0.1, `ref_force_N` 100 | score = w_stroke x ref_stroke / stroke + w_force x screw force / ref_force + w_follow x distance. Lower is better, so a longer stroke lowers the score |
| Search | `ga_pop`, `ga_generations`, `free_ga_pop`, `free_ga_generations`, `ga_stall`, `n_refine`, `refine_evals`, `n_top`, `seed` | |

**Slot liner.** Use UHMW-PE adhesive tape (wears better, cheaper; "high-bond" versions stick to printed plastic)
or PTFE tape (a bit slipperier, wears faster), on **both** faces of each slot. A wipe of dry PTFE spray helps the
first cycles. The tape is 0.1-0.25 mm per face, so it eats into Phase 6's `slot_gap`. To measure the friction:
tape a lined surface to a board, lay a TPU offcut on it and tilt until it slides; mu = tan(angle).

**TPU behaviour to expect** (from datasheets and papers, Dec 2026): it softens mainly over the first loading
cycles and keeps a small permanent stretch, so flex the skin through the full range about 10 times before
measuring anything. It is much weaker between layers (UltiMaker 95A: 23.7 MPa break stress along the layers,
6.4 MPa across them), so print the skins so they bend along the layers.

## What you get (in `results\mrun_###_<mode>_<skin>_nolock\`)

| File | Content |
|---|---|
| `top_designs.csv` | The best designs **at model size** (mm), same columns as Phase 3 first (so Phase 4 and 6 read it), then stroke, screw and pin force, gap ratio, pass (1/0), score, distance from the start, largest pivot move, strap room ratio, TPU curvature change and strain, AB lean, transmission angle, slider positions, biggest bolt |
| `starting_design.csv` | The same for the starting design (the followed design x scale) |
| `top_designs_full_size_equivalent.csv` | The same designs divided by the scale, to compare with the Phase 3 design (row 0 = start) |
| `follow_comparison.csv` | Every pivot (A B O P D C E T) at 0°: start and new position, how far it moved (model mm and full-size equivalent) |
| `summary.txt` | The run in a few lines |
| `fig_model_vs_start.png`, `.pdf` | Start (grey dashed) and design 1 (blue) at 0° and 30°, with each one's slider travel |
| `search_all.csv` | Every design the genetic algorithm tried |
| `model_setup.mat` | The exact model inputs of this run. **Phase 4 and Phase 6 read this**, so later edits to `mm_settings.m` or Phase 3's `mw_params.m` never change an old run |
| `settings_*.txt` | Copies of `mm_settings.m` and Phase 3's settings at the time of the run |

## Phases 4 and 6 with model runs

**The run name decides where the design comes from** (`run_` = Phase 3, `mrun_` = Phase 3m; the short name without the
skin type is enough):

| You type | Reads | Saves to |
|---|---|---|
| `run_kinematics([1 3], 'run_009')` | `phase3\results\run_009_rubber_slot_nolock` (as before) | `phase4\results\from_run_009_rubber_slot_nolock` |
| `run_kinematics([1 3], 'mrun_001')` | `phase3m\results\mrun_001_follow_rubber_slot_nolock` | `phase4\results\from_mrun_001_follow_rubber_slot_nolock` (model size; the first sheet is the starting design) |
| `run_model(1, 'mrun_001')` | `phase3m\results\mrun_001_follow_rubber_slot_nolock` | `phase6\results\from_mrun_001_follow_rubber_slot_nolock\design_1` (files start `Rm001_D1_`) |

For `mrun_` designs Phase 6 does **not** apply its own `s.scale` again. SolidWorks builds every part as
full-size number x `"scale"`, so Phase 6 hands it the model geometry divided by the run's scale: the build at
`"scale"` = 0.2 is exactly the model, and the bolts and plates snap to exactly the model's (checked: pivots agree
to 1e-13 mm, M5 bolts, 3 mm plates). Scale, bolt minimum, hole clearance, rim, skin thickness, fit clearance and
number of mechanisms come from the run's own settings.

## Files

| File | Purpose |
|---|---|
| `run_model_search.m` | Runs everything |
| `mm_settings.m` | Settings |
| `mm_build.m` | Turns the settings into Phase 3's inputs at model size, and the follow box |
| `mm_eval.m` | Phase 3's evaluation of one design plus the model goal (never stops a search on an error) |
| `mm_score.m` | The model goal and the screw-force rule |
| `mm_objective.m` | Score + 100 x broken rules, for the genetic algorithm and the polish |
| `mm_pivots.m` | Pivot positions at 0° |
| `mm_plot_compare.m` | The start-vs-new figure |

Two small additions in Phase 3 (Phase 3's own results are unchanged; checked on run_009 D5: same stroke and
score): `mw_hardware.m` sizes the model hardware when `p.hw_model` is set (only Phase 3m sets it), and
`mw_tail_fitting.m` uses the plate-zone bar widths when they are given and no longer stops when the tail-plate
outline collapses to a line.

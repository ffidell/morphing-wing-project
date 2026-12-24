# Morphing trailing-edge flap for an A320-class wing

A single-actuator, six-link mechanism that bends the rear of a wing section from **−2° to +30°** under a flexible skin, instead of a conventional single-slotted Fowler flap. Designed for a full-size A320 wing station (chord 3.8 m, NASA SC(2)-0414 aerofoil) as a third-year group project at INSA Lyon (2026).

The mechanism is designed by code: a MATLAB pipeline models the kinematics, aerodynamic loads and structural sizing, a genetic algorithm searches the design space, and Python scripts build the chosen design in SolidWorks and Fusion.

![Final design at +30° flap](design-pipeline/phase5/results/from_run_011_belt_nolock/design_1/R011_D1_flap+30.png)

## Results

Final design (run_011, Design 1) compared with the original linkage. Forces are at limit load, per metre of span.

| | Original linkage | Final design | Change |
|---|---|---|---|
| Peak actuator (screw) force | 121.9 kN | 79.9 kN | −34 % |
| Peak pin force (pin O) | 173.6 kN | 129.4 kN | −25 % |
| Fits inside the aerofoil with skin clearance | No | Yes | |

![Design 1 through the flap range, with its pins and links sized](design-pipeline/phase3/results/run_011_belt_nolock/fig_hardware_design1_motion.png)

![Trade-off between the top designs](design-pipeline/phase3/results/run_011_belt_nolock/fig_tradeoff.png)

## Physical model (1:5.5)

The final design was re-optimised at model scale (Phase 3m: chord 691 mm, span 210 mm, two mechanisms, M3 pins, 10 mm actuator stroke) and built as an editable SolidWorks model (Phase 6) with a 1 mm TPU belt skin clamped at 70 % chord and wrapped round a trailing-edge roller.

![1:5.5 model with the belt skin, at 0°](design-pipeline/phase6/results/from_mrun_006_follow_belt_nolock/design_1/Rm006_D1_model_0deg.png)

The Fusion models (Phases 7 and 7m) build the final design itself, at full size and scaled by 1/5.5 for the wind tunnel, from the same MATLAB results.

![1:5.5 wind-tunnel model in Fusion](design-pipeline/phase7m/results/from_run_011_belt_nolock/design_1/R011_D1_model_1-5.5.png)

## Airflow (CFD)

Phase 8 solves the airflow around the final design in Ansys Fluent, as a 2D section. This is work in progress: the results are not compared with test data yet, and the full landing set is still to be run.

**Cruise (Mach 0.707, flap 0°, wing angle 3°).** The air speeds up over the top of the wing, then slows down suddenly in a shock wave at about 49 % chord. It is the sharp edge between yellow and green in the first picture, and the steep drop of the top-skin line in the second.

![Cruise: speed around the wing, with the shock wave](design-pipeline/phase8/results/from_run_011_belt_nolock/design_1/cases/cruise_flap+00_alpha+03_medium/flow.png)

![Cruise: pressure along the wing](design-pipeline/phase8/results/from_run_011_belt_nolock/design_1/cases/cruise_flap+00_alpha+03_medium/pressure.png)

**Landing (Mach 0.2, flap +30°, wing angle 4°).** The flow leaves the top skin at 74 % chord, just behind the start of the flap, and leaves a large area of slow, circulating air behind it. There is no shock wave at this speed.

![Landing: speed around the wing, with the separated flow](design-pipeline/phase8/results/from_run_011_belt_nolock/design_1/cases/landing_flap+30_alpha+04_fine/flow.png)

![Landing: pressure along the wing](design-pipeline/phase8/results/from_run_011_belt_nolock/design_1/cases/landing_flap+30_alpha+04_fine/pressure.png)

**Cruise lift against wing angle.** Hollow points did not settle: the lift keeps swinging, so they show one moment, not an average.

![Cruise lift against wing angle, flap 0° and -2°](design-pipeline/phase8/results/from_run_011_belt_nolock/design_1/cruise_lift.png)

## How it works

| Phase | Folder | What it does |
|---|---|---|
| 0 | [`design-pipeline/solidworks`](design-pipeline/solidworks/README.md) | The original linkage, the starting design and baseline for every comparison: SolidWorks parts and assembly, link lengths, and the first Python scripts that built it through the SolidWorks API |
| 1 | [`design-pipeline/phase1`](design-pipeline/phase1/phase1_summary.md) | Space available in the aerofoil, flap loads at landing and cruise (XFOIL), pin materials |
| 2 | [`design-pipeline/phase2`](design-pipeline/phase2/README.md) | MATLAB model: mechanism pose for any flap angle, fit check, statics and stress |
| 3 | [`design-pipeline/phase3`](design-pipeline/phase3/README.md) | Design search: sensitivity study, genetic algorithm, pattern-search polishing, XFOIL re-check on each design's own shape, scorecard |
| 3m, 3p | [`phase3m`](design-pipeline/phase3m/README.md), [`phase3p`](design-pipeline/phase3p/README.md) | Variants: re-optimising for the physical model, and a mechanism that follows a required tail path |
| 4 | [`design-pipeline/phase4`](design-pipeline/phase4/README.md) | Kinematics by loop-closure equations (derived by hand), rates, dead point, cross-check against Phase 3 |
| 5 | [`design-pipeline/phase5`](design-pipeline/phase5/README.md) | Python + SolidWorks API: one draggable part per link with mates as joints |
| 6 | [`design-pipeline/phase6`](design-pipeline/phase6/README.md) | Fully equation-driven, editable SolidWorks model of the scaled physical model, with the belt or hidden-rubber skin |
| 7, 7m | [`phase7`](design-pipeline/phase7/README.md), [`phase7m`](design-pipeline/phase7m/README.md) | Fusion models of a Phase 3 design, fed from MATLAB by `export_fusion`: the full-size roller-belt flap (7) and the 1:5.5 wind-tunnel model (7m) |
| 8 | [`phase8`](design-pipeline/phase8/README.md) | Airflow around a Phase 3 design in Ansys Fluent (in progress: mesh check and cruise set solved, landing set not run yet) |

Each phase README starts with the same four lines: what it does, what it needs, the command to run, and where the outputs go. Design assumptions and their sources are in [`ASSUMPTIONS.md`](ASSUMPTIONS.md); the hand derivation of the kinematics and the research notes are in [`docs/`](docs/). [`docs/skin_material_handover.pdf`](docs/skin_material_handover.pdf) is the flexible-skin material choice (carbon/epoxy IM7/8552, ±45°, 1.83 mm) and its checks, from 19 Nov 2026, before the final belt design; its 1.83 mm thickness is the one used in the Fusion model.

## Design history: skin types

The flexible skin went through five designs. All five are still in the Phase 3 code and can be selected with one line (`p.skin.type` in `design-pipeline/phase3/mw_params.m`); only the final one's results are published here.

| Skin type | Idea | Runs | Outcome |
|---|---|---|---|
| `sliding` | Stiff skin moulded in the cruise shape, one end sliding | none (comparison only) | Kept as the Attempt 2 comparison |
| `stretch` | Soft silicone-type skin fixed at both ends, stretching with the flap | 000-004 | Team decision 21 Nov 2026, replaced by the belt on 26 Nov |
| `roller_slot` | Carbon skins; the upper one keeps a constant length (±0.2 %) and only bends, the lower one slides on rollers | 007-008 | No design that fits inside the wing could keep the upper skin at constant length |
| `rubber_slot` | Carbon skins whose front ends slide into slots, pulled back by hidden rubber straps | 009 | Used for run_009 and the physical-model runs; the belt became the default again from run_010 |
| **`belt`** (final) | Carbon strips joined by a rubber section that wraps a roller in the trailing edge; the carbon only bends | 005-006, 010, **011** | **Final design: run_011, Design 1** |

## Tools

- **MATLAB** with the Optimization and Global Optimization Toolboxes (genetic algorithm, `patternsearch`)
- **XFOIL** for the aerodynamic loads, called from MATLAB
- **Python** with `pywin32` driving the **SolidWorks API**
- **Ansys Fluent** (Student 2026 R1) run from Python for the CFD
- **Fusion** scripts (Python) for the Fusion models; numpy and shapely for the 1:5.5 model geometry
- Developed with an AI coding assistant (Claude) connected to MATLAB and SolidWorks through MCP; results were verified against hand-derived loop-closure equations

## How to run

1. Install MATLAB (with the two toolboxes above) and [XFOIL](https://web.mit.edu/drela/Public/web/xfoil/). Put `xfoil.exe` in `design-pipeline/phase3/data/`.
2. In MATLAB, at the top of this folder, run `run_pipeline`. For run_011 Design 1 it runs Phase 4 (kinematics) and the Phase 7 Fusion export. Options:
   - `run_pipeline('search', true)` runs the whole Phase 3 search first (`run_all`, 30-60 min) and uses its newest run
   - `run_pipeline('design', 2)` or `run_pipeline('run', 'run_009')` picks another design or run
   - `run_pipeline('solidworks', true)` also builds the Phase 5 SolidWorks assembly (needs SolidWorks and Python 3 with `pywin32`; the standard Python 3.13 install is found automatically, otherwise set `s.python_exe` in `phase5/sw_settings.m`)
   - `run_pipeline('model', true)` also re-optimises the design for the 1:5.5 physical model (Phase 3m, follow mode) and builds it in SolidWorks (Phase 6, about an hour)
   - `run_pipeline('cfd', true)` also runs the airflow around the design in Ansys Fluent (needs Ansys Student 2026 R1 and Python packages, see [`phase8`](design-pipeline/phase8/README.md))
   - for a completely new design after changing the settings: `run_pipeline('search', true, 'solidworks', true, 'model', true)`
3. In Fusion: Shift+S > Scripts and Add-Ins > `BuildFlap` (full size, [`phase7`](design-pipeline/phase7/README.md)) or `BuildModel` (1:5.5, [`phase7m`](design-pipeline/phase7m/README.md)) > Run.

Each phase can also be run on its own: the command is at the top of its README.

Included results: the final aircraft-scale run (`run_011`) with its Fusion models (`phase7` full size, `phase7m` 1:5.5, as .f3d files), and the 1:5.5 physical-model design that follows its Design 1 (`phase3m/results/mrun_006_follow_belt_nolock`) with its Phase 6 SolidWorks model (`phase6/results/from_mrun_006_follow_belt_nolock`). Phase 8 includes the loads, pressures and pictures of the solved CFD cases, but not the large mesh and Fluent files.

## Team

See [CREDITS.md](CREDITS.md).

## Sources

The research papers used are listed in [`docs/research/skin_overview_notes.md`](docs/research/skin_overview_notes.md) and the phase summaries; they are not included here for copyright reasons.

## Copyright / Licence

© 2026 Fidel Martinez Bayliss and Lucas Grossschupff. All rights reserved.

No permission is granted to copy, modify or redistribute this work without written permission from the authors. See [LICENSE](LICENSE).

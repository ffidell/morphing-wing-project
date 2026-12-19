# Phase 6: the scaled physical model in SolidWorks

**What it does:** Builds the 1:5.5 physical model as a fully equation-driven, editable SolidWorks model (belt or hidden-rubber skin).  
**Needs:** MATLAB, SolidWorks, Python 3 with pywin32; a Phase 3 or 3m run.  
**Run:** `run_model(1, 'mrun_006')`  
**Outputs:** `results/from_<run>/design_<k>/`: parts, assembly, `model_parameters.txt` (published: from mrun_006).

Phase 6 turns one Phase 3 design into a SolidWorks model you can build. Phase 5 used fixed coordinates.
Here every sketch is made with normal SolidWorks tools (sketch, extrude, cut, reference planes and axes), and
every point in every sketch is a real dimension. Each dimension is driven by an equation on a small set of shared
values, so you change a value once and the whole model follows.

Phase 5 is unchanged and still works as before.

## How to run it

1. Open SolidWorks.
2. In MATLAB, go to `design-pipeline\phase6` and run:

```matlab
run_model(1)                  % design 1 of the run set in m6_settings.m (mrun_006)
run_model(3, 'run_007')       % design 3 of another run
run_model(1, '', false)       % write the data files only, no SolidWorks
run_model(1, 'mrun_001')      % design 1 of a Phase 3m (physical-model) run
```

**Physical-model runs (Phase 3m, added 1 Dec 2026).** A run name starting `mrun_` reads `..\phase3m\results\mrun_###`.
Phase 6 builds only the hidden-rubber skin, so the run must have `s.skin_type = 'rubber_slot'` (it stops with a message
otherwise). Those designs are **already model size**, so `s.scale` in `m6_settings.m` is **ignored** for them: the scale, `bolt_min`,
`pin_clear`, `rim`, `skin_t`, `fit_clear` and `n_mech` come from that run's own settings (`model_setup.mat`), and every
plate is that run's `plate_t`. SolidWorks builds each part as full-size number x `"scale"`, so Phase 6 hands it the model
geometry divided by the scale: the build at `"scale"` is exactly the model, with exactly its bolts (checked on a test
run: pivots agree to 1e-13 mm). The output goes to `results\from_mrun_###\design_k\` and the files start `Rm###_Dk_`.
`m6_settings.m` still controls the CAD details (`slot_gap`, `shell_t`, `tail_t`, `layer_gap`, `ground_t`, `fix_hw`).
If you line the slots with tape (Phase 3m README), add its thickness to `slot_gap`. Do not change `"scale"` in the
model's `model_parameters.txt` for a model run: the design was optimised at that size.
A `run_` name works exactly as before (it still needs `p.skin.type = 'rubber_slot'` in Phase 3's `mw_params.m`).

The build runs in the background and takes about an hour, because every sketch point gets two dimensions and an
equation (the wing shell and each skin take around 10 minutes each). MATLAB is free while it runs. Progress goes
to `build_log.txt` in the output folder; it is finished when the last line says `assembly saved`.
At the end the script drives the slider to each flap angle and checks that link 4 turns by the Phase 3 angle.

To restart a build that stopped part-way, run this from a Command Prompt. It keeps the parts already saved and
builds the rest:

```
python sw_model.py "<output folder>" --resume
```

(`python` = the Python with pywin32 that `s.python_exe` in `m6_settings.m` points to; give its full path if
`python` on your PATH is a different one.)

Phase 6 builds the hidden-rubber skin (`'rubber_slot'`) and, since 13 Dec 2026, the roller belt (`'belt'`: one
closed belt part with a configuration per flap angle, clamp plates on the fixed wing, and a trailing-edge roller).
Bolt and nut parts are only made with `s.make_bolts = true` in `m6_settings.m`. Runs are not renumbered: the model of `run_006` goes to `results\from_run_006\design_1`, and a
later `run_007` gets its own folder.

## What you get

All files are in `results\from_<run>\design_<k>\` and start with a prefix such as `R006_D1_`.

| File | What it is |
|---|---|
| `..._Model.SLDASM` | The assembly. Open this one. |
| `model_parameters.txt` | **The values you edit** (scale, hardware toggle, thicknesses). All parts link to it. |
| `..._Skeleton` | Pivots O and C (`Axis_O`, `Axis_C`), the layer planes of each mechanism (`M1_L1` ...), `Drive_ref`, and the `Rubber_reference` sketch showing where the rubber runs. |
| `..._Wing_fixed` | Fixed front section as a hollow shell (`shell_t`), plus the upper and lower slot guides. |
| `..._Interior_structure` | **Empty on purpose.** Model your spars, ribs and ground plates in here (see below). |
| `..._Tail` | Tail as an open-front shell (`tail_t`). It goes solid near the trailing edge where it is too thin to be hollow. |
| `..._Skin_upper`, `..._Skin_lower` | TPU skins (`skin_t`), from inside the slot to the tail. There is one configuration per flap angle: `flap_m2`, `flap_p0`, `flap_p10`, `flap_p20`, `flap_p30`. |
| `..._Link1_Slider` ... `..._Link5_CD` | The links. Link 4 and the tail rib plate are one part, `Link4_PD_Tail`. |
| `..._Bolt_X`, `..._Nut_X` | A hex bolt and nut for each pin A, B, O, P, D and C. |
| `drive_values.csv` | Slider travel at the model scale for each flap angle, checked in the assembly. |
| `model_data.json` | Full-size geometry from Phase 3. The build reads it; you don't need to open it. |

## Changing the model yourself

Open `model_parameters.txt` in Notepad, change a value, save, then go to the assembly in SolidWorks and press
**Ctrl+Q** (full rebuild). You can also edit the values in SolidWorks under *Tools > Equations*: they are linked to
the file both ways.

| Value | Start | Meaning |
|---|---|---|
| `"scale"` | 0.2 | Model size / full size (for `mrun_` models it is the Phase 3m run's scale: leave it). Set it to 0.25 for 1/4. Everything resizes (checked: at 0.25 the chord goes from 760 to 950 mm, the span from 400 to 500 mm, and plates AB and L3 snap up to 4 and 5 mm). A full rebuild takes about 4 minutes. |
| `"fix_hw"` | 0 | 0 = each bolt is the scaled Phase 3 pin, snapped to the nearest real M size (3, 4, 5, 6, 8, 10, 12, 16, 20 or 24, never below `bolt_min`; M3 and M4 added 13 Dec 2026). 1 = every bolt is `bolt_fixed`, whatever the scale. |
| `"bolt_fixed"` | 5 | Bolt size when `fix_hw` = 1 (M5). |
| `"bolt_min"` | 3 | Smallest bolt when snapping (M3; was M5 until 13 Dec 2026). |
| `"pin_clear"` | 0.2 | Hole = bolt diameter + this (mm). |
| `"rim"` | 2 | Material left around each hole (mm). Keeps the lugs small, to leave room for the TPU. |
| `"skin_t"` | 1.5 | TPU skin thickness (mm). |
| `"slot_gap"` | 0.5 | Clearance on each side of the skin in its slot (mm). |
| `"shell_t"` | 2 | Wall of the fixed front section and the slot guides (mm). |
| `"tail_t"` | 2 | Wall of the tail shell (mm). |
| `"fit_clear"` | 1 | Gap between the link-4 plate and the skins (mm). |
| `"layer_gap"` | 1 | Gap between link layers, i.e. a washer (mm). |
| `"ground_t"` | 3 | Thickness of the ground plates assumed either side of each mechanism (mm). Sets the length of the O and C bolts. |

Plate thicknesses (`t_S`, `t_AB`, `t_L3`, `t_L4`, `t_CD`) are worked out from the Phase 3 lug thickness times
`"scale"`, then snapped to stock plate: 2, 3, 4, 5, 6, 8, 10 or 12 mm. Bolt lengths (`len_X`) follow from the
plates. Don't edit the lines that hold full-size Phase 3 values (`dfull_X`, `tfull_X`); change the ones above.

If you change only the file and rerun `run_model`, your edited `model_parameters.txt` is kept, not overwritten.
Delete it to go back to the values in `m6_settings.m`.

## Moving it

- The links are mated pin to pin (axes) and to their layer planes. Drag the slider (Link 1) along the chord to
  move the flap.
- `Drive_slider` is a distance mate from `Drive_ref` to the slider. It is suppressed. Unsuppress it and type a
  value from `drive_values.csv` to set an exact flap angle. A rebuild after changing it takes a minute or two,
  because every part re-solves its equations.
- The second mechanism's slider is mated to the first, so both move together.
- The tail is mated to the Top and Right planes of link 4 of mechanism 1, so it turns with the flap, and to the
  skeleton's Front plane, so it stays at its place along the span.
- **The skins don't follow when you drag.** They are fixed in the `flap_p0` configuration. To see the skin at
  another angle, pick that configuration on the skin component. The skin shape at each angle comes from Phase 3's
  hidden-rubber model.

## Adding your interior structure

Open `..._Interior_structure.SLDPRT` (or edit it in place in the assembly) and model ribs, spars, ground plates
and the rubber anchors there. Useful references:

- The skeleton planes `M1_G` / `M1_GT` (and `M2_...`) are the faces of the ground plates either side of each
  mechanism.
- `Axis_O` and `Axis_C` in the skeleton are where the fixed pivots go through your ground plates.
- `Rubber_reference` in the skeleton shows each rubber's path from the slot to its anchor.
- The inner face of `Wing_fixed` is where the structure meets the shell.

To link the part to the same values, open *Tools > Equations* in it, tick *Link to external file*, and pick
`model_parameters.txt`. Its dimensions can then use `"scale"`, `"shell_t"` and the rest.

One SolidWorks quirk found while building this: SolidWorks 2025 rejects an equation that contains the number 2000
written on its own (for example `"span" = 2000 * "scale"`). Write `1000 * 2` instead. 1999 or 2000.5 are fine.

## What to check (known limits)

- **Run_006 design 1 does not pass the hidden-rubber rules.** It was optimised before the rubber was added: the
  upper rubber needs about 772 mm of length (full size) against about 572 mm of room, and pin B enters the upper
  rubber pocket at 30°. The model is built anyway so you can see the layout. A new Phase 3 search with
  `rubber_slot` would find designs that fit.
- **There are no bearings.** In the hidden-rubber layout nothing rolls: the skins slide in slots. The joints are
  bolts in plain holes (`pin_clear`).
- **Check for clashes** with *Evaluate > Interference Detection*, mainly bolt heads and nuts against other links,
  and at different flap angles.
- The O and C bolts are sized for ground plates `ground_t` thick, which you haven't modelled yet.
- The tail shell's switch from hollow to solid is placed at build time. If you make `tail_t` much bigger, rebuild
  with `run_model` rather than only Ctrl+Q.
- The skin ramps from inside its slot up to the surface over one skin step aft of the slot mouth, leaving a small
  step at the mouth.

## Skin type in run names (1 Dec 2026)

Phase 3 and 3m run folders now end with their skin type (`run_009_rubber_slot`, `mrun_002_rubber_slot`). You can still type the short name (`'run_006'`, `'mrun_001'`). New outputs go to `results\from_<full run name>\`, e.g. `from_run_009_rubber_slot`; the file prefix stays short (`R009_D1_`, `Rm001_D1_`).

Run names now also end with the lock (`_nolock`, `_lock-link3`), e.g. `run_009_rubber_slot_nolock`; the short name still works.

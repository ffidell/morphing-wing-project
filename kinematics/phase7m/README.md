# Phase 7m: 1:5.5 wind-tunnel model in Fusion

**What it does:** Builds the 1:5.5 wind-tunnel model in Fusion: the Phase 7 design scaled by 1/5.5 (chord 691 mm, span 210 mm, two mechanisms), with the model's own parts (1 mm TPU belt, printed covers, 3 mm aluminium links, ribs, actuator).  
**Needs:** Fusion. To re-make the model for a new design: Python 3 with numpy and shapely (`export_fusion` in Phase 7 does this for you).  
**Run:** in MATLAB, `export_fusion(1, 'run_011')` in `phase7`; then in Fusion: Shift+S > Scripts and Add-Ins > + > pick `fusion/BuildModel` > Run.  
**Outputs:** `geometry scripts/fus_data.json` and a new (unsaved) Fusion design; optionally DXF, STL and drawings in `geometry scripts/out/`.

The design comes from `../phase7/current_design.json`, and the full-size geometry from `../phase7/fusion/BuildFlap/BuildFlap.py`, scaled down. The scripts were written by Lucas Grossschupff.

This is not the same linkage as the Phase 6 SolidWorks model: Phase 6 builds mrun_006, which was re-optimised at model size (Phase 3m). Phase 7m is the full-size design scaled down.


## Model specification (from Lucas's notes)
| Item | Value |
|---|---|
| Scale | 1:5.5 of the 3.8 m chord station |
| Chord / span / max thickness | 690.9 / 210 / 96.7 mm |
| Belt | TPU 95A, 1.0 mm, printed flat (upper 216.4 x 210, lower 204.0 x 210 mm) |
| Elastic tip | Natural latex 0.5 mm, free length 24.7 mm, cut 40.7 x 210 mm |
| Roller | Stainless rod, diameter 3 h9; trailing-edge thickness 4.0 mm |
| Links, ribs, spar, cheeks | EN AW-6082-T6, 3 mm, waterjet (DXF); pivot holes 4 H9 (cut 3.6, ream) |
| Pivots | M4 ISO 4762 / ISO 4014 with ISO 10511 nyloc nuts, ISO 7089 washers, spacers |
| Actuator | Actuonix L12-10-210-12-P (10 mm stroke, 80 N); 9.0 mm used, 0.5 mm margin each end |
| Tunnel mount | Aluminium tube 20 x 2 at 30 % chord, 40 mm out of each end face |

**TPU thickness:** chosen so the belt's bending stiffness relative to the air load (EI / q c^3) equals the full-scale carbon belt at about 15 m/s, with TPU E of about 30 MPa: 0.94 mm, rounded to 1.0 mm. A stiffer TPU (E 60 MPa) would need 0.8 mm.

**Open points:** friction neglected (pure roller); tunnel size and mounting unknown (the tube is a placeholder); actuator rear-mount geometry to confirm on the real part (the cheek slots give +/-3 mm); the TPU belt needs a print bed of at least 250 x 220 mm; the actuator force limits the test speed to about 15 m/s at most.

## Geometry scripts (Python)
| Script | What it does |
|---|---|
| `export_fus_all.py` | Writes `fus_data.json` (fixed parts and poses -2, 0, 10, 20, 30) for `BuildModel` |
| `clash.py` | Clash check from -2 to +30 deg; exits with an error if anything clashes |
| `check2.py` | Clearances |
| `outputs.py` | DXF (waterjet) and STL (print) files; needs trimesh, ezdxf, manifold3d, mapbox_earcut |
| `sheets.py` | Drawings PDF; needs matplotlib |
| `base.py`, `geo.py`, `parts.py`, `hw.py`, `bom.py`, `dwg.py`, `export_fus.py` | Shared geometry, parts list, drawing helpers |

`BuildModel` switches at the top: `INCLUDE_FASTENERS` (False = no pins, bolts or nuts), `POSES`, `VISIBLE_POSE`.

Check (18 Dec 2026): no clashes from -2 to +30 deg, minimum clearance 0.8 mm.

## Saved model
`results/from_run_011_belt_nolock/design_1/R011_D1_model_1-5.5.f3d` (2.8 MB) is the build of run_011 Design 1 at 1:5.5, made on 18 Dec 2026 with fasteners off. Open it in Fusion (File > Open > Open from my computer). `R011_D1_model_1-5.5.png` is a picture of it.

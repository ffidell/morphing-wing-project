# Phase 1: packaging and aerodynamic loads

**What it does:** Research before any modelling: the space available inside the SC(2)-0414 aerofoil, the flap loads at landing and cruise from XFOIL, and pin materials.  
**Needs:** MATLAB only to redraw the load figure.  
**Run:** `make_fig3_load_coefficients` (redraws `fig_load_coefficients.png`); the rest is notes  
**Outputs:** the CSV tables and figures in this folder.

## Files
| File | What it is |
|---|---|
| [`phase1_summary.md`](phase1_summary.md) | The Phase 1 checkpoint: check of the first linkage script, A320 reference data, packaging envelope, loads |
| [`pin_materials.md`](pin_materials.md) | Pin and lug material options |
| `aero_coefficients.csv` | XFOIL load coefficients used later in Phases 2 and 3 |
| `envelope_sc20414_aft.csv` | Inner envelope of the aft aerofoil (space for the mechanism) |
| `fig_load_coefficients.png`, `make_fig3_load_coefficients.m` | Load coefficient figure and the script that draws it |
| `phase1_packaging.png` | Packaging sketch |

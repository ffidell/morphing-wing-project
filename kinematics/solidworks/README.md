# Phase 0: the original linkage

**What it does:** The starting design and the baseline for every comparison: the original six-link linkage as SolidWorks parts and an assembly, its link lengths, and the first scripts.  
**Needs:** SolidWorks to open the models; Python 3 with pywin32 to re-run the build scripts; MATLAB for the two first scripts.  
**Run:** open `MorphingWing_Assembly.SLDASM` in SolidWorks  
**Outputs:** none (the models are already here).

## Files
| File | What it is |
|---|---|
| `link_lengths.txt` | Link lengths of the original linkage (linked into the SolidWorks models as external equations) |
| `MorphingWing_Kinematics.SLDPRT` | One-part, equation-driven layout of the linkage |
| `MorphingWing_Assembly.SLDASM`, `Link0`-`Link5` `.SLDPRT` | Draggable assembly, one part per link |
| `internal design prototype 1.SLDPRT` | First internal design prototype |
| `build_morphing_wing.py`, `add_link_bodies.py`, `build_assembly.py` | The first Python scripts that built these models through the SolidWorks API |
| `Moprhing_wing.m.txt` | The very first MATLAB kinematics script (loop equations F1, F2) |
| `morphing_wing_statics.m` | The first pin-force calculation |
| `*_preview.png` | Screenshots of the models |

The hand derivation of the loop equations is in [`docs/`](../../docs/).

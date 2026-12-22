# Assumptions

Assumptions made in the morphing trailing-edge flap project (A320 wing section, chord 3.8 m, NASA SC(2)-0414).
Each entry states the assumption and the value used; where it matters, how it compares with the real aircraft and what it affects.
Values are those in the model for run_011_belt_nolock (2 Dec 2026), the run of the final design (Design 1); checked against the live settings on 8 Dec 2026. Source files: `design-pipeline\phase3\mw_params.m`, `design-pipeline\phase3\mw_opt_settings.m`, `design-pipeline\phase4\kin_settings.m`.
[EST] = estimated value, not taken from a source or a chosen product.

---

## A1. Moving chord of the trailing-edge device: 30 % of chord

**Assumption.** The part of the wing section that moves is the rear 30 % of the chord (1140 mm at the 3.8 m station):
- fixed structure from the leading edge to 70 % chord;
- flexible section from 70 % to 85 % chord;
- solid tail from 85 % chord to the trailing edge.

In the model: `p.layout.x_flex_start = 0.70` and `p.layout.x_flex_end = 0.85` in `design-pipeline\phase3\mw_params.m`.

**Comparison with the A320.** The real A320 flap is smaller: about 21 % of chord at this station (mean flap chord about 0.79 m, from a flap area of 21.1 m² and a flap span of 0.78 of the 34.1 m wing span; Jenkinson, Simpkin & Rhodes, *Civil Jet Aircraft Design*, Data A). The moving chord used here is therefore about 40 % larger than the A320's.

**Fowler flap baseline.** The conventional single-slotted Fowler flap used as the reference case for the CFD comparison (file name HF-v01, "Hinged flap baseline v01") uses the same 30 % chord, starting at the same 70 % chord position, so the two concepts are compared at equal moving chord.

**Effect.** Lift, air loads and actuator forces are higher than they would be for an A320-sized flap at the same deflection. Absolute values should not be read as A320 values; comparisons between the morphing and Fowler flap concepts are unaffected because both use the same moving chord.

**Justification.** *(to be completed by the team)*

---

## Wing and station

**A2. One 2D wing station.** The wing is analysed at a single spanwise station: the kink, 37 % of the half span, chord 3.8 m, airfoil NASA SC(2)-0414. Sweep, taper, twist and spanwise variation of the loads are ignored. The chord is derived from the A320 planform at the kink, not taken from Airbus data.

**A3. Span per mechanism: 1.0 m.** One mechanism carries 1.0 m of span. All forces are per mechanism.

**A4. Flap range: −2° to +30°** (flap down positive). The linkage must also still assemble up to +40° (see A33), giving a 10° margin.

**A5. Rigid structure.** The fixed structure ahead of 70 % chord is perfectly rigid, and the ground pivots O and C are fixed to it. The solid tail (85 % to 100 % chord) is a rigid body.

**A6. Placement of the linkage.** Pivot O is at 70 % chord. Its height through the thickness and all link lengths are design variables (A38). The slider rail is straight and parallel to the chord (tilt 0°), at a height above O that is also a design variable.

## Kinematics

**A7. Planar, rigid, ideal linkage.** The six-link linkage moves in one plane. Links are rigid. In the kinematics the pins have no clearance, friction or elastic deflection (clearance and stretch are estimated separately, see A30).

**A8. Quasi-static motion.** No inertia or dynamic effects. Velocities and accelerations (Phase 4) are given per unit screw speed and screw acceleration, because no actuator speed has been chosen.

**A9. Flap angle = tail rotation** (δ = −φ). The assembly branch closest to the neutral pose is used throughout; the linkage is never assumed to switch branch.

**A10. Link CD closes the loop at neutral.** Its length is not a free variable: it is set so the linkage assembles at δ = 0.

**A11. Link 4 and the tail rib are one rigid plate (option B, 26 Nov 2026).** Points E and T are rigid points of that plate, with no pins or lugs. For the bar forces, link 4 is treated as the pin-jointed truss P-D, D-T, P-T, P-E, T-E.

## Skin

**A12. Roller-belt skin (Attempt 3, Lucas, 26 Nov 2026).** Two carbon strips (IM7/8552 ±45°, 14 plies, 1.834 mm) fixed at 70 % chord top and bottom, joined by a natural-rubber section (2.0 mm) that wraps a roller in the trailing edge. The carbon only bends; the rubber takes the change in total belt length. Friction at the roller and on the tail is neglected (pure roller).

**A13. Assumed skin shape.** The flexible skins follow a cubic curve, tangent to the fixed skin and to the tail at both ends (a thin strip clamped at both ends). This is an assumed shape, not one calculated from skin stiffness and air pressure. Skin lengths and curvatures are measured along it. The skin stays smooth: no wrinkling and no bulging between supports.

**A14. Belt material values.**
- Rubber modulus 2.47 MPa (about 50 Shore A, from the Gent relation) [EST ±25 %].
- Rubber pre-stretch 5 % on the shortest belt path.
- Cold cases: rubber modulus × 3 at −55 °C (cold-soaked after cruise; all five load cases are treated as cold) [EST, range ×2 to ×10].
- Carbon bending stiffness D11 = 26 414 N·mm per mm of span (cold-dry, the stiffest case). Hot-wet: 24 872.
- Carbon-rubber joint never closer than 15 mm to the roller. Liner under the belt on the tail: 0.3 mm.

**A15. Belt limits** (from Lucas and the material handover). Rubber peak strain (membrane + bending round the roller) ≤ 21 %; carbon curvature change from the moulded shape ≤ 5 per m (0.46 % surface strain). Both limits are **applied in the design search** since 2 Dec 2026 (`o.use_belt_rules = true`, run_011). Run_011 Design 1: rubber peak strain 21.0 %, carbon curvature change 3.58 per m.

**A16. How the belt loads the tail.** One tension acts along the whole belt; it acts on the tail at E and T along the skin. The roller load stays inside the tail. Because the belt slides over the tail, only the part of the skin air load normal to the skin reaches it. Carbon bending enters as a moment on link 4.

*(Earlier skin models, kept in the code but not in use: stretch skin, silicone, E 2 MPa, t 5 mm, 16 % pre-stretch, both ends fixed, tension only (team decision 21 Nov 2026, replaced 26 Nov 2026); sliding stiff skin with friction 0.1.)*

## Air loads

**A17. 2D XFOIL loads.** Air loads come from XFOIL tables (2D only).
- Landing regime: Mach 0.2, Reynolds number 18 million.
- Cruise regime: Mach 0.707 (the component normal to the sweep), Reynolds number 22 million. The cruise Mach number is used for the cruise cases even at VMO near sea level.

**A18. Attached flow.** The default air-load model is "attached" (no flow separation), treated as conservative. Checked 8 Dec 2026 for run_011 Design 1 with the viscous model (only `p.aero.model` changed): peak screw force 79.9 → 71.6 kN (−10 %), pin O 129.4 → 115.5 kN (−11 %) in the cruise sizing case, and −36 % at +30° flaps down. So attached flow is conservative for steady loads; unsteady loads from separation (buffet) are not modelled.

**A19. Load-factor model.** Each case's load factor and aircraft mass set the lift the section must carry: wing CL = n·m·g / (q·S), with S = 122.4 m². The section lift is k × wing CL, with k = 1.06 from Schrenk's approximation (ignores sweep, fuselage and part-span flaps). The angle of attack giving that lift is found from the tables. If it is not reached below 12° (landing) or 4° (cruise), the section is taken as stalled and loads are taken at the highest lift below that angle.

**A20. Load cases.**

| Case | Speed | n | Mass |
|---|---|---|---|
| Limit, flaps down | VFE 177 kt | +2.0 | 64.5 t (maximum landing weight) |
| Limit, cruise | VMO 350 kt | +2.5 | 78 t (maximum take-off weight) |
| Limit, cruise −1 g | VMO 350 kt | −1.0 | 78 t |
| Typical approach | 136 kt | +1.0 | 64.5 t |
| Typical cruise | M 0.78, FL370 | +1.0 | 65 t |

Sea-level density (1.225 kg/m³) is used for the cases defined by airspeed (VFE, VMO, approach); typical cruise uses the pressure at FL370. Gust loads are not included: the limit cases are manoeuvre load factors at limit speeds.

**A21. Loads for the reference shape.** The tables were computed for one reference flap shape (the original linkage). A design whose tail moves differently (up to the 57 mm allowed, A34) still gets the reference-shape loads during the search. For the top designs, `run_xfoil_check` recomputes the loads on each design's own shape, calibrated so the baseline reproduces the tables exactly (only the difference between the design and the baseline is added). For run_011 Design 1 the own-shape loads leave every sizing value unchanged (peak screw 79.94 kN, pin O 129.4 kN, gap ratio 1.054); flaps-down forces are 4–8 % lower. No redesign was needed.

**A22. Load paths.** Each flexible skin acts as a simply supported strip: part of its air load goes to the tail end (E upper, T lower), the rest to the fixed structure. The tail air load is split evenly between T and E, with its moment carried as a couple between them. Loads are interpolated linearly between table points.

**A23. Tail weight ignored** (0 kg/m).

**A55. Sweep only partly included in cruise.** The cruise air loads use the Mach number normal to the 25° sweep (0.707), but the full dynamic pressure. Simple sweep theory would also multiply the dynamic pressure by cos²(25°) = 0.82, and raise the section lift coefficient to match. Checked 22 Dec 2026 for run_011 Design 1 with the attached-flow XFOIL loads: peak screw force 79.9 → 67.6 kN and pin O 129.4 → 109.1 kN (both about −15 %). The value used is therefore conservative in this model. Shocks are not covered by XFOIL and are checked by CFD (Phase 8). The landing cases do not include sweep.

## Lock and actuator

**A24. No mechanical lock in cruise** (`p.lock.type = 'none'`, since run_009). The screw holds the flap in every case. The three cruise cases are checked at −2° and 0°, and link AB, the slider and the screw carry the full cruise load; this is why the cruise limit case (VMO, +2.5 g) sizes the screw (79.9 kN for Design 1). Runs 003–008 used a lock instead: a bolt from the fixed structure into link 3 at pin B.

**A25. Screw actuator.** The actuator is a screw loaded only along its axis. A guide carries the side load from link AB, with friction coefficient 0.10 (PTFE plain slide) [EST; about 0.005 for a rolling rail]. Screw force = |force along the rail| + 0.10 × |side load|. Screw efficiency, torque, shaft buckling and the length of the screw body (0 mm assumed ahead of the slider) are not modelled.

## Structure and sizing

**A26. Material.** Links: aluminium 6061-T6, typical handbook values (E 68.9 GPa, yield 276 MPa, shear yield 0.577 × yield, bearing yield 386 MPa at e/D 2.0 and 342 MPa at e/D 1.5, density 2700 kg/m³).

**A27. Safety factor 1.5 on yield at limit load.** No ultimate-load check, no fatigue check, no fitting factor.

**A28. Pins and lugs.**
- Pins: 15-5PH H1025 stainless steel (yield 1000 MPa), double shear (clevis), smallest pin 6 mm.
- Bushings: nickel-aluminium bronze, 2 mm wall. Hole = pin + 2 × bushing wall.
- Lugs: thickness = pin diameter; outer radius = 1.5 × hole diameter (e/D 1.5), enlarged if shear-out or net-section tension needs it. Simple hand formulas without lug efficiency factors; the clevis plates are taken as half the lug thickness, each carrying half the load. The bushing wall itself is not checked.
- Pin diameter = largest of shear, bearing and pin bending (bending usually decides).

**A29. Link sizing.** AB and CD are solid round two-force bars (axial stress and Euler buckling). The triangular links 3 and 4 are sized as pin-jointed bars from their axial forces, as square bars (width = thickness), Euler buckling with pinned ends. The older cantilever-arm bending check (bracing ignored, conservative) is still reported but not used for the fit.

**A30. Estimates used only to compare designs.** Link mass (bending arms assumed 5 times wider than thick); tail free play from a pin-to-hole clearance of 0.1 mm [illustrative]; tail rotation from link stretch under limit load.

## Fit inside the wing

**A31. Sized fit check.** Every pin needs its lug radius, and every link half its width, plus the skin thickness (carbon + liner, about 2.1 mm) plus 3 mm clearance, between it and the inside of the skin. Checked at every flap angle of the sweep and at 21 points along each link. The last 70 mm of bars P-E, P-T and D-T is part of the link 4 / tail-rib plate (trimmed to the belt track) and is not checked.

**A32. Parts in different planes.** Links and lugs may cross each other in the drawing plane: they are assumed to be stacked in different planes in CAD. The gap is measured to the skin only, not to ribs or stringers.

## Design rules

**A33. Reach.** The linkage must assemble, with the screw stroke always increasing, from −2° to +40°.

**A34. Tail path.** The tail's front face must stay within 10 % of the flexible length (57 mm) of the reference path, the flap shape the air loads were computed for.

**A35. Screw lean.** Link AB may lean at most 15° from the screw axis (side load at most 27 % of the AB force).

**A36. Transmission angles.** At B (AB on OB) and at D (CD on PD) the angle must stay between 40° and 140°.

**A37. Rear spar.** The A320 rear spar position is not public (typical transport rear spars sit at 55–70 % chord, about 65 % most often). The rear spar rule is **off** in the current runs (`o.use_spar_rule = false`); with it on, every fixed point and the slider's travel must sit aft of the spar.

## Design search

**A38. Search space.** Ten design variables, each within fixed bounds (for example L_OP 150–500 mm, xC −250–0 mm). Designs outside the bounds are never tried.

**A39. Search method.** Genetic algorithm (population 120, up to 80 generations, stopping after 25 generations without improvement, 6 elite designs, crossover 0.8, random seed 1; the first generation also holds the baseline and earlier good designs from `ga_seed_designs.csv`), then the best 8 designs are polished with `patternsearch` aiming for 5 % spare room, and the top 5 are kept. Run_011: 4,954 designs evaluated, 1,369 pass every rule. This gives good designs, not a guaranteed global optimum.

**A40. What "better" means.** Score = screw force / 100 kN + 0.5 × peak pin force / 150 kN + 0.25 × (sum of the six pins' own peak forces) / 500 kN + 0.5 × 100 mm / screw stroke, forces over the limit cases (pin-sum term since 30 Nov 2026, stroke term since 2 Dec 2026, so a longer stroke scores better); lower is better. Run_011 Design 1: 0.799 + 0.431 + 0.226 + 1.009 = 2.466. While polishing, a broken rule adds 100 × its violation, so it always costs more than any force saving.

## Kinematics, comparison and checks (Phases 4 and later)

**A41. Phase 4 kinematics.** The same rigid, ideal, planar linkage as A7, solved with the closed-loop equations of the hand sheet (Newton, step 0.5°, from neutral). The dead-point margin is searched up to 180°.

**A42. Design scorecard.** Build tolerance: each length, the slider height and the position of pivot C is taken as ±1 mm off, one at a time, and the flap-angle errors are combined as a root sum square. Scores fall from 100 for the best design to 0 at 30 % worse. Category weights are equal by default.

## Roller-slot skin (alternative to the belt, `p.skin.type = 'roller_slot'`, added 29 Nov 2026)

**A43. Roller-slot layout.** Both skins are carbon (IM7/8552 ±45°, 1.834 mm, the same laminate as the belt). The upper skin is fixed at both ends and only bends. The lower skin is fixed to the tail at T; its front end slides in and out of a straight slot at 70 % chord, along the fixed lower skin.

**A44. Frictionless rollers.** The slot rollers have no friction (rolling friction of about 0.002–0.005 is neglected). The lower strip therefore carries no force along itself at the slot, and the pinch forces at the slot mouth do not add to the screw force.

**A45. Moulded at 0°.** Both carbon strips are moulded in the cruise (0°) shape; the part inside the slot is moulded straight. Bending is counted from that shape, with the lower strip's material tracked as it moves through the slot.

**A46. Upper skin length rule.** The upper skin length must stay within ±0.2 % of its cruise length at every flap angle. Any stretch left is carried as tension (tension only), with an in-plane modulus of 21.2 GPa: 18.9 GPa for the ±45° laminate from the ply data in the material handover (laminate theory), × 1.12 for cold-dry. A shorter skin is assumed to bow out and carry nothing.

**A47. Tail-path rule off for the roller slot.** A constant-length upper skin needs a different tail path from the reference one, so the 57 mm tail-path rule (A34) is not applied. The air-load tables are still those of the reference shape, so the top designs must be checked with their own XFOIL loads.

**A48. Slot air load.** The rollers take only forces across the lower strip; the along-skin part of the strip's air-load reaction at the slot end is neglected (the air load acts across the strip).

**A50. Wider search bounds for the roller slot.** For the roller slot only: height of O up to 95 % of the thickness (75 % otherwise), L_OP up to 600 mm (500), OC up to 300 mm (200), L_PD down to 20 mm (40), because a constant-length upper skin needs O high in the section.

**A49. Slot hardware [EST].** Roller diameter 12 mm, roller pairs 60 mm apart, pocket 30 mm deep inward from the lower skin, 20 mm of strip kept in the slot at its most pulled-out and 20 mm of spare depth. The hardware must keep clear of the pocket. Roller and bearing sizing and the seal at the slot mouth are not modelled.

---

## Hidden-rubber skin (`p.skin.type = 'rubber_slot'`, added 30 Nov 2026; used for run_009 and the model runs, not for the final design: the belt (A12) has been the default again since run_010)

**A51. Hidden-rubber layout.** Both skins are carbon (IM7/8552 ±45°, 1.834 mm), fixed to the tail at E (upper) and T (lower). Both front ends slide in and out of lined slots at 70 % chord; each slot runs just inside the fixed skin and follows its curve. The part of each strip inside its slot is moulded to the slot's curve. Each is pulled back into its slot by a rubber strap inside the wing, anchored on the fixed structure. No rollers. No constant-length rule on either skin.

**A52. Rubber straps [EST].** Natural rubber as the belt (E 2.47 MPa, 2 mm thick, full span width, ×3 stiffer in cold cases). Each strap's unstretched length is sized for each design so its strain runs from 2 % (strip slid furthest in) to 21 % (pulled furthest out). The anchors, with 20 mm for each anchor and joint, must sit aft of 55 % chord, because the rear spar position is not chosen; 20 mm of strip is always kept in the slot.

**A53. Slot friction [EST].** Coefficient 0.1 (PTFE-type liner). Normal force = 2 × the bending moment at the slot mouth / 60 mm guide length + the strip's air-load share at its front end, taken equal to its share at the tail end. Friction acts against the sliding (deploying by default), so it changes the strip pull on the tail; hysteresis between deploying and retracting follows from it.

**A54. Slot pockets.** Each slot and its rubber run in a pocket 30 mm deep inward from the skin, from the 70 % slot forward along the skin over the length the strip, stretched rubber and anchor need. The linkage hardware must keep clear of both pockets.

## Known limitations of the checks

- **Load check × 1.3.** `run_report` re-runs the top designs with the dynamic pressure × 1.3. With the load-factor model (A19) the required lift is fixed by n·W, so a higher dynamic pressure mostly lowers the angle of attack instead of raising the load. This check is therefore much weaker than "30 % more load" and should not be quoted as such.
- **Belt limits.** On since run_011 (A15). Earlier top designs (run_006, run_010) were found without them.
- **Rear spar rule off** (A37).

# Phase 1 checkpoint: packaging envelope and aerodynamic loads

Date: 16 Nov 2026. This is the Phase 1 snapshot as written then. Later decisions (full-size 3.8 m chord, screw actuator, no cruise lock) are in [Phase 3](../phase3/README.md) and [`ASSUMPTIONS.md`](../../ASSUMPTIONS.md).
Every value marked **provisional** is a placeholder used only to produce example numbers. It is not a design decision.

## 1. Check of `Moprhing_wing.m.txt` (now in `design-pipeline/solidworks/`)

- Ran unchanged (in Octave). 10 mm stroke takes phi from +2.00 deg to -30.05 deg, with theta from +1.01 deg to -13.43 deg.
- **Sign convention:** in the file, phi positive = trailing edge up. Flap deflection (down positive) is therefore `delta = -phi`. The file already covers the -2 deg to +30 deg target.
- Sensitivity is about 3.2 deg of flap per mm of stroke. The linkage reaches phi = -51 deg at 15 mm, -91 deg at 20 mm and cannot be assembled at 25 mm.
- The file uses OB = 40 and actuator height = 40 mm. `link_lengths.txt`, the SolidWorks model and `morphing_wing_statics.m` use 20 and 20. Which set is current is an open question.

## 2. Reference aircraft data

| Item | Value | Confidence |
|---|---|---|
| Wing area / span | 122.4 m2 / 34.1 m | Good (several sources) |
| Chord at fuselage side | 6.07 m | Medium (one secondary source) |
| Chord on centreline / tip | 7.05 m / 1.50 m | Low (student report) |
| Chord at kink | 3.7 to 3.9 m | **Derived**, not sourced: 7.05 m minus tan(27 deg) x 6.27 to 6.54 m |
| Kink position | 37 % of half span (6.27 m); the drawing shows 6.54 m | Medium |
| Sweep | 25 deg at quarter chord | Good |
| Flap type | Single-slotted Fowler, inboard and outboard panels, 40 deg maximum (35 deg on some variants) | Good (NASA CR-4746) |
| Flap chord fraction, rear spar position | **Not found** in a citable source. Generic transport values: rear spar 65 to 75 % chord | Open |
| VFE flaps FULL / VMO / MMO | 177 kt / 350 kt / M 0.82 | Good |
| Maximum landing weight | 64 500 kg (variants up to 67 400 kg) | Good |
| Approach speed at MLW | about 135 to 137 kt | Medium |
| Cruise | M 0.78 at FL350 to FL390 | Good |

SC(2)-0414 is a stand-in: the real A320 section is proprietary and is thinner outboard. The project proposal in `docs/research` names the **A350**, not the A320.

## 3. Packaging envelope (SC(2)-0414 outer profile)

Maximum thickness 14.0 % at 36 % chord. Trailing-edge thickness 0.6 %. Values are the outer mould line: skin thickness, link width and clearance still have to be subtracted (not yet defined).

| x/c (%) | Upper (% c) | Lower (% c) | Thickness (% c) | mm at c = 3.8 m | mm at c = 333 mm |
|---|---|---|---|---|---|
| 55 | +6.62 | -5.87 | 12.49 | 475 | 41.6 |
| 60 | +6.28 | -5.10 | 11.38 | 432 | 37.9 |
| 65 | +5.83 | -4.15 | 9.98 | 379 | 33.3 |
| 70 | +5.28 | -3.08 | 8.36 | 318 | 27.9 |
| 75 | +4.64 | -1.98 | 6.62 | 252 | 22.1 |
| 80 | +3.92 | -0.97 | 4.89 | 186 | 16.3 |
| 85 | +3.14 | -0.12 | 3.26 | 124 | 10.9 |
| 90 | +2.29 | +0.39 | 1.90 | 72 | 6.3 |
| 95 | +1.37 | +0.38 | 0.99 | 38 | 3.3 |
| 100 | +0.33 | -0.27 | 0.60 | 23 | 2.0 |

Full table: `envelope_sc20414_aft.csv`.

**Fit check of the current linkage (file values).** Provisional mapping: O on the camber line at 70 % chord, T at the trailing edge, so chord = 333 mm.

| Location | Needs | Available |
|---|---|---|
| Above O (slider rail, pin B) | 40 mm | 13.9 mm |
| Below O (pin C) | 20 mm | 13.9 mm |
| Above P (pin D) | 20 mm | 5.4 mm |

- Pins A, B, C and D are outside the skin at 0 deg and at +30 deg (see `phase1_packaging.png`).
- This is a proportion problem, so scaling everything up or down together does not fix it.
- With zero skin thickness and zero clearance, the pins only fit at neutral when the chord is at least 730 mm. O-T (100 mm) is then 13.7 % of chord, not a 30 % flap.
- During a +30 deg morph with hinges on the camber line, the upper skin must lengthen and the lower skin shorten by about 1.0 % chord at O and 0.5 % at P (3.3 mm and 1.6 mm at c = 333 mm).

## 4. Flight conditions (ISA)

| Case | Speed | Dynamic pressure q | Aircraft CL |
|---|---|---|---|
| Approach, MLW 64.5 t, sea level | 136 kt (70.0 m/s) | 3.00 kPa | 1.72 |
| Flap limit speed VFE, sea level | 177 kt (91.1 m/s) | 5.08 kPa | - |
| Cruise M 0.78, FL350 | 231 m/s | 10.15 kPa | 0.51 at 65 t |
| Cruise M 0.78, FL370 | 230 m/s | 9.23 kPa | 0.56 at 65 t |
| Cruise M 0.78, FL390 | 230 m/s | 8.38 kPa | 0.62 at 65 t |
| VMO 350 kt | 180 m/s EAS | 19.86 kPa | - |

Reynolds number at approach: 18 million at c = 3.8 m. Cruise drag coefficient about 0.032 (one secondary source).

## 5. Section loads on the morphing trailing edge

**Method.** XFOIL 2D panel code on SC(2)-0414, with the profile bent at two hinges following the linkage's own theta(phi) relation. Surface pressures are integrated separately over the mid segment (O to P, loads link 3) and the tip segment (P to T, loads link 4). Check: integrated lift matches XFOIL's own lift coefficient to 3 decimals.

- Landing: M 0.2, Re 18 million, angle of attack 5 deg (0 and 8 deg also run; hinge moment changes by about 6 % or less).
- Cruise: run at M 0.707 (Mach normal to the 25 deg sweep) and section cl 0.68, because XFOIL is not valid for transonic flow.
- "Attached" = inviscid, an upper bound. "Viscous" = XFOIL with boundary layer; the flow separates over the flap beyond about 10 to 15 deg and the load stops rising.
- **Provisional:** O at 70 % chord, P at 85 %, T at the trailing edge; skin segments rigid with links 3 and 4.

Coefficients: forces per (q x c), moments per (q x c^2), per unit span. Positive moment pushes the trailing edge up.

| delta (deg) | Mid Fn att. | Tip Fn att. | Flap M about O att. | Tip M about P att. | Mid Fn visc. | Tip Fn visc. | Flap M about O visc. | Tip M about P visc. |
|---|---|---|---|---|---|---|---|---|
| -2 | 0.084 | 0.073 | 0.0219 | 0.0049 | 0.081 | 0.069 | 0.0207 | 0.0046 |
| 0 | 0.103 | 0.082 | 0.0250 | 0.0054 | 0.098 | 0.077 | 0.0235 | 0.0050 |
| 5 | 0.142 | 0.109 | 0.0327 | 0.0065 | 0.132 | 0.098 | 0.0297 | 0.0057 |
| 10 | 0.204 | 0.126 | 0.0402 | 0.0075 | 0.182 | 0.103 | 0.0336 | 0.0060 |
| 15 | 0.267 | 0.149 | 0.0474 | 0.0085 | 0.209 | 0.100 | 0.0335 | 0.0058 |
| 20 | 0.308 | 0.163 | 0.0545 | 0.0093 | 0.205 | 0.100 | 0.0345 | 0.0066 |
| 25 | 0.380 | 0.182 | 0.0612 | 0.0100 | 0.212 | 0.112 | 0.0356 | 0.0074 |
| 30 | 0.424 | 0.196 | 0.0675 | 0.0107 | 0.199 | 0.122 | 0.0368 | 0.0081 |
| Cruise, 0 | 0.112 | 0.096 | 0.0290 | 0.0064 | 0.105 | 0.085 | 0.0259 | 0.0055 |

Full results (all angles of attack, force components): `aero_coefficients.csv`.

**Full scale, per metre of span, chord 3.8 m (provisional station):**

| Case | Flap normal force (N/m) viscous to attached | Hinge moment about O (N.m/m) viscous to attached |
|---|---|---|
| Approach 136 kt, +30 deg | 3 660 to 7 060 | 1 590 to 2 920 |
| VFE 177 kt, +30 deg | 6 200 to 11 960 | 2 700 to 4 950 |
| Approach, 0 deg | 1 990 to 2 100 | 1 020 to 1 080 |
| Cruise M 0.78 FL370, 0 deg locked | 6 660 to 7 300 | 3 450 to 3 860 |
| VMO 350 kt, 0 deg locked | 14 330 to 15 710 | 7 420 to 8 310 |

At the fuselage-side chord (6.07 m) forces are 1.6 times and moments 2.55 times higher.

**Scaling law:** force per span = coefficient x q x c; moment per span = coefficient x q x c^2.
Illustration only (c = 333 mm, 0.2 m span, +30 deg, attached flow): 0.21 N.m at 15 m/s, 0.37 N.m at 20 m/s, 0.83 N.m at 30 m/s, 4.5 N.m at the real approach speed.

## 6. Findings to act on

1. The current linkage proportions cannot fit inside SC(2)-0414 with T at the trailing edge.
2. Full-scale A320 loads and an RC servo or NEMA 17 are incompatible. The demonstrator needs its own chord, span and test airspeed.
3. The locked cruise case loads the mechanism more than the +30 deg approach case (about 1.3 to 2.2 times in typical conditions), because dynamic pressure is three times higher and a supercritical section carries lift near its trailing edge. The lock should not rely on motor holding torque.
4. A slotless morphing flap at +30 deg has separated flow in this 2D estimate. It will not match a slotted Fowler flap's lift. This is the "flow separation" metric in the proposal and needs CFD.
5. Uncertainty: 2D, no slat, no slot, no 3D effects; cruise is a subsonic approximation. Treat cruise numbers as +/-30 % until Phase 4 CFD.

## Sources

- SC(2)-0414 coordinates: UIUC airfoil database copy in AeroSandbox, https://raw.githubusercontent.com/peterdsharpe/AeroSandbox/master/aerosandbox/geometry/airfoil/airfoil_database/sc20414.dat
- NASA CR-4746, Rudolph, High-Lift Systems on Commercial Subsonic Airliners: https://ntrs.nasa.gov/api/citations/19960052267/downloads/19960052267.pdf
- A320 limitations (VFE, VMO, flap angles): https://cf-docs.flybywiresim.com/pilots-corner/a32nx-briefing/limitations
- A320-200 data (root chord, weights, speeds, drag): https://aircraftinvestigation.info/airplanes/Airbus_A320-200_CFM56.html and https://aircraftinvestigation.info/airplanes/A320-100.html
- Flap angle discussion: https://www.pprune.org/tech-log/316468-a320-flaps.html
- Kink ratio 0.37 (Jane's, via Coene thesis): https://www.fzt.haw-hamburg.de/pers/Scholz/arbeiten/TextCoene.pdf
- Planform ratios (KTH A320 modelling report): http://repo.poltekbangsby.ac.id/id/eprint/628/1/4.1%20Airbus%20A320%20(%20PDFDrive%20).pdf
- Centreline and tip chord (student report): https://sjcit.ac.in/wp-content/uploads/2022/03/Project-Report-1.pdf
- Generic spar positions: https://www.fzt.haw-hamburg.de/pers/Scholz/HOOU/AircraftDesign_7_WingDesign.pdf
- Cruise CL cross-check (CeRAS CSR-01): https://www.fzt.haw-hamburg.de/pers/Scholz/ewade/2015/SCAD2015_Schueltke_ReferenceAircraft.pdf

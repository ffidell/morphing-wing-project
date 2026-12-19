# Pin, bushing and lug materials for the morphing-flap linkage

Phase 1 research note, 24 Nov 2026. Purpose: choose realistic materials for the pins, bushings and lugs so the Phase 3 model can size real hardware (pin diameter, bushing, lug outer size) instead of treating the pins as 6061 aluminium.

## 1. What a pin joint in this mechanism has to do
- Carry 30-140 kN per joint at limit load (run_002 designs, full-scale A320 station, 1 m of span per mechanism). Pin O is always the most loaded.
- Rotate slowly through about 30 deg, thousands of times, outdoors (wet, de-icing fluid, temperature -55 to +70 deg C).
- Sit in 6061-T6 links. Any steel or titanium pin in an aluminium hole is a dissimilar-metal joint.
- Fit inside a wing that is 124 mm thick at 85 % chord: pin and lug size matter for the fit check.

A joint fails in one of five ways, all of which the model now checks or should check: pin shear, pin bending (often the critical one in a clevis), bearing on the lug or bushing, lug net tension / shear-out (set by the lug edge distance), and wear.

## 2. Candidate pin materials (minimum or typical values as stated)

| Material | Condition / spec | Ftu MPa (ksi) | Fty MPa (ksi) | Fsu MPa | E GPa | Density g/cm3 | For | Against |
|---|---|---|---|---|---|---|---|---|
| **15-5PH stainless** | H1025, AMS 5659 bar (min) | 1069 (155) | 1000 (145) | about 0.6 Ftu | 196 | 7.85 | Corrosion resistant without plating; better transverse toughness and larger-section properties than 17-4PH; common aerospace pin and fitting steel | Heavier than titanium; needs a bushing in aluminium |
| 17-4PH stainless | H1025, AMS 5604 / 5643 (min) | 1069 (155) | 1000 (145) | about 0.6 Ftu | 196 | 7.8 | Same strength as 15-5PH in H1025; widely available | Lower transverse toughness than 15-5PH; H900 is prone to stress-corrosion cracking, so use H1025 or higher |
| 4340 alloy steel | Quenched and tempered ~180 ksi, AMS 6414/6415 (typical) | 1210 (175-180) | 1150 | 730 | 200 | 7.85 | Strongest and cheapest; classic aircraft pin and bolt steel | Rusts: needs plating plus sealant; very high strength tempers risk hydrogen embrittlement |
| Ti-6Al-4V | Annealed, AMS 4928 (typical) | 950 | 880 | 550 | 114 | 4.43 | 44 % lighter than steel | Lower shear strength; poor wear and seizes in sliding contact unless coated (nitrided/oxidised); expensive |
| Nickel-aluminium bronze | C63000, AMS 4640 (min, bar < 25 mm) | 760 (110) | 469 (68) | - | 121 | 7.6 | **Bushing material**, used for landing-gear and wing-flap bushings; good galling resistance | Too weak for the pin itself |

Bearing allowables found: 17-4PH H1025 sheet pin-bearing yield 1670 MPa (242 ksi) at e/D = 1.5 and 1990 MPa (288 ksi) at e/D = 2.0; Ti-6Al-4V bearing yield 1480 MPa at e/D = 2. Pin bearing never governs: the aluminium lug or the bronze bushing always gives first.

## 3. The lug side: 6061-T6

| Property | Value | Note |
|---|---|---|
| Ftu / Fty | 310 / 276 MPa typical; 262 / 241 MPa minimum (extrusions) | The typical values are "not for design" in the Aluminum Association data; the model currently uses the typical 276 MPa |
| Fsu | 207 MPa typical | |
| Bearing ultimate / yield at e/D = 2.0 | 607 / 386 MPa | The model's bearing allowable (386 MPa) is this value |

Bearing on the aluminium lug is usually what sets the pin diameter for a given lug thickness, so the edge distance e/D the allowable is quoted at matters: below e/D = 1.5, lugs tend to fail by shear-out or hoop tension rather than bearing.

## 4. Corrosion between dissimilar metals
- Aluminium is anodic to steels, stainless steels and titanium, so the aluminium around a steel or bronze bushing corrodes. Pitting around bushing holes is a well-known source of cracks in aircraft structure.
- MIL-STD-889 (rev. D) now ranks metal pairs by galvanic current, not by potential difference. The old potential-based ranking can be misleading (for example titanium against stainless steel in aluminium).
- Standard practice: a bushing between pin and lug, installed wet with sealant or primer, and a protective finish. Cadmium plating of bushings is the traditional choice but has environmental drawbacks, and zinc-based alternatives are being studied.

## 5. Alternative to plain pins: rated self-lubricating spherical bearings
PTFE-lined spherical plain bearings (AS81820: self-aligning, self-lubricating, low-speed oscillation, -54 to +163 deg C) are used in flight-control and flap hinges. Two advantages for this project:
1. They accept small misalignment, which the wing's bending in flight will cause between neighbouring mechanisms.
2. They come with a catalogue load rating. CS 25.657 requires either an approved rating or a factor of 6.67 on the ultimate bearing strength of the softest bearing material. A rated bearing avoids the 6.67 factor.

Drawback: a spherical bearing has a larger outside diameter than a plain bushing, so the lug grows.

## 6. Recommendation for the model (default values)
| Item | Choice | Reason |
|---|---|---|
| Pin | 15-5PH H1025 (AMS 5659): Ftu 1069 MPa, Fty 1000 MPa, E 196 GPa, 7.85 g/cm3 | Stainless (no plating), good toughness, stress-corrosion-resistant condition, standard aerospace material |
| Bushing | Nickel-aluminium bronze C63000 (AMS 4640), 2 mm wall, installed wet | Flap and landing-gear bushing material, wear and galling resistant, isolates the pin from the aluminium |
| Lug | 6061-T6, e/D = 1.5 (edge distance = 1.5 x hole diameter), lug thickness = pin diameter | e/D >= 1.5 keeps bearing as the failure mode. Written as 2.0 on 24 Nov; the model now uses 1.5 (`p.lug.e_over_D` in `phase3/mw_params.m`), with shear-out and net-section checks on each lug |
| Joint | Double shear (clevis) | Halves the pin shear and reduces pin bending compared with single shear |

The pin diameter is the largest of: shear, bearing on the lug, and pin bending in the clevis. With these choices pin bending usually governs. For the small demonstrator, commercial hardened steel clevis pins (for example MS20392, alloy steel, rated by shear strength) are the practical equivalent.

## 7. What changed in the code (Phase 3)
`mw_params.m` now has a `p.pin` and `p.lug` section with the values above, and the fit check uses the sized lug radius and link widths (see `design-pipeline\phase3\README.md`, "Sized hardware in the fit check").

## Sources
- 15-5PH H1025 minimum properties, AMS 5659: Aircraft Materials, https://www.aircraftmaterials.com/data/alstst/ams5659.html ; Rolled Alloys data sheet, https://www.rolledalloys.com/wp-content/uploads/15-5_Data-Sheet-rolled-alloys.pdf ; 15-5PH vs 17-4PH toughness: Service Steel Aerospace, https://ssa-corp.com/en/15-5-ph-AMS-5659.php
- 17-4PH minimum properties: Aircraft Materials, https://aircraftmaterials.com/data/alstst/alstst/ams5643.html ; Ulbrich data sheet, https://ulbrich.com/uploads/data-sheets/Stainless-Steel-17-4PH-Wire-UNS-S17400-Wire.pdf ; bearing values and stress-corrosion guidance: Cleveland-Cliffs 17-4 PH product data, https://d1io3yog0oux5.cloudfront.net/_7ce3a04c09e74bf31ff5f89fc888db25/clevelandcliffs/db/1190/10503/file/CLF_ProductData_17-4-PHSS_052021.pdf
- 4340 quenched and tempered: MakeItFrom, https://www.makeitfrom.com/material-properties/Quenched-and-Tempered-4340-Ni-Cr-Mo-Steel ; AMS 6359 strength ranges: SAE, https://saemobilus-test.cld.sae.org/standards/ams6359g-steel-sheet-strip-plate-080cr-18ni-025mo-038-043c-sae-4340
- Ti-6Al-4V annealed: Aerospace Specification Metals data sheet, https://www.aerospacemetals.com/wp-content/uploads/2023/07/Titanium-Ti-6Al-4V-Grade-5-Annealed.pdf
- 6061-T6: ASM/Aerospace Specification Metals data sheet (copy), https://quickparts.com/wp-content/uploads/2024/05/Aluminum-6061.pdf ; minimum properties: Aluminum Association Table 11.1, https://www.aluminum.org/sites/default/files/2022-12/Table_11.1.pdf
- Nickel-aluminium bronze C63000 / AMS 4640: Aircraft Materials, https://aircraftmaterials.com/data/copper/ams4640.html ; uses incl. wing-flap bearings: Wieland Concast aerospace booklet, https://www.concast.com/files/aerospace_booklet.pdf
- Lug failure modes vs e/D: Air Force stress manual (Engineering Library), https://engineeringlibrary.org/reference/lug-analysis-air-force-stress-manual
- Galvanic compatibility: NATO STO-MP-AVT-373 paper 09 on MIL-STD-889, https://www.sto.nato.int/publications/STO%20Meeting%20Proceedings/STO-MP-AVT-373/MP-AVT-373-09.pdf ; corrosion around bushings: Materials Performance, https://materialsperformance.com/articles/material-selection-design/2017/06/a-new-approach-to-corrosion-resistant-aerospace-designs ; Cd plating of bushings: Rose and Legg, https://cdn.nimbu.io/s/5uyuc98/channelentries/d97bzii/files/Materials%20Performance_Predicting%20Corrosion%20in%20Military%20Aircraft_Feb%202014.pdf
- Spherical bearings AS81820: SAE, https://saemobilus.sae.org/content/AS81820D
- Hinge factor 6.67 (CS 25.657) and fitting factor 1.15 (CS 25.625): EASA CS-25, https://www.easa.europa.eu/en/document-library/easy-access-rules/online-publications/easy-access-rules-large-aeroplanes-cs-25?page=23 ; 14 CFR 25.625, https://www.law.cornell.edu/cfr/text/14/25.625

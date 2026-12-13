# Skin and outer-layer notes from the research folder (quick overview)

Date: 16 Nov 2026. Purpose: approximate values for the model only. A deeper review is planned separately.
Values marked "general" are typical handbook figures, not from these papers, and need confirming.

## What our design asks of the skin (Phase 2 baseline, 3.8 m chord, flexible 70-85 %)
| Flap angle | Upper skin length change | Lower skin length change |
|---|---|---|
| -2 deg | -0.8 % | +0.8 % |
| +15 deg | +6.3 % (36 mm) | -5.6 % (32 mm) |
| +30 deg | +12.3 % (71 mm) | -11.1 % (64 mm) |

Neutral skin lengths: upper 576 mm, lower 581 mm. Suction on the upper skin at the flap limit speed is of the order of 10 kPa.

## What the papers say
| Source | Skin concept | Useful numbers |
|---|---|---|
| Zhang, Kang, Li (bio-inspired trailing edge, IEEE/ASME) | Natural latex film stretched over a linkage | 0.35 mm thick, 16 % pre-strain so it stays smooth; skin carries tension only; skin force F = E*A*(stretch)/length applied to the links it attaches to |
| Contell Asins et al. 2021 (morphing leading edge) | Carbon-fibre laminate that only bends, with a sliding joint on the lower side | Their shape needed 7.7 % more contour length, which a composite or metal cannot stretch; bulge limit between stringers set to 1 mm; span-wise stringers carry the air load; fibres at +/-5 deg to the flight direction; material IM/8552 carbon |
| Castillo Acero et al. 2018 (Aernnova, SARISTU trailing edge) | Aluminium C-sections joined by flexible foam with a silicone cover; also printed PA12 lattice skins | Skin is soft in the stretch direction and stiff in local bending; PA12 becomes brittle with moisture |
| Miller et al. (NASA, FlexSys ACTE flap) | Compliant structure, seamless | Flight range -2 to +30 deg, designed for -9 to +40 deg; limited to +30 deg because flow is fully separated there; design speed = operating limit + 15 kt gust; safety factors on limit load: compliant structure 2.0, attachments 2.25, actuation 3.0; authors say 1.5 to 2.0 is about right |
| Kota, Martins 2018 (FlexFoil) | Same technology | -9 to +40 deg, up to 30 deg/s, over 11 500 lb of lift, fatigue tested to five aircraft lifetimes |
| Unlusoy MSc thesis (UAV wing) | Rigid glass-fibre skin, 4 woven layers | E = 22.1 GPa, tensile strength 369 MPa, compression strength 249 MPa, density 1772 kg/m3 |
| Ninian, Dakka 2017 (Sheffield) | Elastomer skin bonded over the wing | Chosen for simplicity, maintenance and safe failure; no stiffness values |
| Bombardier patent US 2015/0151830 | Flexible skin on moving ribs, or overlapping sliding sections | No values |

## Approximate values to use in the model
| Skin type | Young's modulus | Usable stretch | Note |
|---|---|---|---|
| Natural latex film | about 1-2 MPa (general) | very large | 0.35 mm, 16 % pre-strain (Zhang) |
| Silicone elastomer | about 1-5 MPa (general) | very large | SARISTU-style cover |
| Printed TPU | about 10-50 MPa (general, depends on grade and print) | large | Proposal's demonstrator skin |
| Printed PA12 | about 1.7 GPa (general) | a few % | Aernnova lattice skin |
| Glass-fibre laminate | 22 GPa (Unlusoy) | under about 1 % | cannot stretch 12 % |
| Aluminium | 69 GPa | under about 0.4 % | cannot stretch 12 % |

## Conclusions for the model
1. A stiff skin (composite or metal) cannot take our 12 % stretch. It needs a sliding joint or overlap, as in the leading-edge paper and the patent.
2. A soft skin (latex, silicone, TPU) can stretch 12 %, and its pull on the mechanism is small at full scale: about 1 kN per metre of span for 5 mm of 2 MPa elastomer, against roughly 10 kN/m of air load.
3. A soft skin cannot hold its shape against 10 kPa of suction over a 570 mm span. It needs internal support (stringers, ribs or a stiff backing), which is what every full-scale design here does.
4. Pre-strain matters: the lower skin shortens 11 %, so it goes slack unless pre-stretched by more than that (Zhang used 16 %).
5. The Phase 2 skin model (tension-only spring, k = E*t*span/length) is the same form as Zhang's. It needs one extra input: pre-strain.
6. The NASA ACTE flap used the same -2 to +30 deg range and supports treating +30 deg as separated flow.

# FANUC documentation

## Robot

- **FANUC CR-7iA/L** — 6-axis collaborative robot, 7 kg payload, 911 mm reach,
  ±0.01 mm repeatability, 55 kg (no controller).

## Sources

- FANUC America — *CR-7iA/L Collaborative Robot* product page and datasheet.
  <https://www.fanucamerica.com/products/robots/collaborative-robots>
- FANUC — *Collaborative Robot Function Operator's Manual* (B-83744EN).
- FANUC — *CR-7iA/E Mechanical Unit* manual (RCR-7iA(E)-02).
- FANUC — *R-30iB Plus Controller* product information.
- FANUC — *Robot Product Overview* (R-30 series).

> These manuals are copyrighted. They are **not** committed to this repository.
> Local copies live in `docs/references/private/fanuc/` (gitignored).

## Local reference copies (not committed)

| File | Notes |
| --- | --- |
| `cr-7ia-7l-datasheet.pdf` | CR-7iA/L datasheet: payload, reach, mass, speeds |
| `Collaborative_robot_function_operator_manual_B-83744EN_04_Robo_Challenge.pdf` | function/operator manual |
| `RCR-7iA(E)-02.pdf` | mechanical unit manual |
| `r-30ib-plus-controller-product-info.pdf` | controller information |
| `Robot-Product-Overview-Multi-page-R-30.pdf` | product overview |
| `CRX-Cobot-Series-Product-Brochure.pdf` | **different robot family (CRX)** — kept only for background, not used as a model source |

To restore them on a new machine, obtain the PDFs from FANUC and place them in
`docs/references/private/fanuc/`.

## Values used in this project

The model values are **not** approximations. They come from the datasheet plus
the CAD v3 mass/geometry export and are recorded in
[`../GUIDE.md`](../GUIDE.md) §3 and §11 and in
[`../robotics/robot-description.md`](../robotics/robot-description.md):

- joint limits `J1 ±170°, J2 -66..+100°, J3 -244..+139°, J4 ±190°, J5 ±120°,
  J6 ±360°`;
- joint speed `500 °/s = 8.72665 rad/s`;
- inertias are **CAD estimates** (solid aluminium), not measured values;
- joint effort limits `150/300/150/50/50/30 N·m` are project assumptions, not
  published FANUC data.

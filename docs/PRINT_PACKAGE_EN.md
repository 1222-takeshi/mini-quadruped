# Mini-Quadruped Holiday Print Package — English Summary

> **Warning — CAD v0 assumed dimensions.** The frame is CAD v0 and uses **ASSUMED MG90S dimensions (22.2 × 11.8 × 31.0 mm)**. These prints are intended for **assembly rehearsal and fit checking** only. Parts may need to be reprinted after CAD v1 uses measured dimensions.

> **Caution — Hole differences between CadQuery output and Fusion 360 exports.** In the current CadQuery ([`cad/make_parts.py`](../cad/make_parts.py)) STL/STEP output, the link pivot holes are absent, the deck holes have a 0.5 mm bottom, and the servo bracket pivot hole keeps a 2 mm front wall. Parts printed from the CadQuery output need these holes opened by drilling.
>
> The committed [Fusion 360 exports](../cad/fusion360/exports/) for `upper_link` and `lower_link` lack pivot holes in both STEP and STL. Drill the pivot holes after printing, just as with the CadQuery links. The servo bracket export is byte-identical to the canonical CadQuery STL, so its shaft hole is a blind hole with a 2.0 mm front wall remaining; drill or open the hole after printing, just as with the CadQuery output. The deck and spacer exports have through-holes. The current [Fusion 360 script](../cad/fusion360/MiniQuadruped/MiniQuadruped.py) cuts the link pivot holes, so re-exporting from it would include them. The script also cuts the servo bracket shaft hole through, so re-exporting the bracket from the script would produce a through-hole.

## Package overview

This package contains **19 printed pieces** for the mini-quadruped holiday print set. The parts are listed below with their nominal dimensions and quantities.

| Part | Dimensions (mm) | Quantity | Notes |
|---|---:|---:|---|
| Deck | 116.0 × 78.0 × 3.0 | 2 | — |
| Servo bracket | 29.6 × 35.4 × 19.2 | 4 | Print 2 normal + 2 mirrored |
| Upper link | 16.0 × 5.0 × 66.0 | 4 | — |
| Lower link | 14.0 × 14.0 × 82.0 | 4 | — |
| Spacer | 10.0 × 10.0 × 28.0 | 4 | — |
| Servo dummy | — | 1 | Fit-check gauge |

Total: **2 + 4 + 4 + 4 + 4 + 1 = 19 pieces**.

## Print order

1. Print the **servo dummy** first.
2. Print **one full leg set**.
3. Print the **remaining pieces**.

## Printer and settings

- **Printer:** FLASHFORGE Adventurer 3, build volume **150 × 150 × 150 mm**
- **Material:** PLA
- **Nozzle temperature:** **200–210 °C**
- **Layer height:** **0.2 mm**; use **0.12–0.15 mm** for the servo bracket
- **Shells:** **3**
- **Infill:**
  - Deck: **20%**
  - Links and bracket: **40%**
  - Spacer: **30%**
  - Servo dummy: **15%**

This summary covers the print package only; no additional specifications or acceptance criteria are included.
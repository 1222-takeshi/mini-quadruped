# Mini Quadruped Build Cost Estimate

Estimate prepared 2026-12-04 (issue: build cost breakdown). Yen, tax
included where a price is a recorded shop price. Figures marked
"estimate" are rough market references, not quotes; prices move, so
re-check before any purchase. Nothing in this document is a purchase
proposal - purchasing stays subject to approval.

## 1. Parts breakdown

| Item | Qty | Source | Unit price | Line total | Notes |
|---|---|---|---|---|---|
| MG90S servo (180 deg) | 10 (8 + 2 spares) | AliExpress cart, 10-pack | 2,271 / set | **2,271** | Recorded cart price 2026-11-07, free shipping. Not in the inventory ledger - this is the one real parts purchase for this robot. |
| Arduino Nano (clone) | 1 | Inventory ledger | 0 | **0** | 10 units in the ledger; ownership confirmed per the 2026-12-02 premise. (If bought new: about 800, estimate, AliExpress.) |
| PCA9685 16ch PWM board | 1 | Inventory ledger | 0 | **0** | 2 units in the ledger. The cart also holds 1 spare at 586 - with the ledger premise it can be dropped from the cart (saves 586). (New price reference: 586, recorded cart price.) |
| MPU-6050 module (optional, issue #7) | 1 | Inventory ledger | 0 | **0** | 5 units in the ledger. (If bought new: about 500, estimate.) |
| 2S Li-Ion (7.4 V) pack + UBEC | 1 set | On hand (fixed power design) | 0 | **0** | User-confirmed in-stock power set, 2026-11-07. (If bought new: about 3,000 + 1,000, estimates.) |
| Servo tester | 1 | AliExpress cart | 242 | **242** | Recorded cart price. Shared tool - also used by the arm project's bench checks; counted here in full so this robot's number is not understated. |
| Frame parts (printed) | 22 parts | See section 2 | - | **about 500** (home) | Decks x2, brackets x8, upper links x4, lower links x4, spacers x4. |
| M3 fasteners, jumper wires, small consumables | 1 lot | On hand / consumables | - | **500-1,000** (estimate) | Servo horns and servo screws ship with the servos. Partly likely on hand already; counted as consumables to be safe. |

Quadruped share of the shared AliExpress cart: MG90S 2,271 + PCA9685
586 + servo tester 242 = **3,099** of the about 19,027 cart total (the
rest - STS3215 set 14,234, bus adapter 320, ESP32 boards 1,408 -
belongs to the arm and lock projects). With the ledger premise the
PCA9685 spare can be dropped, making the quadruped's cart share
**2,857** (MG90S + tester).

## 2. Frame printing cost

Solid volume of the printed set is 195 cm3 (computed from the CAD
model). At realistic print density (55-65% effective) plus 15% for
brims, priming and a failed part or two, filament use is about
150-180 g.

- **Home printing (Adventurer 3): about 500 yen** of PLA at about
  3 yen/g (a 1 kg spool at about 3,000 yen). Electricity is a few yen
  per part and is ignored.
- **Outsourced printing: about 10,000-20,000 yen (estimate)** for the
  22 parts. Basis: cheap print services price small parts at a few
  hundred yen each with per-part minimums, so the minimums dominate;
  the flat decks alone would suit laser cutting instead (see the
  Fusion 360 README's outsourcing note). Outsourcing only makes sense
  if home printing is unavailable.

## 3. Two totals

### A. Using inventory (additional cash needed)

| Block | Yen |
|---|---|
| MG90S set (cart) | 2,271 |
| Servo tester (cart, shared tool) | 242 |
| Frame printing (home, material) | about 500 |
| Consumables | 500-1,000 |
| Everything else (Nano, PCA9685, MPU-6050, battery + UBEC) | 0 (inventory) |
| **Total additional cost** | **about 3,500-4,000** |

### B. Everything bought new

| Block | Yen |
|---|---|
| Scenario A items | 3,500-4,000 |
| Nano clone (estimate) | about 800 |
| PCA9685 (cart reference) | 586 |
| MPU-6050 (estimate) | about 500 |
| 2S Li-Ion + UBEC (estimates) | about 4,000 |
| **Total, home-printed frame** | **about 9,500-10,000** |
| Same, with the frame outsourced instead | about 19,000-29,000 (estimate) |

## 4. Reading notes

- The only purchase this robot is waiting on is the MG90S set inside
  the shared cart (2,271 of the about 19,027 cart). Everything else is
  already on hand under the inventory premise.
- Scenario B exists to value the finished machine, not as a shopping
  list; the fabrication policy is inventory first, printing at home,
  new purchases minimised.

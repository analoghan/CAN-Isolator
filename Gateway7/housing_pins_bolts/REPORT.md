# GW7_Housing: alignment pins and two extra bolts

Edited in Fusion (`UpdatedCANHubPCBBased`, component `GW7_Housing`), on top of v53. Coordinates are the component's, in mm.

| Feature | Dimensions | Positions (x, y) |
|---|---|---|
| Tray pins (new) | Ø2.6 × 1.4 tall | (52.34, 13.356) (52.34, −25.576) (95.07, 13.392) (95.07, −25.612) |
| Top sockets (already there, unchanged) | Ø3.0 × 2.4 deep | same |
| Pin clearance | 0.2 per side, 1.0 above the tip | |
| Mid bolts, tray | Ø4.1 × 6.0 deep (M3 insert hole, as corners) | (83.84, 13.58) (83.84, −25.80) |
| Mid bolts, top | Ø3.4 through, Ø5.8 counterbore to z 5.45 (as corners) | same |

Pin size and clearance come from GW6_Tray and the first Gateway housing. GW7's top kept the sockets, but its tray had no pins in any GW7 version checked (v44, v50, v52, v53).

## Checked
- Tray/top interference: 0 mm³. Pins, shanks, inserts and head + driver columns clear the top, the tray and the 52 modelled PCB, placeholder and DTM bodies.
- Meshes: watertight, one body each. Away from the new features, nothing moved (over 0.02 mm).
- v53 matches the STLs in `scripts/housing_src` and Downloads within 0.035 mm.
- Thinnest walls at the new bolts are 0.74 mm (pocket side) and 0.39 mm (counterbore), the same as at the corners.

## Not verified
- Nothing has been printed: pin fit, pin strength, thin walls and insert fit.
- Screw access beside a mated DTM plug. DTM contacts and solder tails aren't modelled.
- The `GW7_Housing` occurrence in Fusion is shifted (−0.30, +0.23, −0.04) from the PCB. That was already there. Checks used component coordinates, which match the STLs.

## Conflict with rev C1
`housing_c1.py` puts four M2 screws through these same four socket positions and adds the BOOT/RESET holes. Those changes exist only in the C1 STLs, not in Fusion. These files don't include them, and C1 screws and these pins can't both be used.

Printed revision: `../housing_backup_v53/`, and v53 in Fusion.

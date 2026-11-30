# Gateway7 hardware

**DTM4 CAN Gateway 7, rev C**: the CAN Isolator board, with six DTM 4-pin ports, an ESP32-C6, two CAN transceivers, switchable 120 Ω termination and a 3D-printed housing.

> [!IMPORTANT]
> Rev C has [known issues](#known-issues). It is the planned production design. It passes KiCad's checks, but **it hasn't been tested on real hardware yet**. Work through [First power-up](#first-power-up) before connecting it to a car.

<p align="center"><img src="../docs/images/gateway7-housing.png" width="640" alt="Gateway7 housing with six DTM ports"></p>

## Known issues

Open points on rev C, found in a design review. **Read them before ordering boards.**

| # | Issue | Suggested action |
|---|---|---|
| 1 | **CAN shorted to 12 V.** Analog Devices describes the MAX3051 as for designs that don't need ISO 11898's automotive fault protection. A CAN line shorted to battery could destroy it, and the PESD2CAN doesn't prevent that. | Check the datasheet limits. Consider a fault-protected 3.3 V transceiver (a different pinout means re-routing). |
| 2 | **12 V surge reaching USB.** D2 (B5819W, a 40 V type) blocks the 12 V supply from USB, but the 33 V TVS can let that supply rise above 40 V in a large surge. | Use a 60–100 V Schottky for D2. Until then, don't connect a computer while the car's electrical system is being cranked, jumped or charged. |
| 3 | **Negative spikes.** The TVS is after D1 (also 40 V), so D1 takes the full reverse voltage of a negative spike. | Use a higher-voltage D1, or add protection ahead of it. |
| 4 | **BOOT and RESET** can't be reached with the housing closed. | Flash before closing, or add access holes. |
| 5 | **Housing center.** Four blind 3 mm holes under the top have nothing to meet in the tray. | Use the four corner screws, or add matching holes to the tray. |
| 6 | **DTM pin numbers.** The footprint's internal pad names don't match the nets (the silkscreen labels do). | Meter the first board: see [Ports and buses](#ports-and-buses). |
| 7 | **The ports' 12 V rail** has no fuse on the board, and its current capacity is untested. | Fuse or current-limit the supply. |

Items 1–3 were judged partly from typical part ratings. Confirm them against the exact parts' datasheets.

## Overview

| | |
|---|---|
| Processor | ESP32-C6-MINI-1U-H4 (4 MB flash, 105 °C part) |
| CAN | 2 × MAX3051, PESD2CAN protection on each bus |
| Ports | 6 × DTM04 4-pin: Port 1 = CAN0, Ports 2–6 = CAN1 (one bus, wired in parallel) |
| Termination | 120 Ω nominal per bus (110 Ω + relay), switched by firmware 2.9 or newer, off by default |
| Logic supply | From the ports' 12 V: 500 mA fuse, reverse-blocking diode, 33 V TVS, LMR16006Y-Q1 buck to 3.3 V. USB can power the logic on its own |
| USB-C | Settings and firmware, on the end next to Port 6 |
| Board | 125 × 33.2 mm, 2 layers, 1.6 mm, **2 oz copper**; all assembled parts on the bottom |
| Housing | 159 × 46 × 35 mm including mounting ears and ports |

## Ports and buses

| Port | Connector | Default bus |
|---|---|---|
| 1 (far end from USB) | CAN0 | Bus A, chassis side |
| 2–6 | CAN1 | Bus B, standalone ECU |

If the five-port side should be the chassis side, use **Bus settings → Connectors → Swapped**, save and restart.

Every port has the same four contacts, marked on the top of the board: **CAN−** (CAN-L), **CAN+** (CAN-H), **12V** and **GND**.

- Go by these markings. The pad names inside the KiCad footprint ("+12v", "GND"…) are left over from an earlier design and don't match the nets.
- **Check the DTM cavity numbers with a meter on your first assembled board.** Other makers' devices may number them differently, and a swapped pair can put 12 V on CAN.
- The buses are separate networks, but all six ports **share 12 V and GND**. This is not galvanic isolation.
- The ports' 12 V rail has no fuse on this board: F1 protects only the logic. Feed it from a fused or current-limited supply. Its current capacity hasn't been tested.
- USB doesn't power the ports.

## Termination

Switch it under **Bus settings → 120 Ω termination**: one switch for Port 1, one for Ports 2–6. Turn it on only if the board is at a physical end of that bus. With several devices on ports 2–6, plan termination for the whole harness.

The terminators are open whenever the board is off, restarting or being flashed, and on firmware older than 2.9. The firmware sets them again each time it starts. It can't measure them.

## Build it

### 1. Order the board

Everything for JLCPCB is in [`fab/`](fab):

| File | Use |
|---|---|
| `DTM4CanGateway7_rC_JLC.zip` | Gerbers and drill files |
| `DTM4CanGateway7_rC_BOM_JLC.csv` | Parts list with LCSC numbers (45 parts; the DTM contacts aren't included) |
| `DTM4CanGateway7_rC_CPL_JLC.csv` | Placement |

Choose 2 layers, 1.6 mm, **2 oz outer copper** and assembly on the **bottom** side. Check the part rotations in the preview, especially U1–U5, K1/K2, the diodes and LED1, and check that every part is in stock.

The six sets of DTM contacts aren't in the parts list. You need 24 pins; the Open CAN Bus Hub uses TE 0460-202-20141.

### 2. Print the housing

| Part | File |
|---|---|
| Top with the six DTM ports | `GW7_Top.stl` |
| Tray with mounting ears | `GW7_Tray.stl` |

Print in a heat-resistant material such as ASA. Print a trial of one port first if your printer's fit is unproven: a DTM06-4S plug must latch. The printed ports don't hold the DTM seal, so the housing **isn't waterproof**. Keep it inside the cabin.

<p align="center"><img src="../docs/images/gateway7-exploded.png" width="640" alt="Exploded view: top, board, tray"></p>

### 3. Flash it before closing the housing

Connect USB-C and run `pio run -t upload` in [`CanIsolatorC6/`](../CanIsolatorC6). A blank board needs this once: the `.bin` files in `Firmware/` are only for later updates from the config tool.

If the computer doesn't see the board, hold BOOT, press and release RESET, then release BOOT. **Both buttons are inside the closed housing**, so do this first.

### 4. Assemble

1. Fit the 24 pins through the top using a DTM plug to align them, then solder them on the bottom of the board. Don't overheat the plug. Trim the tails: the tray leaves 4.4 mm below the board.
2. Put heat-set inserts in the tray's four 4.1 mm corner holes. The top's 3.4 mm holes suit M3 screws. Choose the screw length to suit your inserts.
3. Seat the board on the tray's ledge, parts facing down, with USB-C in its opening and the LED under the 3.2 mm window.
4. Fit the top. Mount it by the two 6.4 mm holes, 143 mm apart.

## First power-up

The [`Gateway7Test/`](../Gateway7Test) firmware automates much of this: `cd Gateway7Test && pio run -t upload && pio device monitor`. **Bench only:** it transmits by itself at power-up. Steps 1 and 3 still need a meter. It hasn't been run on a board yet, so treat its pass limits as provisional. Flash `CanIsolatorC6` again afterwards.

1. **Before power:** check there is no short between 12V and GND, 3.3 V and GND, or 12V and either CAN line. Check that all 12V contacts are connected together, and the same for GND.
2. **USB only:** the 3.3 V rail should read about 3.3 V. With the isolator firmware, connect the config tool: **Bus settings** should show *120 Ω termination*.
3. **12 V only,** from a supply limited to about 200 mA: check 3.3 V again.
4. **Termination:** with nothing on the ports, press `t` in Gateway7Test (or switch each terminator and watch the CAN signal on a scope). Port 1 and Ports 2–6 must be independent. With the board unpowered, neither should show a 120 Ω path.
5. **CAN:** join Port 1 to Port 2 (CAN+ to CAN+, CAN− to CAN−) and press `x` in Gateway7Test. Or, with the isolator firmware and at least one terminator on, use **Send test frames** and check they are received on the other bus with no errors climbing. Set the routes so frames can't loop.
6. **Settings:** save, power-cycle, and check that routes and termination come back.

## Status LED and buttons

The LED (GPIO8) shows through the window in the top; its colors are in the [user guide](../docs/USER-GUIDE.md). BOOT (hold 3 s while running = erase settings) and RESET need the housing open. With it closed, use **More…** in the config tool instead.

## Pin map

| Function | CAN0 (Port 1) | CAN1 (Ports 2–6) |
|---|---|---|
| TX / RX | GPIO17 / GPIO16 | GPIO19 / GPIO18 |
| RS (low = active) | GPIO0 | GPIO1 |
| Shutdown (low = active) | GPIO3 | GPIO2 |
| Termination (high = on) | GPIO20 | GPIO21 |

LED GPIO8, BOOT GPIO9, USB GPIO12/13. Wi-Fi and Bluetooth aren't used. The module has an antenna connector, but no antenna.

## Files

| File | What it is |
|---|---|
| `DTM4CanGateway7.kicad_pro` / `_sch` / `_pcb` | KiCad 10 project: **the design source** |
| `Gateway7.kicad_sym`, `Gateway.pretty/` | Symbols and footprints used |
| [`review/schematic_revC.pdf`](review/schematic_revC.pdf) | Schematic to read without KiCad |
| `3d/DTM4CanGateway7.step` | 3D model of the board (the ESP32 module has no 3D model) |
| `GW7_Top.stl`, `GW7_Tray.stl` | Housing |
| `fab/` | Manufacturing files |
| `scripts/` | Generators used to make rev C: see [below](#regenerating-the-board) |

<p align="center">
  <img src="../docs/images/gateway7-top.png" width="700" alt="Board, top: six groups of four DTM contacts"><br>
  <img src="../docs/images/gateway7-bottom.png" width="700" alt="Board, bottom: assembled parts. The ESP32 module, buttons and USB connector are missing from the 3D view">
</p>

## Regenerating the board

You don't need this for ordinary changes: edit in KiCad, then run `scripts/make_fab7.sh` to rebuild `fab/`.

The board can also be rebuilt from scratch. This needs KiCad 10 in `/Applications/KiCad` (macOS; or set `KICAD` to the app's `Contents` folder):

```sh
cd Gateway7/scripts
./run7.sh
```

- It **overwrites the board, including edits made in KiCad**. The old board is kept beside it as a dated `.bak`. Close the board in KiCad first.
- It uses the saved routing (`gw7.ses`) and gives the same footprints and copper as rev C (the Gerber files list apertures in a different order, so compare shapes, not bytes). It ends with a check and stops with an error on DRC errors, unconnected items or schematic mismatches.
- `FR=/folder ./run7.sh --reroute` autoroutes again. It needs Java and `freerouting-1.9.0.jar` from [Freerouting's releases](https://github.com/freerouting/freerouting/releases/tag/v1.9.0). **The result differs each time** and often needs fixing by hand. You need it if parts move or connections change, because the saved routing fits only this layout.
- `gen_sch7.py` **overwrites the schematic** and gives every symbol a new ID, so rebuild the board after it.

| File | What it is |
|---|---|
| `gen_sch7.py` → `gen_parts7.json` | Writes the schematic and the parts list the board generator reads |
| `x5_base.kicad_pcb` | Starting board with the DTM footprints |
| `gen_pcb7.py`, `pcb7_lib.py` | Placement and hand-routed connections |
| `gw7.ses` | Saved routing for rev C |
| `finish_pcb7.py` | Imports the routing, adds ground pours, stitching and labels |
| `make_fab7.sh`, `bom_cpl7.py` | Gerbers, drill files, parts list and placement |

If you change a part's value in KiCad, change it in `gen_sch7.py` and `gen_parts7.json` too, or the next rebuild puts the old value back.

## Credits

Built on the DTM footprint and layout of the [Open CAN Bus Hub](https://codeberg.org/Open_CAN_Bus/Open_CAN_Hub) by Logan Carter (MIT). See [NOTICE.md](NOTICE.md).

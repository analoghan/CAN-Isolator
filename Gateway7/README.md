# Gateway7 hardware

**DTM4 CAN Gateway 7, rev C1**: the CANisolator board, with six DTM 4-pin ports, an ESP32-C6, two CAN transceivers, switchable 120 Ω termination and a 3D-printed housing.

> [!IMPORTANT]
> Rev C1 is the build to order. A first batch of five has been built and flashed. One board passed bench tests (2026-12-06), running from USB with Port 1 cabled to Ports 2–6, and a board is now installed in a car, powered from 12 V through the ports, and working:
> - **Verified:** both CAN channels at 500 kbit/s with no bus errors, routing and filtering (drop, pass, ranges, rate limit, heartbeat, 29-bit IDs, both directions), the Bus A hardware filter, both termination relays, 12 V power through the ports, use in a car with transforms and generated frames, the status LED colors from 3.3 V, and Bluetooth monitoring with an external antenna (2026-12-19: paired and monitored from a laptop).
> - **Not yet tested:** other bit rates.
>
> Work through [First power-up](#first-power-up) on every new board before connecting it to a car. Rev C is deprecated.

<p align="center"><img src="../docs/images/gateway7-housing.png" width="640" alt="Gateway7 housing with six DTM ports: 1A with a white lip, 1B to 5B with black lips"></p>

## What changed from rev C (deprecated)

Rev C1 replaces rev C. Rev C's files remain only in the git history.

| Rev C issue | Rev C1 |
|---|---|
| CAN shorted to 12 V could destroy the MAX3051 | **TCAN3414DR**: ±58 V on the CAN pins (TI absolute maximum). Same pinout and control polarity, so the firmware is unchanged |
| A 12 V surge could reach USB through D2 (40 V) | D2 is a **60 V** PMEG6010ELR, above the TVS's 53 V clamp. Its low drop keeps the USB-powered supply above the regulator's 4 V minimum |
| D1 took the full negative spike | The TVS is now **bidirectional (SMBJ33CA) and ahead of D1**, right after the fuse. D1 is a **100 V** AEC-Q101 PMEG10010ELR-Q |
| BOOT and RESET out of reach | 2.6 mm pin holes in the tray, and both buttons are labelled on the board |
| Housing center unsupported | The four blind holes now take M2 inserts, with screw holes in the tray |
| DTM pin numbers unclear | Pad numbers are the real DTM cavities, printed beside every pin with the port number |
| JLC placement rotations | The placement file now uses JLC's bottom-side angles (180° − KiCad's angle, plus corrections) and comes with a pin-1 map. Always check JLC's preview |

## Known limits

- **The ports' 12 V rail has no fuse, by design:** it's fed from a PDM or fuse upstream. The board is marked **2.5 A maximum**, half of what its 12 V copper was calculated for (5 A in 2 mm of 2 oz copper, under 10 °C rise, not measured). Boards made before 2026-12-06 are marked 5 A: treat them as 2.5 A too.
- **CAN surge clamps (PESD2CAN) stand off 24 V.** A CAN line held above that, such as shorted to a 24 V jump start, overloads them.
- **Temperature:** the termination relays (CPC1017N) are rated to 85 °C, the lowest on the board found so far.
- **The status LED** runs from 3.3 V, below the 3.5 V that WS2812-type parts are often specified from. On the first board checked (2026-12-14, SK6812MINI-E) every color was correct, from full brightness down to the dim status levels. To check another board, run `CanIsolatorC6/led_test.py` (firmware 2.11.5+).

## Overview

| | |
|---|---|
| Processor | ESP32-C6-MINI-1U-H4 (4 MB flash, 105 °C part) |
| CAN | 2 × TCAN3414 (±58 V bus fault), PESD2CAN protection on each bus |
| Ports | 6 × DTM04 4-pin: Port 1 (label **1A**, white lip) = CAN0, Ports 2–6 (labels **1B–5B**, black lips) = CAN1 (one bus, wired in parallel) |
| Termination | 120 Ω nominal per bus (110 Ω + relay), switched by firmware 2.9 or newer, off by default |
| Logic supply | From the ports' 12 V: 500 mA fuse, bidirectional 33 V TVS, reverse-blocking diode, LMR16006Y-Q1 buck to 3.3 V. USB can power the logic on its own |
| USB-C | Settings and firmware, on the end next to Port 6 |
| Board | 125 × 33.2 mm, 2 layers, 1.6 mm, **2 oz copper**; all assembled parts on the bottom |
| Housing | 159 × 46 × 35 mm including mounting ears and ports |

## Ports and buses

| Port | Label | Lip | Connector | Default bus |
|---|---|---|---|---|
| 1 (far end from USB) | **1A** | White | CAN0 | Bus A, chassis side |
| 2–6 (Port 6 next to USB) | **1B**, **2B**, **3B**, **4B**, **5B** | Black | CAN1 | Bus B, standalone ECU |

Each port is laser-etched with its label on its front face. The housing is black, and the single port (1A) has a **white** top lip; the five (1B–5B) have black lips, like the rest of the housing. The white lip picks out the single port at a glance, even with plugs fitted and the labels out of sight. The number counts ports within a bus, the letter is the bus. 1B–5B are all the same bus, so it doesn't matter which of them a device uses.

The letters match the default connectors. If the five-port side should be the chassis side, use **Bus settings → Connectors → Swapped**, save and restart: the 1A port then carries Bus B and 1B–5B carry Bus A, so the etched letters no longer match the bus names in the config tool.

Every port has the same four contacts, marked on the top of the board with the DTM cavity number:

| DTM cavity | Signal |
|---|---|
| 1 | +12 V |
| 2 | GND |
| 3 | CAN+ (CAN-H) |
| 4 | CAN− (CAN-L) |

- This is **Haltech's** order. **Link and AEM swap 3 and 4. MoTeC differs between products** (the LTC has battery − on 1 and battery + on 4). Check each device's pinout before plugging it in: a wrong match can put 12 V on CAN.
- The cavity numbers come from Link's and Haltech's connector drawings and the latch position in the housing. Confirm them with a plug and a meter on the first board.
- The buses are separate networks, but all six ports **share 12 V and GND**. This is not galvanic isolation.
- The ports' 12 V rail has no fuse on this board: F1 protects only the logic. Feed it from a PDM channel or fuse of **2.5 A or less**.
- USB doesn't power the ports.

## Termination

Switch it under **Bus settings → 120 Ω termination**: one switch for Port 1 (1A), one for Ports 2–6 (1B–5B). Turn it on only if the board is at a physical end of that bus. With several devices on ports 2–6, plan termination for the whole harness.

The terminators are open whenever the board is off, restarting or being flashed, and on firmware older than 2.9. The firmware sets them again each time it starts. It can't measure them.

## Build it

### 1. Order the board

Everything for JLCPCB is in [`fab/`](fab):

| File | Use |
|---|---|
| `DTM4CanGateway7_rC1_JLC.zip` | Gerbers and drill files |
| `DTM4CanGateway7_rC1_BOM_JLC.csv` | Parts list with LCSC numbers (45 parts; the DTM contacts aren't included) |
| `DTM4CanGateway7_rC1_CPL_JLC.csv` | Placement |
| [`DTM4CanGateway7_rC1_pin1_map.svg`](fab/DTM4CanGateway7_rC1_pin1_map.svg) | Where pin 1 goes on every part, to compare with JLC's preview |

1. Upload the zip. Choose **2 layers, 1.6 mm, 2 oz outer copper**, and solder mask any color. Leave *Remove order number* to your preference.
2. Turn on **PCB Assembly**, side **Bottom**. The board is FR-4 with parts on one side, so Economic assembly may be offered. Let JLC's page decide: the ESP32 module can require Standard.
3. Upload the parts list and the placement file. All 27 part types were in stock at JLC on 2026-11-29 (15 are Extended parts, which carry a loading fee each). The lowest stocks were the 500 mA fuse (C845147), LMR16006Y (C544521), ESP32 module (C20627095) and PMEG6010ELR (C179432).
4. **In the placement preview, compare every part marked red with the pin-1 map.** Look hardest at **U1, U5, D5, D6** (the published JLC correction tables disagree on SOT-23), **J7** (USB-C: the opening must face the board edge), **K1, K2, U2 and LED1** (no confirmed correction). Turn any that are wrong in the preview.
5. Add the remark *"Please confirm part polarity with me before production"*, and answer their questions from the pin-1 map.

The six sets of DTM contacts aren't in the parts list. You need 24 pins; the Open CAN Bus Hub uses TE 0460-202-20141.

### 2. Print the housing

| Part | File |
|---|---|
| Top with the six DTM ports | `GW7_Top.stl` |
| Tray with mounting ears | `GW7_Tray.stl` |

Print in a heat-resistant material such as ASA. Print a trial of one port first if your printer's fit is unproven: a DTM06-4S plug must latch. The printed ports don't hold the DTM seal, so the housing **isn't waterproof**. Keep it inside the cabin.

**Port marking.** Print the housing in black, with the top lip of Port 1 (the port farthest from USB) in white. Then laser-etch the labels on the front face of each port: **1A** on Port 1, then **1B, 2B, 3B, 4B, 5B** towards USB. The [laser jig](laser_jig/README.md) holds two housings with the port faces up for this. The STL files are one colour and don't include the labels.

**Pinout on the bottom.** [`docs/images/engrave/gw7-pinout-engrave.svg`](../docs/images/engrave/gw7-pinout-engrave.svg) is the port pinout at real size (33.8 × 37.7 mm), seen looking into a port with the latch up. Etch it on the bottom of the tray, centred between the four M2 screw heads: there is 38 mm clear between them side to side. Don't scale it.

<p align="center"><img src="../docs/images/engrave/gw7-pinout-preview.png" width="260" alt="Pinout artwork: looking into a port with the latch up, cavity 4 CAN-L and 1 +12V on the top row, 3 CAN-H and 2 GND below"></p>

<p align="center"><img src="../docs/images/gateway7-exploded.png" width="640" alt="Exploded view: top with the labelled ports, board, tray"></p>

### 3. Flash it

Connect USB-C and run `pio run -t upload` in [`CanIsolatorC6/`](../CanIsolatorC6). A blank board needs this once: the `.bin` files in `Firmware/` are only for later updates from the config tool.

If the computer doesn't see the board, hold BOOT, press and release RESET, then release BOOT. With the housing closed, press them with a thin **non-metallic** pin through the two holes in the bottom of the tray: BOOT is the one nearer the middle, RESET nearer the edge.

### 4. Assemble

1. Fit the 24 pins through the top using a DTM plug to align them, then solder them on the bottom of the board. Don't overheat the plug. Trim the tails: the tray leaves 4.4 mm below the board.
2. Put M3 heat-set inserts in the tray's four 4.1 mm corner holes, and M2 ones (3.2 mm OD × 4 mm) in the four 3 mm holes under the top. The corners take M3 screws from above (length to suit your inserts), the center takes **M2 × 10** socket heads from below, recessed into the tray.
3. Seat the board on the tray's ledge, parts facing down, with USB-C in its opening and the LED under the 3.2 mm window.
4. Fit the top. Mount it by the two 6.4 mm holes, 143 mm apart.

## First power-up

1. **Before power:** check there is no short between 12V and GND, 3.3 V and GND, or 12V and either CAN line. Check that all 12V contacts are connected together, and the same for GND.
2. **USB only:** the 3.3 V rail should read about 3.3 V. With the isolator firmware, connect the config tool: **Bus settings** should show *120 Ω termination*.
3. **12 V only,** from a supply limited to about 200 mA: check 3.3 V again.
4. **Termination:** with nothing on the ports, switch each terminator and watch the CAN signal on a scope. Port 1 and Ports 2–6 must be independent. With the board unpowered, neither should show a 120 Ω path.
5. **CAN:** join Port 1 to Port 2 (CAN+ to CAN+, CAN− to CAN−). With at least one terminator on, use **Send test frames** and check they are received on the other bus with no errors climbing. Set the routes so frames can't loop.
6. **Settings:** save, power-cycle, and check that routes and termination come back.

## Status LED and buttons

The LED (GPIO8) shows through the window in the top; its colors are in the [user guide](../docs/USER-GUIDE.md). BOOT (hold 3 s while running = erase settings) and RESET are reached through the two pin holes in the bottom of the tray.

## Pin map

| Function | CAN0 (Port 1) | CAN1 (Ports 2–6) |
|---|---|---|
| TX / RX | GPIO17 / GPIO16 | GPIO19 / GPIO18 |
| Standby (low = active) | GPIO0 | GPIO1 |
| Shutdown (low = active) | GPIO3 | GPIO2 |
| Termination (high = on) | GPIO20 | GPIO21 |

LED GPIO8, BOOT GPIO9, USB GPIO12/13. Bluetooth is used for monitoring (firmware 2.11+); Wi-Fi isn't used. The module has no antenna of its own, only an **MHF III / W.FL** socket (about 1.7 mm square): fit a 2.4 GHz, 50 Ω antenna with an MHF III / W.FL plug. U.FL and MHF4 plugs don't fit.

## Files

| File | What it is |
|---|---|
| `DTM4CanGateway7.kicad_pro` / `_sch` / `_pcb` | KiCad 10 project: **the design source** |
| `Gateway7.kicad_sym`, `Gateway.pretty/` | Symbols and footprints used |
| [`review/schematic_revC1.pdf`](review/schematic_revC1.pdf) | Schematic to read without KiCad |
| `3d/DTM4CanGateway7.step` | 3D model of the board (the ESP32 module has no 3D model) |
| `GW7_Top.stl`, `GW7_Tray.stl` | Housing (one colour, no labels: see [Port marking](#2-print-the-housing)) |
| `laser_jig/` | Jig for etching the port labels on an xTool F1 Ultra |
| `fab/` | Manufacturing files |
| `scripts/` | Generators used to make rev C1: see [below](#regenerating-the-board) |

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
- It uses the saved routing (`gw7.ses`) and gives the same footprints and copper as rev C1 (the Gerber files list apertures in a different order, so compare shapes, not bytes). It ends with a check and stops with an error on DRC errors, unconnected items or schematic mismatches.
- `FR=/folder ./run7.sh --reroute` autoroutes again. It needs Java and `freerouting-1.9.0.jar` from [Freerouting's releases](https://github.com/freerouting/freerouting/releases/tag/v1.9.0). **The result differs each time** and often needs fixing by hand. You need it if parts move or connections change, because the saved routing fits only this layout (it also stores part positions, so moving a part in `gen_pcb7.py` alone has no effect).
- `gen_sch7.py` **overwrites the schematic** and gives every symbol a new ID, so rebuild the board after it.

| File | What it is |
|---|---|
| `gen_sch7.py` → `gen_parts7.json` | Writes the schematic and the parts list the board generator reads |
| `x5_base.kicad_pcb` | Starting board with the DTM footprints |
| `gen_pcb7.py`, `pcb7_lib.py` | Placement and hand-routed connections |
| `gw7.ses` | Saved routing for rev C1 |
| `finish_pcb7.py` | Imports the routing, adds ground pours, stitching and labels |
| `make_fab7.sh`, `bom_cpl7.py`, `pin1_map.py` | Gerbers, drill files, parts list, placement and pin-1 map |
| `housing_c1.py`, `housing_src/` | Makes the rev C1 housing from the rev C STL files (needs `trimesh` and `manifold3d`) |
| `pinout_engrave7.py` | Draws the pinout engraving and its preview in `docs/images/engrave/` (needs `fonttools`, `shapely`, `pillow` and Michroma Regular) |
| `render_housing7.py` | Draws the housing images in `docs/images/`: black housing, port lips and labels (needs `trimesh`, `pillow`, `networkx` and KiCad) |

If you change a part's value in KiCad, change it in `gen_sch7.py` and `gen_parts7.json` too, or the next rebuild puts the old value back.

## Credits

Built on the DTM footprint and layout of the [Open CAN Bus Hub](https://codeberg.org/Open_CAN_Bus/Open_CAN_Hub) by Logan Carter (MIT). See [NOTICE.md](NOTICE.md).

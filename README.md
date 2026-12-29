<p align="center">
  <img src="docs/images/logo.svg" width="96" alt="CANisolator logo">
</p>

<h1 align="center">CANisolator</h1>

<p align="center">
  <b>A two-bus CAN gateway for cars running a standalone ECU.</b><br>
  It decides, frame by frame, what crosses between the chassis bus and the ECU bus.<br>
  Set it up and watch it live from a web page over USB, with nothing to install.
</p>

<p align="center">
  <img alt="Firmware 2.11.0" src="https://img.shields.io/badge/firmware-2.11.0-a3263f">
  <img alt="ESP32-C6" src="https://img.shields.io/badge/hardware-Gateway7%20(ESP32--C6)-2f6fd6">
  <img alt="Chrome or Edge" src="https://img.shields.io/badge/config%20tool-Chrome%20%7C%20Edge-d9822b">
  <img alt="GPL-3.0" src="https://img.shields.io/badge/license-GPL--3.0-555">
</p>

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/banner-dark.svg">
    <img src="docs/images/banner-light.svg" width="760" alt="Bus A (standalone ECU) ⇄ Isolator ⇄ Bus B (chassis side)">
  </picture>
</p>

---

## Why

A standalone ECU dropped into a production car often shares a CAN bus with ABS, steering wheel, dash and body modules. Their traffic can overload the ECU's receive and transmit queues, and the car's modules may expect frames the ECU doesn't send.

The isolator splits the network in two:
- Only the IDs you whitelist reach the ECU, optionally rate-limited or rewritten on the way.
- The ECU's output goes back to the chassis side as before.
- The isolator can build frames the car expects (dash, cluster) from data it already sees.

## Features

| Feature | What it does |
|---|---|
| 🔀 **Routes** | First-match route table (up to 128 rows): pass or drop by ID or range, per direction, with rate limit, on-change + heartbeat, and a transform. Unrouted chassis → ECU (B → A) traffic is dropped by default (a whitelist). |
| 🛠 **Transforms** | Rewrite frames in flight: change the ID or length, set or clear bits, copy scaled or masked fields from this or another frame (e.g. merge steering-wheel buttons into the ABS frame, catching short presses), add rolling counters, or forward only if a condition holds. A "Try it" panel uses the firmware's own math. |
| ⏱ **Generated frames** | Up to 8 frames the isolator builds on a timer from cached source data (scale, offset, counters, checksums/CRC-8), e.g. dash frames the ECU can't produce. They stop automatically when their source goes stale. |
| #️⃣ **Checksums** | Sum, XOR, nibble and CRC-8 checksums (with presets such as SAE J1850 and AUTOSAR) for modules that reject frames without a valid one. |
| 📄 **DBC export** | Writes a `.dbc` of exactly what the isolator sends on a bus — merged bytes keep their signal names, rescaled copies their units — ready to import into the ECU software. |
| 🔌 **Switchable termination** | Turn the 120 Ω terminator of each bus on or off from the page. |
| 🛡 **Hardware filter** | The chassis side's (Bus B) CAN controller rejects frames nothing needs, so a flooded chassis bus costs no CPU. |
| 🔍 **Find signals** | ID sniffer, frame monitor with a bit analyzer, and **What changed?**, which finds the bit behind a button or switch by comparing a "background" capture with the action. |
| 📈 **Graph** | Plot DBC or hand-defined signals over time, live or from a recording, with a crosshair synced across charts. |
| ⏺ **Record & replay** | Record a drive and save it as a candump log or CSV. Replay it (or a SavvyCAN / Vector log) *into* the isolator to test settings at your desk, or onto a bus. |
| 🩺 **Health** | Per-bus load and peak, error counters, and an event history of bus trouble kept on the isolator, so you can read it after a drive. |
| 📶 **Bluetooth monitoring** | Watch status, the sniffer, the monitor and graphs without a cable (firmware 2.11+). Off until you turn it on over USB; a computer can only pair while you allow it over USB, with a one-time code. It can only watch: every change still needs USB. Gateway7 needs an external 2.4 GHz antenna with an MHF III / W.FL plug. |
| ✅ **Safe changes** | Send runs edits in RAM only. Save shows exactly what changes before writing to flash. Firmware updates from the page roll back by themselves if the new version doesn't start properly. |

## Screenshots

<table>
  <tr>
    <td width="50%"><img src="docs/images/screen-status.png" alt="Status tab: per-bus counts, bus load and isolator health"><br><sub><b>Status:</b> both buses at a glance, bus load, event history</sub></td>
    <td width="50%"><img src="docs/images/screen-routes.png" alt="Route table"><br><sub><b>Routes:</b> first match wins; pass, drop, rate-limit, transform</sub></td>
  </tr>
  <tr>
    <td><img src="docs/images/screen-analyzer.png" alt="Frame monitor and bit analyzer"><br><sub><b>Frame monitor + bit analyzer:</b> decode any bits, live</sub></td>
    <td><img src="docs/images/screen-graph.png" alt="Graph tab with two synced charts"><br><sub><b>Graph:</b> signals over time with a synced crosshair</sub></td>
  </tr>
  <tr>
    <td><img src="docs/images/screen-what-changed.png" alt="What changed? results"><br><sub><b>What changed?:</b> the button's bit, found in one try</sub></td>
    <td><img src="docs/images/screen-replay.png" alt="Record and replay tab"><br><sub><b>Record & replay:</b> bench-test with a recorded drive</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="docs/images/screen-settings.png" alt="Bus settings with the 120 ohm termination switches"><br><sub><b>Bus settings:</b> bit rates, which ports each bus uses, and switchable termination</sub></td>
  </tr>
</table>

## Quick start

**You need:**
- a [Gateway7](Gateway7) board (DTM4 CAN Gateway 7, rev C1)
- a USB-C data cable
- Chrome or Edge on a Mac, Windows or Linux computer

1. **Flash the firmware once** with [PlatformIO](https://platformio.org/). This also installs the partition table with the update slot and the settings area:
   ```sh
   cd CanIsolatorC6
   pio run -t upload
   ```
   It's easiest before closing the housing; BOOT and RESET are then behind two pin holes in the bottom. Later updates are done from the config tool (**More… → Update firmware…**, then pick `Firmware/CanIsolatorC6-<version>.bin`).
2. **Open the config tool:** double-click `ConfigTool/Open Config Tool.command` (Mac) or `ConfigTool/Open Config Tool.bat` (Windows), or open `ConfigTool/index.html` in Chrome or Edge.
3. **Connect:** click **Connect** and pick *USB JTAG/serial debug unit* (on Windows, *USB Serial Device (COM…)*).

   <img src="docs/images/screen-start.png" width="640" alt="Start screen of the config tool">

4. **Wire it in:**
   - Bus A (Port 1A, white lip) goes to the ECU and Bus B (Ports 1B–5B, black lips) to the chassis side, as the labels say. (Firmware before 2.12.0 used the opposite names; only the names changed, and saved settings keep working.)
   - Bus A needs the board's 120 Ω termination if the board is at the end of that bus (it usually is): turn it on under **Bus settings**.
   - The Status tab should show both buses *Active*.

> [!TIP]
> Press <kbd>?</kbd> on any tab for help about that tab. The complete help is also in **[docs/USER-GUIDE.md](docs/USER-GUIDE.md)**.

## Hardware

<p align="center"><img src="docs/images/gateway7-housing.png" width="600" alt="Gateway7: six DTM ports in a 3D-printed housing, labelled 1A and 1B to 5B"></p>

**[Gateway7](Gateway7)** is the board this project runs on: six DTM 4-pin ports (1A on the first bus, 1B–5B on the second), an ESP32-C6, switchable termination, 12 V or USB power, and a printable housing. The folder has the KiCad project, manufacturing files, housing models, and the [build and first power-up guide](Gateway7/README.md).

> [!NOTE]
> Gateway7 rev C1 is the production design. A first board passed bench tests on USB power (2026-12-06): both CAN channels, routing and filtering, the hardware filter and the switchable termination all work. A board is now installed in a car, powered from 12 V through the ports, and working, transforms and generated frames included. Bluetooth monitoring works on it with an external antenna (2026-12-19). See the [Gateway7 guide](Gateway7/README.md) for details.

## Using it: the essentials

<details>
<summary><b>How a frame is handled</b></summary>

For every frame received, the isolator decides in this order:

1. **Generated copy?** If the isolator builds a frame with this ID itself and it arrives on the *other* bus, it is dropped, so receivers never see two sources.
2. **First matching route:** the table is read top to bottom. The first row whose ID (or range), 11/29-bit type and direction match decides: drop, or pass (optionally rate-limited, on-change, or through a transform).
3. **Default:** unrouted B → A (chassis → ECU) is dropped (whitelist); unrouted A → B (ECU → chassis) passes.

Frames that can't be sent within the *TX max age* (50 ms) are discarded rather than sent late.
</details>

<details>
<summary><b>Let a new chassis-side ID through to the ECU</b></summary>

1. **ID sniffer** → Start, and find the ID on Bus B. It shows *Default: drop*.
2. Click **+ route**. On **Routes**, add a note, and a *Min ms* if the ECU doesn't need every frame.
3. **Send to board**, check the sniffer now says *Row n: pass*, then **Save to board**.
</details>

<details>
<summary><b>Find which bit a button sets</b></summary>

1. **ID sniffer → What changed?** → *Record background* with nothing touched (10 s).
2. **Start**, press the button a few times, **Stop**. Do two or three tries.
3. The bit that appears in every try is the one. Click **analyze** to open it in the bit analyzer, name it, and **Save signal**.
</details>

<details>
<summary><b>Merge steering-wheel buttons into another frame</b></summary>

1. **Transforms → + Merge bytes from another frame.**
2. Set the source to the wheel frame (Bus B, its ID) and pick which wheel byte goes into which byte, one copy step per byte. *If missing or stale: write 0* makes the buttons read “released” when the wheel goes quiet. Tick *catch short presses* for bytes where each bit is one button.
3. On **Routes**, pick the transform in the Transform column of the frame that should carry the buttons (e.g. the ABS frame), then **Send** and **Save**.

Settings from before firmware 2.7 used a separate Buttons tab; **Transforms → Convert to a transform** turns it into exactly this.
</details>

<details>
<summary><b>Build a frame the ECU used to send (or never could)</b></summary>

1. Load the ECU's DBC on the **DBC files** tab.
2. **Generated frames → + Add generated frame**: ID, bus, period, constant bytes.
3. **+ Field from a frame** → pick the source by DBC signal name. *Work it out from units…* sets the scaling. Pick the destination bits in the grid.
4. Check the preview, turn it **On**, **Send**. On Status, compare it with the ECU's own copy if there is one, then **Save**.
</details>

<details>
<summary><b>Make a module accept a frame with a checksum</b></summary>

1. Capture the module's frames in the **Frame monitor**. The bit analyzer's *Worth a look* spots the rolling counter, and the checksum is the byte that changes with everything else.
2. Add a **Checksum / CRC** step to a transform (or a checksum field to a generated frame) and try the presets (sum, two's complement, XOR, nibble sum, CRC-8 SAE J1850 / AUTOSAR) in **Try it** with captured frames until the result matches the real byte.
3. Keep the checksum after any counter, **Send**, check the module accepts the frame, then **Save**.
</details>

<details>
<summary><b>Set up the ECU to receive what the isolator sends</b></summary>

1. Load the DBC files for your chassis devices (wheel, ABS…) on the **DBC files** tab, so their signals have names.
2. **DBC files → Export a DBC of what the isolator sends → Bus A (to the ECU) → Download .dbc.**
3. Import it in the ECU software. Merged bytes (e.g. wheel buttons inside the ABS frame) appear under their own names at their new position, and rescaled copies keep their units.
</details>

<details>
<summary><b>Test settings at your desk with a recorded drive</b></summary>

1. In the car: **Record & replay** → record B RX (and A RX) → **Save as candump log**.
2. At the desk, with only the ECU or dash connected: load the log, set B RX to *Feed in as received on Bus B*, **Start replay**.
3. Watch the result in the **Frame monitor** (A TX) or the **Graph** tab, adjust, Send, and replay again.
</details>

<details>
<summary><b>Change settings safely</b></summary>

- **Send to board** runs edits in RAM only: a power cycle goes back to the saved settings.
- **Save to board** lists every difference from what's saved before writing to flash.

  <img src="docs/images/screen-review.png" width="560" alt="Review dialog listing the changes before they are applied">

- **More… → Board: go back to saved settings** undoes unsaved changes instantly.
- **No computer?** Press BOOT (through its pin hole in the bottom of the housing) and hold it for 3 s while running to erase the saved settings and restart on the defaults. Don't hold BOOT at power-up: that enters flashing mode.
- Back up with **More… → Export settings** (routes, transforms, generated frames and saved signals).
</details>

<details>
<summary><b>Read the status LED</b></summary>

| LED | Meaning |
|---|---|
| 🟢 Green | Frames received on both buses |
| 🔵 Blue | Frames received on one bus only |
| 🔴 Red | A bus went error-passive or bus-off in the last half second |
| ⚪ Solid white | Running, but no traffic on either bus (firmware 2.11.6+) |
| ⚫ Off | No power, or the LED is faulty |
| 🟣 Magenta | The CAN driver failed to start |
| ⚪ Flashing white | BOOT held 3 s: factory reset in progress |
</details>

More recipes, every tab explained, bit numbering (Motorola vs Intel), troubleshooting and a glossary: **[User guide](docs/USER-GUIDE.md)**.

> [!WARNING]
> The isolator sits between the ECU and the rest of the car. A wrong route, transform or generated frame can stop data that the ECU, dash or chassis systems rely on. Test with **Send to board** on the bench or with the car stationary before saving. Test and replayed frames sent onto a bus are real traffic.

## Performance

Measured on the bench with firmware 2.8.0 on an earlier ESP32-C6 board (not yet repeated on Gateway7):

| Measure | Result |
|---|---|
| Forwarding latency | 0.1–0.2 ms typical, ≤ 1.5 ms while the page is monitoring |
| CPU | ~7 % at 700 frames/s; unneeded chassis frames cost 0 % with the hardware filter |
| Replay timing | within 0.1 ms of the recording; 1,000 frames/s streamed with none late |
| Firmware update over USB | ~40 KB/s, about 10 s, automatic rollback |

## Repository layout

| Folder | What it is |
|---|---|
| [`Gateway7/`](Gateway7) | Hardware: KiCad project, manufacturing files, housing, and the [build guide](Gateway7/README.md). |
| [`CanIsolatorC6/`](CanIsolatorC6) | Firmware (PlatformIO, Arduino-ESP32 4.x). The USB protocol is documented at `handleCommand()`. |
| [`ConfigTool/`](ConfigTool) | The browser config tool: one self-contained `index.html` using Web Serial, plus Mac and Windows launchers. |
| [`Firmware/`](Firmware) | Prebuilt app images for **More… → Update firmware**. Every build copies its image here. |
| [`docs/`](docs) | [User guide](docs/USER-GUIDE.md) (generated from the in-page help), [roadmap](docs/ROADMAP.md) and images. |
| [`tools/`](tools) | `export-guide.js` regenerates the user guide from the page. |

### Building

```sh
cd CanIsolatorC6
pio run            # build; the image is copied to ../Firmware/CanIsolatorC6-<version>.bin
pio run -t upload  # flash over USB
../tests/run.sh    # test of the restart log, on the computer
```

### Updating the user guide

The in-page help in `ConfigTool/index.html` is the source. After editing it:

```sh
npm install playwright-core   # once; uses your installed Chrome
node tools/export-guide.js    # rewrites docs/USER-GUIDE.md
```

### Older hardware

Gateway7 is the only documented hardware. The firmware still runs on the earlier CANipulator board, which is deprecated. The Teensy 4.0 version is deprecated too, and preserved at the tag [`teensy-final`](../../tree/teensy-final). Gateway7 rev C is deprecated and replaced by rev C1.

## Roadmap

Features under consideration, and what is still untested in Bluetooth monitoring, are in [docs/ROADMAP.md](docs/ROADMAP.md).

## License

[GPL-3.0](LICENSE)

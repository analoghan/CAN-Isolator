# Roadmap

Ideas under consideration. Nothing here is scheduled yet.

## To evaluate

### Bluetooth LE monitoring: finish testing

Built in firmware 2.11 (monitoring only, off until turned on over USB): see [Monitoring over Bluetooth](USER-GUIDE.md). Tested on the CANipulator board with Chrome on macOS, 2026-11-30 and 2026-12-01.

- **Proven:** pairing with a one-time code (2.11.1), refusal of pairing while it isn't allowed, a wrong code replaced by a new one, reconnecting without a code, Forget all, and the hand-off between USB and Bluetooth. At about 78% bus load with a Bluetooth link: about 0.1 ms typical, 1.5 ms worst, no frame over 2 ms and none lost in 5.4 million over one hour, with no link drops (2.11.0, bench build: same code without pairing). 2.11.1 repeated the 20-second runs over USB and Bluetooth: 1.43 ms worst, none over 2 ms, none lost.
- **Still to test:**
  - pausing while pairing writes flash
  - the bus recovery added in 2.11.1 (stuck transmit, long bus-off, a controller that won't start): built, but not triggered on hardware
  - Gateway7, which needs an external antenna (the ESP32-C6-MINI-1U has none)
  - range, a full hour in a car, Windows and Android
- **Limits:** about 480 monitor frames/s, set by the round trip of about 60 ms per reply.
- **Cost:** 434 KB of firmware and about 95 KB of RAM. The CAN task runs at priority 24 while Bluetooth is on, above the Bluetooth controller.

### Reported CPU load

The CPU figure on Status is far too low: it only counts loop passes that handled frames. (The pause on "Send to board" was fixed in 2.11.2: about 2 ms with 19 routes and 3.5 ms with 128, down from 24 and 143 ms.)

## Other ideas

- **On-board "black box" capture.** Keep the last few seconds of traffic in RAM and save them to flash on bus-off, error passive, an error burst, or a wheel-button press. Download the capture later into Record & replay or Graph.
- **Settings profiles.** Two to four complete settings sets on the board (street / track / bench), switched from the page, a wheel button or a CAN signal.
- **GitHub Pages hosting.** Open the config tool from a link on any computer, with firmware images offered straight from the repo.

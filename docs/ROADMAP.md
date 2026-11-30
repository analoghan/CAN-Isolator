# Roadmap

Ideas under consideration. Nothing here is scheduled yet.

## To evaluate

### Bluetooth LE monitoring: finish testing

Built in firmware 2.11 (monitoring only, off until a PIN is set over USB): see [Monitoring over Bluetooth](USER-GUIDE.md). Tested on the CANipulator board with Chrome on macOS, 2026-11-30.

- **Proven:** pairing with a PIN, refusal of a wrong PIN, reconnecting without it, and the hand-off between USB and Bluetooth. At about 78% bus load with a Bluetooth link: about 0.1 ms typical, 1.5 ms worst, no frame over 2 ms in 1.8 million (two 10-minute runs), and no link drops in an hour.
- **Still to test:**
  - a full hour with no frame over 2 ms (the one-hour run was disturbed by its own measuring)
  - the lockout after five wrong PINs
  - pausing while pairing writes flash
  - Gateway7, which needs an external antenna (the ESP32-C6-MINI-1U has none)
  - range, a full hour in a car, Windows and Android
- **Limits:** about 480 monitor frames/s, set by the round trip of about 60 ms per reply.
- **Cost:** 434 KB of firmware and about 95 KB of RAM. The CAN task runs at priority 24 while Bluetooth is on, above the Bluetooth controller.

### Shorter forwarding pause on "Send to board"

Sending settings pauses forwarding for about 26 ms with 19 routes and 146 ms with 128, over USB. The reported CPU load is also far too low.

## Other ideas

- **On-board "black box" capture.** Keep the last few seconds of traffic in RAM and save them to flash on bus-off, error passive, an error burst, or a wheel-button press. Download the capture later into Record & replay or Graph.
- **Settings profiles.** Two to four complete settings sets on the board (street / track / bench), switched from the page, a wheel button or a CAN signal.
- **GitHub Pages hosting.** Open the config tool from a link on any computer, with firmware images offered straight from the repo.

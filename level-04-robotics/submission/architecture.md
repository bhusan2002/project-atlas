# Electrical and Communication Architecture

![Architecture](architecture.svg)

## Ownership and signal flow

1. The Raspberry Pi runs only the supervisory CLI/state machine. It sends high-level commands and waits for explicit feedback; it is not a safety controller.
2. The FANUC controller owns all six-axis arm interpolation. The preferred baseline uses Ethernet/IP registers plus UOP/PNS handshaking to start prevalidated TP programs. The alternative adapter uses KAREL/socket messaging but keeps TP motion on the FANUC.
3. The PLC owns the track servo/VFD, encoder, travel limits, homing and STO. The Pi requests `target_mm`; the PLC returns ready/moving/in-position/fault.
4. The Migatronic RCI4 Anybus adapter owns weld-process execution. The controller writes the documented 16-byte command image and reads the 19-byte feedback image.
5. Baseline coordination is sequential: robot at HOME + arc off -> track move -> track in position -> robot approach -> arc confirmed -> robot seam motion -> arc/process off -> retract/home -> track move.

## Representative circuit and compatibility

- 400/480 VAC feeds robot controller, track drive and welder through manufacturer-rated disconnects/breakers; 24 VDC SELV powers PLC I/O, interposing relays and sensors. Raspberry Pi uses an isolated industrial 24 VDC-to-5 VDC supply.
- Dual-channel E-stop, gate switch, robot E-stop loop, track-drive STO and welder inhibit are wired through a safety relay/safety PLC. Standard Ethernet or ordinary software bits must never substitute for this chain.
- An industrial managed switch connects Pi, PLC, FANUC and Anybus on a dedicated cell VLAN. Firewall allowlists limit Pi traffic to required ports; remote maintenance uses a controlled engineering interface.
- Use shielded industrial Ethernet, bonding/PE, segregated routing for signal and weld-power cables, isolated digital interfaces, and the FANUC-required torch/wrist insulation. Keep signal cables away from arc and return-current paths.
- Feedback is fail-safe at the coordinator: stale/invalid data, loss of Machine Ready, robot FAULT, track STO loss, fence opening, or Anybus error prevents the next transition and latches a manual-reset fault.

## Alternative architecture

Treat the track as a FANUC extended motion group and coordinate it with arm motion. This can improve continuous-path welding and reduce cycle time, but transfers track commissioning into the robot controller, requires compatible servo hardware/options and safety validation, and conflicts with the stated baseline ownership requirement. PLC-owned sequential motion is simpler, easier to validate, and isolates failures.

## Paper submission note

The SVG is the authoritative digital design. For an evaluator requiring original hand drawing, redraw its power, safety and Ethernet layers, label signal directions, sign/date the sheet, photograph it, and place the scan in this folder without claiming the digital diagram is handwritten.

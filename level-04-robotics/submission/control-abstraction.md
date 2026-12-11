# Unified Control Abstraction

## Public operations

| Operation | Inputs | Output/feedback | Preconditions and failure |
|---|---|---|---|
| `initialize()` | configuration | device readiness snapshot | Requires healthy E-stop/fence; any unavailable device -> latched fault. |
| `movej(pose, speed_pct)` | pose mm/deg/frame, 1-100% | accepted, busy, complete, final pose | Track stationary, arc off, robot ready. FANUC owns interpolation. |
| `movel(pose, speed_mm_s)` | pose mm/deg/frame, mm/s | accepted, busy, complete, final pose | Track stationary, robot ready; allowed during weld only inside controlled weld state. |
| `move_track(station_or_mm)` | A/B or millimetres | PLC ready/moving/in-position/encoder/fault | Robot HOME, arc off, STO healthy. PLC owns trajectory and limits. |
| `configure_weld(recipe)` | program, process, A, trim V, feeder | echoed program/process, ready/error | Machine Ready, values in map/program ranges. |
| `weld(recipe, seam_end)` | recipe and seam pose | Arc Detect, Process Active, actual A/V/gas/wire, error | Track stationary, robot ready/at approach, safety healthy. |
| `hold()/abort()/reset()` | reason or authorized reset | safe state / reset result | Abort asserts robot HOLD and welder Quick-Stop; reset is manual after root cause cleared. |

Pose frames are explicit (`WORLD`, `USERn`, `TOOLn`); no adapter silently changes units or frames. Track position is millimetres in the PLC machine frame. Recipe scaling occurs only in the Migatronic adapter.

## Adapter independence

Application logic calls `movej/movel` regardless of robot adapter:

- **UOP/PNS adapter:** write pose/speed into agreed PR/R registers, select a validated TP wrapper with PNS bits, pulse `PNSTROBE`, verify `SNACK/SNO`, check `CMDENBL`, pulse `PROD_START`, then monitor `PROGRUN/FAULT` and completion.
- **KAREL/socket adapter:** send a bounded structured request to a KAREL server; KAREL validates it, writes registers/calls the same TP motion wrappers, and replies accepted/complete/pose/fault.

Direct streaming of arbitrary joint servo setpoints from the Pi is intentionally unsupported. Safety bypass, forced I/O and simultaneous baseline track/arm motion are unsupported.

## State machine and fault policy

`OFFLINE -> READY -> TRACK_MOVING|ROBOT_MOVING|WELDING -> READY -> COMPLETE`.

Any timeout, inconsistent echo, fence/E-stop/STO loss, FANUC fault, missing arc confirmation, gas fault, wire-stick, Anybus error or communication loss enters `FAULT`: stop issuing motion, request robot HOLD, assert welder Quick-Stop, retain diagnostic trace, and require an authorized manual reset. Safety hardware remains authoritative even if the Pi fails.

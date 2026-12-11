# Pseudocode

## Command-to-device-to-feedback flow

```text
execute(command):
  validate schema, units, frame, ranges, state and role permissions
  verify fresh safety/device snapshot
  choose adapter by command.device
  adapter.translate(command) -> device message/tags/registers
  write command with correlation id
  wait bounded time for ACCEPTED; reject on mismatch/fault/timeout
  while BUSY:
    sample feedback and safety chain
    append timestamped trace
    if unsafe or device fault: safe_abort(); raise FAULT
  verify COMPLETE plus final pose/process/position tolerance
  return normalized result
```

## Complete baseline weld cycle

```text
initialize all devices; require fence closed, E-stop healthy, track STO healthy
require robot CMDENBL/SYSRDY, PLC ready, welder Machine Ready

assert robot HOME and arc off
move_track(STATION_A); wait encoder within 1 mm and IN_POSITION
movej(APPROACH, 35 percent); verify pose
configure_weld(P112, PULSE, 190 A, trim 0 V, feeder 1)
verify recipe echo, no error, Machine Ready
set Arc Start; wait Arc Detect AND Process Active
movel(SEAM_END, 90 mm/s) while checking arc/current/gas/error
clear Arc Start; wait Arc Detect=0 AND Process Active=0
movel(RETRACT, 150 mm/s)
movej(HOME, 45 percent)
move_track(STATION_B); verify in position
mark COMPLETE and persist trace

on any exception:
  request robot HOLD
  set Migatronic Quick-Stop
  PLC stop request (safety PLC/STO remains authoritative)
  latch FAULT; require manual inspection/reset
```

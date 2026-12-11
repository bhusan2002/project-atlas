# Capability Inventory and Evidence

## FANUC R-30iB Plus / ARC Mate

| Capability | Design use | Evidence and limitation |
|---|---|---|
| Joint, linear, circular and circle-arc TP motion | `movej()` maps to J motion; `movel()` maps to L motion | Basic Operator Manual B-83284EN/10, PDF p.48 / manual p.31 and PDF pp.188-189 / manual pp.172-173. Linear motion controls TCP along a straight path; J motion normally follows a non-linear path. |
| DI/DO, GI/GO, AI/AO | Command parameters, device status and recipe/position indices | B-83284EN/10, PDF pp.50-51 / manual pp.34-35. Ethernet/IP is listed as I/O rack 89 on PDF p.51. Actual option licenses, rack sizes and EDS mapping must be verified on the target controller. |
| UOP remote automation | PNS selection, start/hold/reset and ready/fault feedback | B-83284EN/10, PDF pp.77-81 / manual pp.61-65 and PDF pp.95-99 / manual pp.79-83. Motion start requires remote and operation-enable conditions; `CMDENBL`, `SYSRDY`, `PROGRUN`, `FAULT`, `PNSTROBE/SNACK`, and `PROD_START` form the handshake. |
| KAREL system program | Second adapter for structured messages and register/TP-program orchestration | B-83284EN/10, PDF p.710 / manual p.694: KAREL is created on a PC, loaded, and executed on the controller to build robot-system functions; it is not the normal TP motion language. KAREL and socket messaging are licensed/configuration-dependent. |
| Host communication | TCP/IP, socket messaging device, HTTP and FTP setup | B-83284EN/10, PDF p.678 / manual p.662 lists TCP/IP, Telnet, SM Socket Messaging, HTTP and FTP under Host Comm. This proves available mechanisms, not that every option is installed. |
| Extended/independent axes | Possible coordinated external-axis alternative | B-83284EN/10, PDF p.566 / manual p.550 documents extended-axis transformation modes. Baseline deliberately leaves the track under PLC ownership, as required, so robot and track motion are sequential. |
| Physical robot envelope | Six axes, payload and speed constraints | Mechanical Unit Manual B-83944EN/07, PDF p.33 / manual p.15 lists six controlled axes and ARC Mate 100iD wrist payload 12 kg. Exact robot variant, torch mass/CoG and payload schedule must be commissioned. |
| Welding-current isolation | Torch bracket must be electrically isolated from wrist; spatter must be removed | B-83944EN/07, PDF p.169 / manual p.151 requires insulating material, separate fastening, at least 5 mm separation, and periodic spatter removal to prevent welding-current damage. |

## Migatronic Sigma RCI4 Anybus map

The supplied `10010208 v1.04` document defines 16 input bytes to the RCI4 and 19 output bytes from it.

- Input byte 1: Quick-Stop bit 1, Arc Start bit 3, torch cleaning bit 4, gas purge bit 7 (p.1).
- Input bytes 4-5 encode voltage trim as `V*50+500`; bytes 6-7 encode current as `A*10`; bytes 11-12 select program; byte 13 selects one process bit; byte 15 selects one wire feeder (pp.2-3).
- Output byte 1 reports Arc Detect, Process Active, Touch Sense, Wire Stick and Gas Fault. Bytes 3-10 report voltage/current/gas/wire actuals; bytes 11-12 report error module/code (p.4).
- Output byte 19 bit 145 is Machine Ready (p.5).

The prototype encodes those offsets and scaling rules. Word byte order is an explicit **assumption** (little-endian in the mock) because the five-page mapping does not state endianness; verify the actual Anybus EDS/gateway assembly before energizing hardware.

## Supported vs. assumed

**Documented:** robot motion formats, general/specialized I/O, UOP remote start conditions, KAREL purpose, Host Comm options, Anybus fields/scaling/status, robot insulation requirement.

**Assumed for simulation:** Raspberry Pi Linux host, PLC Ethernet API/tag gateway, exact FANUC option licenses, Anybus byte order, IP addresses, track travel 0/2500 mm, recipe P112 availability, and actual robot model/tool payload. These are configuration items, not manufacturer claims.

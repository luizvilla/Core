---
status: proposed
date: 2026-12-14
---

# The SPOC bench's second node is a partner Spin stacked under the CUT

The SPOC bench has one Spin under test (the CUT). Some Core features need a second node: CAN, the sync slave, RS485 between two boards, the cross-board links (coverage gaps L0-COM-30/31, Core-staging#43). Core-staging#137 compared nine ways to add one. The research in Core-staging#164 listed what a second Spin can test, interface by interface (45 interfaces).

The bench has one MHO984 scope. The CUT and the MUX Spin each have one USB cable, and the CUT has one ST-Link.

**Decision (Luiz Villa, 2026-12-14).** Option 8 of Core-staging#137:
- A **partner Spin** (a new spare Spin) sits in the SPOC socket. The CUT sits on top of it, on stacking headers, the same pin on the same pin. This is the **stack**.
- Only GND and the signal pins join. VIN, VBAT, +3V3, PA13/PA14 (SWD) and NRST do not: each board has its own USB power and its own ST-Link.
- The CUT keeps its USB, its ST-Link and its probe points. It is flashed, read and restored as today.
- The partner runs **Core-Partner**, a trusted firmware the host drives over USB, as Core-MUX is. It boots with every header pin high-Z.
- Between pair tests, the partner's ST-Link holds it in reset-halt, so its pins stay high-Z.
- The two boards link through the **MUX loopback**: the host routes the two pins to two MUX channels joined by a loopback (TP1–TP3 or TP5–TP7). No hand-placed jumper, so pair tests run unattended (per PR or nightly).
- L0-CAL gets a partner row.
- The SPOC board, its joins, the injector, the probes and the scope stay as today. A second SPOC board is out of scope.

## Considered options

The images and tables are in the options document of Core-staging#137.

- **1–3: a second SPOC bench coupled to the first** (TP–TP wires, BNC coax, all BNCs on the scope). Rejected: they need a second SPOC board and remove the loopback joins.
- **4: every BNC divider at about 150 Ω and a coax patch panel.** Flexible, but changes every channel's calibration, and needs a cabling tag on each campaign.
- **5 and 6: two benches coupled at the TPs, with two injectors or one.** They need a second SPOC and moving four rows to the pair.
- **7: a second CUT stacked on top, with its own ST-Link and no USB.** Same coverage as option 8, but the board you can reach is not the CUT.
- **8: the CUT on top, the partner Spin under it** (chosen). The CUT does not change. The coverage is the same as option 7: about 33 of the 45 interfaces, with no current limit on the shared pins.
- **9: as option 8 with one USB cable and VIN joined.** Rejected: the CUT's ThingSet would move to the ST-Link's virtual COM port, which changes L0-CAL, L0-TRP, L0-LAT, the restore and the preflight. Back-feed through VIN would need a check.

## Consequences

- Every CUT pin that the MUX reaches is also a partner pin. A partner that drives a pin when it should not corrupts single-board tests, so the high-Z state is checked by the L0-CAL partner row.
- PA13/PA14 of the CUT are not on the header any more. The MUX cannot reach them (already a gap, IOM-30).
- The bench needs two ST-Links on one host, selected by serial number.
- A link through the MUX loopback is as fast as the loopback (edge time 21–48 ns). The 94 ns sync pulse is likely to pass, but this is not measured yet. CAN needs an open-drain TX and a pull-up on the route.
- Interfaces with no Core API (SPI, I2C, the other UARTs) and those that need three or more nets (encoder index, Hall, RS485 DE both ways) wait for later tickets.
- Follow-up tickets: the stack (Core-staging#168), Core-Partner (Core-staging#169), bench support (Core-staging#170), the first pair tests (Core-staging#171).

# Main board v2 (for JLCPCB assembly)

60x60 mm, 2 layers, every part on the top side, M3 holes on the same 50 mm pitch as v1 (the frame
does not change). Every part has an LCSC number, so JLCPCB can assemble the whole board.

`gen/parts.py` is the single source: parts, LCSC numbers, nets and placement. `gen/build.sh`
regenerates `main.kicad_sch` and `main.kicad_pcb` from it in the KiCad 10 Docker image, then runs
ERC and DRC (with the schematic parity check) and writes the JLCPCB BOM/CPL to `gen/out/jlcpcb/`.

```sh
pcb/gen/build.sh
```

The script rebuilds the PCB from nothing, so do not run it after routing in KiCad (it would
discard the tracks). Once routing starts, change the design in KiCad.

## What changed from v1
| | v1 | v2 |
|---|---|---|
| MCU | XIAO ESP32-S3 (module on headers) | ESP32-S3-WROOM-1-N16R8 (16 MB flash, 8 MB octal PSRAM), native USB-C |
| Motor driver | TC78H653FTG breakout | DRV8833PWPR (TC78H653FTG is out of stock at LCSC). Same IN/IN control |
| 5 V | L7805 (linear) | TPS563201 3 A buck |
| 3V3 | XIAO's regulator | AP2112K-3.3, fed from 5 V or USB through Schottky diodes |
| Battery | no protection | P-MOSFET reverse polarity protection, voltage on an ADC |
| Connectors | screw terminals, pin header | JST PH (SMD) and Qwiic (SH) |
| New | | LSM6DS3TR-C IMU, status and power LEDs, RESET and BOOT buttons |

Powered from USB alone, only the 3V3 side runs: **the motors and the LiDAR need the battery**
(USB can no longer spin the motors while flashing).

## GPIO
The pins v1 used stay on the same GPIOs, so the firmware runs unchanged (`rover_config.h`).

| GPIO | Use | | GPIO | Use (new) |
|---|---|---|---|---|
| 1, 2 | motor A IN1/IN2 (DRV8833 AIN1/AIN2) | | 10 | battery voltage (VBAT x 33/133) |
| 3, 4 | motor B IN1/IN2 (BIN1/BIN2) | | 11, 12 | I2C SDA/SCL (IMU at 0x6A, Qwiic) |
| 5, 6 | encoder A phase A/B | | 13 | IMU INT1 |
| 7, 8 | encoder B phase A/B | | 14 | DRV8833 nFAULT (low on a fault) |
| 9 | LiDAR M_CTR | | 21 | status LED (high = on) |
| 44 (RXD0) | LiDAR TX | | 19, 20 | USB D-/D+ |
| 0 | BOOT / start button | | | |

DRV8833 nSLEEP is pulled up to 3V3, as TC78H653 STBY was. Both drivers have the same IN/IN truth table
(L/L coast, H/H brake), so `LEFT_IS_A` and the `*_INVERT` flags should stay as they are. Check them
with `ROVER_CHECK_MODE=1` on the first board anyway.

## Connectors
| Ref | | Pins |
|---|---|---|
| J1 | battery, PH 2P | 1 BAT+, 2 GND (6xAA; at most 12 V, the limit of the AO3401A gate) |
| J3 / J4 | motor A (right edge) / B (left edge), PH 6P | 1 M+ (OUT1), 2 M- (OUT2), 3 3V3, 4 GND, 5 enc A, 6 enc B |
| J5 | YDLIDAR X2, PH 5P | 1 5V, 2 TX, 3 RX (not connected), 4 GND, 5 M_CTR (as v1) |
| J6 | Qwiic, SH 4P | 1 GND, 2 3V3, 3 SDA, 4 SCL |
| J2 | USB-C | flashing and console (USB Serial/JTAG) |

The motor cables need new connectors: v1 had them on screw terminals.

## Status and what's left
Step-by-step instructions for finishing the board in KiCad: [HANDOFF.md](HANDOFF.md) (Japanese).
- [x] Schematic: ERC leaves 4 warnings (GND on the IMU address pins and DRV8833 ISEN, connected on purpose)
- [x] Placement, outline, holes, GND pours on both layers: DRC has no errors besides the unrouted nets.
  It warns that U1 differs from the library, because the module's antenna keepout and courtyard are
  trimmed around the top M3 holes (`trim_module_keepout` in `build.py`).
- [ ] **Routing** (not done yet). Widen +5V, VBAT, VBAT_IN, BUCK_SW and the motor outputs (0.5 mm or more),
  keep the buck loop (C1/C2, U2, L1, C5/C6) short, and put GND vias around the DRV8833 pad.
- [ ] Check the LCSC numbers and stock in the JLCPCB parts library before ordering. Not yet confirmed:
  the basic passives in `parts.py` (`LCSC`), C78804 (inductor), C72043/C2286 (LEDs). Most ICs and connectors are extended parts;
  the LSM6DS3TR-C (LGA) needs standard PCBA.
- [ ] Check the parts' rotation in JLCPCB's placement preview (CPL rotations are KiCad's).
- [ ] Check that the JST PH/SH SMD connectors open toward the board edge (placed so their mounting tabs sit at the edge).
- [ ] Check the pin order of the motor cable against the MG12A06E encoder board.

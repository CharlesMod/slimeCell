# slimeCell

![slimeCell V2 PCB Top and Bottom](docs/slimeCell_pcb_v2.png)

**slimeCell** is a compact, coin-cell-sized (~29.5 mm diameter) wireless full-body tracking (FBT) node built around the **Nordic nRF52840** for the **SlimeVR nRF / SmolSlime** ecosystem. Designed as an ultra-low-profile puck with an onboard `LIR2032` / `CR2032` coin-cell holder, USB-C charging, and exposed bottom pogo-pin test pads for a 3D-printed programming dock.

---

## Hardware Overview (V2)

| Subsystem | Component | Notes |
| --- | --- | --- |
| **MCU & Radio** | `E73-2G4M08S1C` (Nordic nRF52840) | 2.4 GHz Enhanced ShockBurst (ESB) / BLE |
| **6-Axis IMU** | STMicroelectronics `LSM6DSV16XTR` | Connected via I²C with dual interrupts (`INT1`, `INT2`) |
| **Magnetometer** | Bosch `BMM150` | Added in V2 for yaw drift mitigation (`MINT`, `DRY`) |
| **Battery** | `CR2032` / `LIR2032` SMD coin-cell clip | Rechargeable `LIR2032` supported onboard |
| **Charger** | `TP4057-42-SOT26-R` | Configured for ~50 mA charge current (`R24 = 20 kΩ`) |
| **Voltage Regulator** | STMicroelectronics `LD56100DPU33R` | 3.3 V LDO |
| **USB & ESD** | 16-pin USB-C + `SMF05CT1G` | 5 V charging, USB data (`D+`/`D-`), TVS ESD protection |
| **Sensing** | Battery ADC + Dock Sense | `1 MΩ / 1 MΩ` battery divider (`ADC0`); `2 MΩ / 2 MΩ` 5 V dock sense (`DOCK`, V2) |
| **Controls & Status** | 2× tactile buttons + 2× 0805 LEDs | `RST` & `SW1` buttons; Red (`LED1`) & Green (`LED2`) indicators |
| **PCB** | 4-layer, ~29.5 mm × 29.5 mm | Bottom pads for `3V3`, `GND`, `SWDIO`, `SWDCLK`, `VBATIN`, `5V`, `SCL`, `SDA` |

### V1 → V2 Revision Changes
* Added **Bosch BMM150** 3-axis magnetometer (`U9`) for improved heading stability.
* Added **Dock Sensing** divider (`R17`/`R28`, 2 MΩ) on 5 V VBUS.
* Simplified power path (removed V1 `SS36` diode and `SI2301` MOSFET) and updated battery voltage sensing to a `1 MΩ / 1 MΩ` divider.

---

## Enclosure & Accessories

![slimeCell Exploded Enclosure Render](Enclosure/slimeCellEnclosurev1_exploded.png)

The `Enclosure/` directory includes printable `.stl` and `.3mf` files for:
* **Main Clamshell**: `slimeCellEnclosureTop.stl`, `slimeCellEnclosureBot.stl` / `.3mf`, and `ThiccExtension.stl`
* **Straps & Wristbands**: `slimeCellStrap.stl`, `slimeCellBottomStrap.stl`/`.3mf`, `slimeCellWristBand.stl`/`.3mf` (including TPU print profile), `Single Cinch.stl`, and `Double Cinch.stl`
* **Programming Dock**: `ProgrammingDock.stl` (aligns with bottom SWD/power test pads)

---

## Repository Structure

```text
slimeCell/
├── docs/
│   └── slimeCell_pcb_v2.png              # Rendered V2 PCB (top & bottom)
├── firmware-src/                         # Rebased SlimeVR-Tracker-nRF + slimecell_v2 board + VQF-SC fusion
│   ├── boards/charlesmod/slimecell_v2/   # Zephyr board definition matching V2 schematic
│   ├── vqf-c/src/                        # Enhanced VQF-SC sensor fusion (mag anomaly rejection + drift tracking)
│   └── tests/fusion_bench.c              # C physics benchmark comparing upstream VQF vs VQF-SC
├── PCB/
│   ├── V1/                               # Oct 2024 — Schematic, Gerbers, BOM, PnP, STEP
│   └── V2/                               # Nov 2024 — Schematic, Gerbers, BOM, PnP
├── Firmware/                             # Legacy Dec 2024 prebuilt binaries (.uf2 / .hex)
└── Enclosure/                            # 3D printable shells, straps, cinch clips, dock & renders
```

## Firmware & Sensor Fusion (VQF-SC)

The firmware in `firmware-src/` is rebased onto upstream **`SlimeVR/SlimeVR-Tracker-nRF`** with a dedicated **`slimecell_v2`** Zephyr board definition (`slimecell_v2/nrf52840/uf2` for USB UF2 flashing and `slimecell_v2/nrf52840` for SWD `.hex`) and an enhanced **`VQF-SC`** sensor fusion layer targeting indoor magnetic distortion and long-session yaw drift:

* **Gyro-Consistent Heading Innovation Gating:** Rejects sudden magnetometer-vs-gyro azimuth swings (> 8° or > 4°/s) even when magnetic field norm and dip appear normal (defeats "stealth" azimuth-only desk distortion), while slowly relaxing the gate at 0.05°/s during rejection so genuine slow gyro drift still re-converges in a clean room.
* **Hard Anomaly Rejection & Reference Protection:** Removes upstream VQF's 60 s fallback that pulls heading into a disturbed desk field, and prevents `magCandidate` from overwriting an established clean-room reference with a heading-inconsistent anomaly.
* **Smooth Continuous Trust Weighting:** Replaces brittle binary thresholding with a smooth rational rolloff across norm, dip, and heading residuals.
* **Thermal Z-Axis Drift Tracking:** Preserves learned vertical gyro bias during upright play (`biasVerticalForgettingFactor = 0.0001` vs. upstream `0.007056`) and feeds ultra-conservative vertical bias updates from verified-clean magnetometer periods.

### Benchmark: Upstream SOTA VQF vs. slimeCell VQF-SC (`firmware-src/tests/fusion_bench.c`)

| Scenario | Upstream VQF (RMS / Max) | slimeCell VQF-SC (RMS / Max) |
| --- | --- | --- |
| **A: Prolonged Desk Distortion (3 min)** | 28.10° / 35.05° | **0.55° / 0.85°** |
| **B: Stealth Azimuth-Only Desk (2 min)** | 23.80° / 32.01° | **0.39° / 1.27°** |
| **E: 10-Min Mixed + Thermal + 2× Desk** | 9.71° / 27.04° | **0.24° / 0.84°** |
| **F: 9D Upright + Thermal Z-Drift (10m)** | 0.54° / 2.21° | **0.38° / 0.59°** |

GitHub Actions (`.github/workflows/build-firmware.yml`) automatically runs the C fusion benchmark and builds `slimeCell_V2_Tracker.uf2` and `slimeCell_V2_Tracker_SWD.hex` on every push.

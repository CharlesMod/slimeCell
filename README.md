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
│   ├── ARCHITECTURE_V3.md                # V3 3-board system spec (SPI IMU, IR sync, RP2350A+SC031GS hub)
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

### 4-Way Head-to-Head Benchmark (Yaw RMS / Max, plus Max Tilt)

Compiled and run head-to-head against exact upstream `SlimeVR/SlimeVR-Tracker-nRF` VQF, `jitingcn/SlimeVR-Tracker-nRF` VQF (`VQF_BOUNDED_OSCILLATION_REST`, Dec 2026), and `jitingcn/SlimeVR-Tracker-nRF` ABC-EqF (`eqf.c`, Dec 2026):

| Scenario | Upstream VQF | `jitingcn` VQF | `jitingcn` ABC-EqF | **slimeCell VQF-SC v2** |
| --- | --- | --- | --- | --- |
| **A: Prolonged Desk (3m)** | 28.09° / 35.04° | 28.14° / 35.04° | 25.55° / 36.30° *(Tilt 3.84°)* | **1.01° / 1.16°** *(Tilt 0.06°)* |
| **B: Stealth Azimuth-Only Desk (2m)** | 23.81° / 32.01° | 23.93° / 32.03° | 24.78° / 33.99° | **1.01° / 2.06°** *(Tilt 0.07°)* |
| **C: Boot on Desk → Playspace (2m)** | 20.95° / 26.86° | 23.96° / 27.16° | 0.79° / 1.00° | **0.02° / 0.07°** |
| **D: 6D Standing Breathing Sway (10m)** | 0.07° / 0.14° | **0.04° / 0.11°** | 0.49° / 0.88° | **0.13° / 0.25°** |
| **E: 10m Mixed + Thermal + 2× Desk** | 9.77° / 27.16° | 10.40° / 29.24° | 8.67° / 33.56° *(Tilt 9.51°)* | **0.24° / 0.70°** *(Tilt 0.26°)* |
| **F: 9D Upright + Thermal Z-Drift (10m)** | 1.33° / 2.50° | 0.50° / 0.89° | **0.04° / 0.17°** | **0.11° / 0.40°** |
| **G: 3G Stomps + Desk Brush (2m)** | 20.56° / 32.40° | 21.71° / 34.30° | 17.51° / 35.85° *(Tilt 4.21°)* | **0.05° / 0.29°** *(Tilt 0.07°)* |
| **H: 30m Endurance + 3× Desk + Thermal** | 14.99° / 32.24° | 14.96° / 32.17° | 10.91° / 38.96° *(Tilt 8.16°)* | **0.52° / 1.31°** *(Tilt 0.22°)* |

GitHub Actions (`.github/workflows/build-firmware.yml`) automatically runs the C fusion benchmark and builds `slimeCell_V2_Tracker.uf2` and `slimeCell_V2_Tracker_SWD.hex` on every push.

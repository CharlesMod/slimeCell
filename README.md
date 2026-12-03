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
├── PCB/
│   ├── V1/                               # Oct 2024 — Schematic, Gerbers, BOM, PnP, STEP
│   └── V2/                               # Nov 2024 — Schematic, Gerbers, BOM, PnP
├── Firmware/
│   ├── adafruit_nrf52840_bootloader-0.9.2_s140_6.1.1.hex
│   ├── slimeCell.uf2
│   ├── slimeCell111524Firmware.uf2
│   └── slimeCellv3-12-3-24img.hex        # Latest firmware image (Dec 2024)
└── Enclosure/                            # 3D printable shells, straps, cinch clips, dock & renders
```

## Firmware

Prebuilt binaries for the nRF52840 are located in `Firmware/`:
1. Flash `adafruit_nrf52840_bootloader-0.9.2_s140_6.1.1.hex` via SWD (`SWDIO`, `SWDCLK`, `3V3`, `GND` pads on the bottom of the PCB, or using `ProgrammingDock.stl`).
2. Flash the latest application image (`slimeCellv3-12-3-24img.hex` via SWD/programmer, or `slimeCell111524Firmware.uf2` over USB UF2 bootloader).

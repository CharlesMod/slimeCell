# slimeCell V3 System Architecture

**slimeCell V3** is a three-piece, zero-drift, privacy-first full-body tracking (FBT) system designed to eliminate manual yaw resets and T-pose calibration while keeping hardware cost, weight, and power draw minimal.

```text
+-----------------------+       2.4 GHz ESB (200 Hz IMU)        +-----------------------------+
|  slimeCell V3 (x4-8)  | ------------------------------------> |        slimeCellHub         |
|  - nRF52840           | <---- ESB TDMA + IR_SYNC Beacon ----- |  - nRF52840 (ESB + USB-C)   |
|  - LSM6DSV16X (SPI)   |                                       |  - 1-wire FSIN shutter sync |
|  - LIR2032 + TP4057   | - - - 850 nm IR Pulse (1 ms, 2 Hz) -> |  - SC031GS 640x480 GS DVP   |
|  - 850nm IR LED       |                                       |  - RP2350A (PIO centroiding)|
+-----------------------+                                       +--------------+--------------+
           |                                                                   | Single USB-C
           | Slot onto linear USB-C bar after play                             | (IMU + 2D IR dots;
           v                                                                   |  NO video stream!)
+-----------------------+                                                      v
|    slimeCellDock      |                                       +-----------------------------+
|  - 4-8x Male USB-C    |                                       |   PC (SlimeVR Server +      |
|  - Parallel 5 V Bus   |                                       |   Yaw-Drift Anchor Daemon)  |
+-----------------------+                                       +-----------------------------+
```

---

## 1. `slimeCell` V3 Tracker Node (×4–8)

29.5 mm circular 4-layer coin-cell puck evolving directly from the validated V2 hardware (`PCB/V2`).

### Hardware Changes: V2 → V3
| Subsystem | V2 Baseline | V3 Upgrade | Rationale |
| --- | --- | --- | --- |
| **IMU Bus** | `LSM6DSV16XTR` on I²C (`400 kHz`) | **`LSM6DSV16XTR` on SPIM0 (`10–12 MHz`)** | Shorter MCU wake window per sample → longer `LIR2032` runtime |
| **Optical Sync Beacon** | None | **850 nm wide-angle IR LED** (`VSMB294008G`, 120° half-angle) + `SI2302` N-MOSFET + `47–100 µF` 0805 MLCC reservoir cap on `VBATIN` | Enables hardware-synced optical yaw anchor at **< 100 µA average**; cap prevents coin-cell voltage sag during 1 ms / 50 mA pulses |
| **Magnetometer** | `BMM150` on I²C | **Optional DNP** (keep footprint for standalone 9D fallback) | `slimeCellHub` IR anchor eliminates indoor magnetic distortion completely |
| **Power & Dock** | `LIR2032` + `TP4057` (50 mA) + `LD56100DPU33R` + `DOCK` sense | **Keep unchanged**; validate aged-cell (100-cycle) voltage drop under TX + IR pulse | Proven low-current 50 mA charging works cleanly on parallel 5 V USB-C bar |

### IR Pulse Power Budget (per tracker)
* **Peak pulse:** `50 mA` for `1.0 ms`
* **Sync cadence:** `2 Hz` (`0.2%` duty cycle) when `IR_SYNC` is enabled by `slimeCellHub`
* **Average current:** **`0.10 mA` (100 µA)** — `< 2%` of the tracker's ~5–6 mA active load (`0 µA` when hub IR sync is disabled)
* **Local decoupling:** `47–100 µF` MLCC charged through a `100 Ω` current-limiting resistor from `VBATIN` supplies the 1 ms `50 mA` pulse (`ΔV ≈ I·Δt/C = 0.5–1.0 V` isolated from `3V3` LDO) with zero rail droop on the `nRF52840` or `LSM6DSV16X`.

### Recommended V3 Pin Map (`E73-2G4M08S1C` / nRF52840)
* **SPIM0 (`LSM6DSV16XTR`):** `SCK = P0.20`, `MOSI = P0.17`, `MISO = P0.15`, `CS = P0.10`, `INT1 = P0.08`
* **IR LED Gate (`IR_DRV`):** `P0.22` (Timer/PPI-triggered deterministic 1 ms pulse synced to ESB beacon)
* **User UI:** `SW1 = P0.13` (active-low), `LED_R = P0.07`, `LED_G = P0.24`
* **Power & Dock:** `ADC_BAT = P0.28 (AIN4)` (`1 MΩ / 1 MΩ`), `DOCK = P0.04` (`2 MΩ / 2 MΩ` from 5 V VBUS, active-high), `CHG = P1.13`, `STBY = P0.02`

---

## 2. `slimeCellDock` (Linear USB-C Charging Bar)

Ultra-simple, high-reliability charging rail—zero pogo pins, zero cable clutter.

* **Mechanical:** Rigid linear PCB with 4–8 upward-facing **vertical male USB-C plugs** spaced to fit enclosed `slimeCell` pucks side-by-side.
* **Electrical:** Single USB-C female power input (`5.1 kΩ` CC pulldowns) feeding a parallel `5 V` bus across all vertical male USB-C VBUS/GND pins, plus a `500 mA` polyfuse + TVS diode.
* **Total Load:** Each tracker's `TP4057` is limited to `50 mA` → 8 trackers draw **≤ 400 mA total**, safe off any standard PC USB port or 5 V wall adapter.
* **Auto-Sleep UX:** Slotting a puck onto the dock asserts `DOCK = HIGH` (`P0.04`), putting the tracker cleanly into low-power charge/sleep mode automatically.

---

## 3. `slimeCellHub` (ESB Receiver + Privacy-First Optical IR Anchor)

A single sleek desk puck connected via **one USB-C cable** to the PC. Combines the `nRF52840` ESB wireless dongle with an on-device global-shutter IR blob tracker (`RP2350A` + `SC031GS`).

### Privacy-First, Zero-Framebuffer Design
* **850 nm Optical Bandpass Lens:** Blocks visible room light; only the trackers' 850 nm IR pulses appear bright on the monochrome sensor.
* **On-Hub Scanline Centroiding:** `RP2350A` PIO + DMA streams **1 scanline at a time** into a `2 × 640 B` ping-pong buffer (**1.28 KB total**). Core 1 performs single-pass run-length connected-component centroiding on the fly, outputting only sub-pixel `(u, v, intensity)` coordinates and lens-undistorted unit rays.
* **No Video Path:** Normal firmware never allocates a video framebuffer and never exposes a USB UVC webcam interface—the hub enumerates as a single SlimeVR receiver + telemetry device, making bedroom video capture **physically impossible**.

### Why `SC031GS` + `RP2350A` (and NOT `OV7251`)
* **`OV7251` is MIPI/LVDS-only** (no native parallel DVP bus for `RP2040`/`RP2350` PIO).
* **`SC031GS`** (SmartSens 640×480 monochrome BSI global shutter) supports **native 8-bit parallel DVP** + hardware `FSIN` external frame trigger, has strong 850 nm NIR quantum efficiency, and ships in low-cost 24-pin DVP FPC modules.
* **`RP2350A` (+$0.30 over `RP2040`):** Hardware FPU enables on-hub Brown-Conrady lens undistortion, internal buck regulator simplifies power, and 520 KB SRAM allows a full-frame factory alignment mode during manufacturing QC while keeping production firmware zero-framebuffer.

### `slimeCellHub` Interconnects
```text
USB-C (PC) <---> nRF52840 (E73-2G4M08S1C)
                    |-- GPIO FSIN_TRIG -----> SC031GS FSIN + RP2350A GPIO (hardware shutter sync)
                    |-- SPI (8 MHz) --------> RP2350A (receives compact centroid packets after VSYNC)
                    |
                 RP2350A
                    |-- PIO0 (8-bit DVP) <--- SC031GS (D0..D7, PCLK, HREF, VSYNC)
                    |-- PWM MCLK (24 MHz) --> SC031GS XCLK
                    |-- I2C0 (SCCB) --------> SC031GS config registers
```

---

## 4. TDMA ↔ `FSIN` Optical Synchronization Protocol

To guarantee **100% unambiguous tracker ID correspondence** (no left/right leg swaps, zero neural networks):

1. **Beacon (`t = 0 ms`, every 500 ms):** `nRF52840` on `slimeCellHub` broadcasts an ESB TDMA sync packet containing `ir_epoch` and `active_mask`.
2. **Time-Division Optical Slots (Option A: 1 slot per tracker, or Option B: 4-frame Binary ID Code):**
   * **4-Frame Binary ID Burst (Recommended — scales to 15 trackers in 4 frames / ~35 ms!):**
     * Frame 0 (all-on reference), Frame 1 (bit 0), Frame 2 (bit 1), Frame 3 (bit 2), Frame 4 (bit 3) — spaced `8 ms` apart (`125 Hz` burst, `1.0 ms` global shutter exposure per frame).
     * Each tracker with ID `k ∈ [1..15]` flashes its 850 nm IR LED for `1.0 ms` during Frame 0 and during Frame `b+1` whenever bit `b` of `k` is `1`.
     * Because all 5 frames occur within **35 ms**, a human limb moves < 2–3 pixels between frames, so nearest-neighbor association across the 5 frames decodes every visible tracker's exact ID `k` directly in O(N) time on `RP2350A`!
3. **Centroid Packet (Hub → PC, ~2 Hz):**
   ```c
   typedef struct __attribute__((packed)) {
       uint16_t epoch_ms;      // ESB sync timestamp
       uint8_t  tracker_id;    // Decoded 1..15 ID
       uint8_t  confidence;    // SNR / blob intensity score (0..255)
       int16_t  ray_x_q14;     // Lens-undistorted normalized image X (Q2.14)
       int16_t  ray_y_q14;     // Lens-undistorted normalized image Y (Q2.14)
   } slimecell_ir_obs_t;        // 8 bytes per visible tracker!
   ```

---

## 5. PC-Side Hybrid Sensor Fusion (IMU + IR Anchor)

* **On-Tracker (`VQF-SC v2`):** Runs at 200 Hz (`LSM6DSV16X`), owning all high-frequency pitch, roll, and yaw plus occlusion immunity and desk magnetic rejection.
* **On-PC (2 Hz Reprojection Yaw Anchor):**
  1. Takes SlimeVR's current kinematic skeleton (world positions `p_k(Δyaw)` of each tracker computed from HMD root + bone lengths + 200 Hz IMU orientations).
  2. Projects visible tracker positions onto the calibrated `slimeCellHub` camera plane and computes 2D reprojection residuals against the received `(ray_x, ray_y)` observations.
  3. Runs a damped Gauss-Newton update solving strictly for slow per-tracker yaw drift offsets `Δyaw_k` (blended smoothly at `τ ≈ 20–30 s`, gated on visibility and motion excitation).
  4. **Result:** Zero manual yaw resets, zero T-pose mounting wizard (auto-converges after 2–3 natural steps), full occlusion immunity, and complete immunity to indoor magnetic fields.

---

## 6. Estimated Production BOM (Qty 100–500 Small Batch)

| Unit | Key Components | Est. Assembled BOM (100–500 qty) |
| --- | --- | --- |
| **`slimeCell` V3 (each)** | `E73-2G4M08S1C`, `LSM6DSV16XTR`, `TP4057`, `LD56100`, `LIR2032` clip + cell, USB-C, 850 nm IR LED + FET + cap, 4L PCB/PCBA | ~\$13 – \$16 |
| **`slimeCellHub`** | `E73-2G4M08S1C`, `RP2350A` + 2 MB Flash + XTAL, `SC031GS` DVP FPC w/ 850 nm lens (\$5–\$7.50), LDOs, USB-C, 4L PCB/PCBA | ~\$13 – \$18 |
| **`slimeCellDock` (6-slot)** | 6× vertical male USB-C, 1× female USB-C, polyfuse, TVS, 2L PCB/PCBA | ~\$5 – \$7 |
| **Complete 6-Tracker Kit (Electronics)** | 6× `slimeCell` V3 + 1× `slimeCellHub` + 1× `slimeCellDock` | **~\$96 – \$121** |

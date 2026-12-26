# Single-Unit Build Guide & Circuit Diagrams (Non-CAM & CAM)

Build and bench-test **one standalone ESP32-S3 micro drone** — either the **standard (non-CAM) unit** or the **CAM unit (OV2640)** — using the exact same hardware geometry and CW/CCW motor layout as the 20-drone Jungle Swarm simulation.

![Single-Unit Circuit Diagrams for Non-CAM and CAM Variants](../images/single_unit_circuit_diagram.png)

---

## Files in `single_unit/`
| File | Description |
| --- | --- |
| `single_unit/README.md` | This build guide: BOM, pinouts, Mermaid + PNG circuit diagrams, Arduino IDE settings, bench-test sequence, and safety notes. |
| `single_unit/esp32_s3_std_single_unit/esp32_s3_std_single_unit.ino` | Standalone Arduino flight controller for **1 non-CAM unit** (`ESP32-S3-DevKitC-1 N16R8`): 4× 20 kHz LEDC PWM on GPIO 4/5/6/7, MPU6050 I2C (SDA=8, SCL=9) complementary filter + PD stabilizer, arm/disarm safety latch, and Serial single-motor bench test. |
| `single_unit/esp32_s3_cam_single_unit/esp32_s3_cam_single_unit.ino` | Standalone Arduino flight + starter vision controller for **1 CAM unit** (`ESP32-S3 N16R8 CAM + OV2640`): remapped motor PWMs (GPIO 1/2/41/42), separate MPU6050 I2C (SDA=38, SCL=39), QVGA RGB565 frame capture in Octal PSRAM, and JSON color-blob output over Serial. |

---

## Bill of Materials (1 Unit)
| Qty | Part | Notes |
| :---: | --- | --- |
| 1 | **ESP32-S3 N16R8 DevKitC-1** *(non-CAM)* **OR** **ESP32-S3 N16R8 CAM + OV2640** *(CAM)* | 16 MB Flash, 8 MB Octal PSRAM. Avoid GPIO 35/36/37 on both boards. |
| 4 | **720 (7×20 mm) coreless brushed motors** | 2× CW (`FL`, `RR`) + 2× CCW (`FR`, `RL`) with matching 55 mm props. |
| 4 | **BD135 NPN TO-126 transistors** | Low-side motor switches (rated **1.5 A max Ic** — see safety note below!). Front flat face pinout left-to-right: **1=E, 2=C, 3=B**. |
| 4 | **180 Ω resistors** (150–220 Ω acceptable) | Series base resistor between ESP32-S3 GPIO and BD135 Base (`B`). |
| 4 | **10 kΩ resistors** | Base pull-down to GND (prevents motors glitching on during reset/boot). |
| 4 | **1N5819 Schottky diodes** | Flyback diode across each motor (striped cathode toward `VBAT+`!). |
| 1 | **MPU6050 (GY-521)** | 6-axis IMU on I2C (`0x68`). |
| 1 | **1S LiPo battery (3.7 V nom / 4.2 V full, 300–500 mAh)** | Plus **1× 470 µF low-ESR capacitor** across `VBAT+` and `GND` to absorb startup/camera spikes. |

---

## Circuit Diagram — Variant A: Standard (Non-CAM) Unit
```mermaid
flowchart LR
  subgraph MCU["ESP32-S3-DevKitC-1 N16R8"]
    G4["GPIO 4 PWM (FL CW)"]
    G5["GPIO 5 PWM (FR CCW)"]
    G6["GPIO 6 PWM (RL CCW)"]
    G7["GPIO 7 PWM (RR CW)"]
    SDA["GPIO 8 SDA"]
    SCL["GPIO 9 SCL"]
  end
  MPU["MPU6050 (0x68)"]
  SDA <--> MPU
  SCL --> MPU

  subgraph DRV["x4 Identical Low-Side Driver Channels"]
    RB["180 Ω base resistor\n+ 10 kΩ pull-down to GND"]
    Q["BD135 NPN (TO-126)\n1=E→GND | 2=C→Motor(-) | 3=B"]
    M["720 Coreless Motor\n+ 1N5819 flyback diode"]
  end
  BAT["1S LiPo (3.7V)\n+ 470 µF cap\nCommon GND"]

  G4 & G5 & G6 & G7 --> RB --> Q --> M --> BAT
```

## Circuit Diagram — Variant B: CAM Unit (`OV2640`)
*(Provisional 51×28 mm Freenove-style ESP32-S3-CAM pinout — verify silkscreen labels against your exact board listing before soldering!)*
```mermaid
flowchart LR
  subgraph CAM_MCU["ESP32-S3 N16R8 CAM"]
    CBUS["GPIO 4–18\n(OV2640 reserved)"]
    PSRAM["GPIO 35–37\n(OPI PSRAM — DO NOT USE)"]
    M1["GPIO 1 PWM (FL CW)"]
    M2["GPIO 2 PWM (FR CCW)"]
    M3["GPIO 41 PWM (RL CCW)"]
    M4["GPIO 42 PWM (RR CW)"]
    ISDA["GPIO 38 SDA"]
    ISCL["GPIO 39 SCL"]
  end
  OV["OV2640 Camera\n(QVGA RGB565)"]
  MPU2["MPU6050 (0x68)"]
  DRV2["x4 BD135 + 180 Ω + 10 kΩ\n+ 1N5819 + 720 Motor"]
  BAT2["1S LiPo + 470 µF\nCommon GND"]

  CBUS <--> OV
  ISDA <--> MPU2
  ISCL --> MPU2
  M1 & M2 & M3 & M4 --> DRV2 --> BAT2
```

---

## Complete Wire-by-Wire Connections (Which Wire Goes Where)

> **BD135 TO-126 pinout** (hold the flat printed face toward you, legs pointing down):
> **`Pin 1 (left) = Emitter (E)`** | **`Pin 2 (middle) = Collector (C)`** | **`Pin 3 (right) = Base (B)`**.
>
> **1N5819 Schottky flyback diode polarity**: **silver stripe (cathode)** connects to **`VBAT+` / Motor `(+)`**; **plain end (anode)** connects to **`BD135 Pin 2 (Collector)` / Motor `(−)`**. Installing it backwards creates a direct short across the battery.

### 1. Standard (Non-CAM) Unit — `ESP32-S3-DevKitC-1 N16R8`

| Subsystem | From | Wire / Component | To | Notes |
| --- | --- | --- | --- | --- |
| **Power** | `1S LiPo (+)` | Red wire (≥24 AWG) | `470 µF cap (+)` + all 4 motor `(+)` pads | Keep motor power leads short |
| **Power** | `1S LiPo (−)` | Black wire (≥24 AWG) | `470 µF cap (−)` + `ESP32-S3 GND` | Star-ground hub |
| **MCU Logic** | `3.3 V` rail | Regulated 3.3 V *(e.g. LDO from 1S or 5 V boost)* | `ESP32-S3 3V3` *(or `5V` if boosted)* | **Do not connect raw 4.2 V LiPo to `3V3`!** |
| **MPU6050** | `GY-521 VCC` | Red wire | `ESP32-S3 3V3` | Works directly at 3.3 V |
| **MPU6050** | `GY-521 GND` | Black wire | `ESP32-S3 GND` | Common ground |
| **MPU6050** | `GY-521 SDA` | Signal wire | `ESP32-S3 GPIO 8` | I2C data (`400 kHz`) |
| **MPU6050** | `GY-521 SCL` | Signal wire | `ESP32-S3 GPIO 9` | I2C clock (`400 kHz`) |
| **MPU6050** | `XDA, XCL, AD0, INT` | — | *(leave unconnected)* | Internal pull-down sets addr `0x68` |
| **FL Motor (CW)** | `ESP32-S3 GPIO 4` | `180 Ω` resistor | `BD135 #1 Pin 3 (Base)` | + `10 kΩ` from Base to `GND` |
| **FL Motor (CW)** | `BD135 #1 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **FL Motor (CW)** | `BD135 #1 Pin 2 (C)` | Short wire | `FL Motor (−)` + `1N5819 #1 anode` | Switched ground |
| **FL Motor (CW)** | `FL Motor (+)` | Red wire (check spin) | `VBAT+` + `1N5819 #1 cathode (stripe)` | Common positive rail |
| **FR Motor (CCW)** | `ESP32-S3 GPIO 5` | `180 Ω` resistor | `BD135 #2 Pin 3 (Base)` | + `10 kΩ` from Base to `GND` |
| **FR Motor (CCW)** | `BD135 #2 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **FR Motor (CCW)** | `BD135 #2 Pin 2 (C)` | Short wire | `FR Motor (−)` + `1N5819 #2 anode` | Switched ground |
| **FR Motor (CCW)** | `FR Motor (+)` | White wire (check spin) | `VBAT+` + `1N5819 #2 cathode (stripe)` | Common positive rail |
| **RL Motor (CCW)** | `ESP32-S3 GPIO 6` | `180 Ω` resistor | `BD135 #3 Pin 3 (Base)` | + `10 kΩ` from Base to `GND` |
| **RL Motor (CCW)** | `BD135 #3 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **RL Motor (CCW)** | `BD135 #3 Pin 2 (C)` | Short wire | `RL Motor (−)` + `1N5819 #3 anode` | Switched ground |
| **RL Motor (CCW)** | `RL Motor (+)` | White wire (check spin) | `VBAT+` + `1N5819 #3 cathode (stripe)` | Common positive rail |
| **RR Motor (CW)** | `ESP32-S3 GPIO 7` | `180 Ω` resistor | `BD135 #4 Pin 3 (Base)` | + `10 kΩ` from Base to `GND` |
| **RR Motor (CW)** | `BD135 #4 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **RR Motor (CW)** | `BD135 #4 Pin 2 (C)` | Short wire | `RR Motor (−)` + `1N5819 #4 anode` | Switched ground |
| **RR Motor (CW)** | `RR Motor (+)` | Red wire (check spin) | `VBAT+` + `1N5819 #4 cathode (stripe)` | Common positive rail |

*Coreless 720 motor leads typically use **Red (+)/Blue (−)** for CW and **White (+)/Black (−)** for CCW. Always confirm actual rotation with props off via `m 0 20` .. `m 3 20`.*

---

### 2. CAM Unit (`OV2640`) — `ESP32-S3 N16R8 CAM` *(provisional 51×28 mm pinout)*

Verify silkscreen labels against your exact CAM board before soldering. Because the onboard OV2640 occupies `GPIO 4–18`, **all motor PWMs and the MPU6050 move to free pins**.

| Subsystem | From | Wire / Component | To | Notes |
| --- | --- | --- | --- | --- |
| **Power** | `1S LiPo (+)` | Red wire (≥24 AWG) | `470 µF cap (+)` + all 4 motor `(+)` pads | Bulk cap helps avoid camera brownouts |
| **Power** | `1S LiPo (−)` | Black wire (≥24 AWG) | `470 µF cap (−)` + `CAM board GND` | Star-ground hub |
| **MCU Logic** | `3.3 V` rail | Regulated 3.3 V *(or 5 V boost)* | `CAM board 3V3` *(or `5V` if boosted)* | Never wire raw 4.2 V to `3V3` |
| **MPU6050** | `GY-521 VCC` | Red wire | `CAM board 3V3` | Separate from camera SCCB bus |
| **MPU6050** | `GY-521 GND` | Black wire | `CAM board GND` | Common ground |
| **MPU6050** | `GY-521 SDA` | Signal wire | `CAM board GPIO 38` | Remapped I2C data |
| **MPU6050** | `GY-521 SCL` | Signal wire | `CAM board GPIO 39` | Remapped I2C clock |
| **FL Motor (CW)** | `CAM board GPIO 1` | `180 Ω` resistor | `BD135 #1 Pin 3 (Base)` | + `10 kΩ` Base → `GND` |
| **FL Motor (CW)** | `BD135 #1 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **FL Motor (CW)** | `BD135 #1 Pin 2 (C)` | Short wire | `FL Motor (−)` + `1N5819 #1 anode` | Motor `(+)` + diode stripe → `VBAT+` |
| **FR Motor (CCW)** | `CAM board GPIO 2` | `180 Ω` resistor | `BD135 #2 Pin 3 (Base)` | + `10 kΩ` Base → `GND` |
| **FR Motor (CCW)** | `BD135 #2 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **FR Motor (CCW)** | `BD135 #2 Pin 2 (C)` | Short wire | `FR Motor (−)` + `1N5819 #2 anode` | Motor `(+)` + diode stripe → `VBAT+` |
| **RL Motor (CCW)** | `CAM board GPIO 41` | `180 Ω` resistor | `BD135 #3 Pin 3 (Base)` | + `10 kΩ` Base → `GND` |
| **RL Motor (CCW)** | `BD135 #3 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **RL Motor (CCW)** | `BD135 #3 Pin 2 (C)` | Short wire | `RL Motor (−)` + `1N5819 #3 anode` | Motor `(+)` + diode stripe → `VBAT+` |
| **RR Motor (CW)** | `CAM board GPIO 42` | `180 Ω` resistor | `BD135 #4 Pin 3 (Base)` | + `10 kΩ` Base → `GND` |
| **RR Motor (CW)** | `BD135 #4 Pin 1 (E)` | Short wire | `GND` (star ground) | Low-side return |
| **RR Motor (CW)** | `BD135 #4 Pin 2 (C)` | Short wire | `RR Motor (−)` + `1N5819 #4 anode` | Motor `(+)` + diode stripe → `VBAT+` |

#### Reserved / Do-Not-Connect Pins (CAM Unit)
| OV2640 Camera Signal | GPIO (Internal / Reserved) |
| --- | --- |
| `SIOD` / `SIOC` (SCCB) | `GPIO 4` / `GPIO 5` |
| `VSYNC` / `HREF` / `PCLK` / `XCLK` | `GPIO 6` / `GPIO 7` / `GPIO 13` / `GPIO 15` |
| `D0–D7` (`Y2–Y9`) | `GPIO 11, 9, 8, 10, 12, 18, 17, 16` |
| **OPI PSRAM (BOTH variants)** | **`GPIO 35, 36, 37`** — never connect! |
| **Native USB / Strapping** | `GPIO 19, 20` (USB) · `GPIO 0, 3, 45, 46` (boot strapping) |

### Quick Pre-Power Checks (Before Plugging in the 1S LiPo)
1. Resistance between `VBAT+` and `GND` is **not** a short (check all four `1N5819` stripes face `VBAT+`).
2. `470 µF` capacitor stripe (`−`) is on `GND`.
3. `ESP32-S3 GND`, `MPU6050 GND`, all four `BD135 Pin 1 (E)`, and `1S LiPo (−)` share continuity.
4. No wires attached to `GPIO 35, 36, 37` (or `GPIO 4–18` on the CAM unit).
5. `MPU6050 VCC` is on `3V3` (not raw `VBAT+`).

---

## Pin Mapping Comparison
| Signal | Standard (Non-CAM) Unit | CAM Unit (`OV2640`, provisional) |
| --- | --- | --- |
| FL Motor PWM (`CW`) | `GPIO 4` | `GPIO 1` |
| FR Motor PWM (`CCW`) | `GPIO 5` | `GPIO 2` |
| RL Motor PWM (`CCW`) | `GPIO 6` | `GPIO 41` |
| RR Motor PWM (`CW`) | `GPIO 7` | `GPIO 42` |
| MPU6050 `SDA` / `SCL` | `GPIO 8` / `GPIO 9` | `GPIO 38` / `GPIO 39` |
| OV2640 Camera Bus | *(none)* | `GPIO 4–18` |
| Reserved (Never Use) | `GPIO 35, 36, 37` (OPI PSRAM) | `GPIO 35, 36, 37` (OPI PSRAM) |

---

## Important Hardware & Software Caveats
- **BD135 current/thermal margin**: A bare BD135 is rated **1.5 A max collector current** (continuous). Coreless 720 motors can draw **1.5–2.5 A** briefly during startup or stall. Both sketches cap `MAX_DUTY_PCT = 65` — measure real motor current and transistor temperature with props off before raising duty cycle or flying freely.
- **Vision sketch scope**: The `esp32_s3_cam_single_unit.ino` vision loop is a lightweight **starter RGB565 color-signature blob detector** matching the simulation's target colors. Real-world wildlife recognition requires training and deploying a small quantized model (e.g., Edge Impulse / TFLite Micro INT8) plus verifying the exact physical CAM board pinout.
- **Arduino IDE settings**: `Board = ESP32S3 Dev Module`, `PSRAM = OPI PSRAM`, `Flash Size = 16MB (QIO 80MHz)`, `USB CDC On Boot = Enabled`.

## Bench-Test Sequence (Props OFF First!)
1. Flash `esp32_s3_std_single_unit.ino` (or `esp32_s3_cam_single_unit.ino`) and open Serial Monitor at **115200 baud** (Newline).
2. Send `s` — confirm MPU6050 angles respond cleanly when tilting the frame (`cam=1` on the CAM unit).
3. Send `a` to arm, then test **one motor at a time**: `m 0 20`, `m 1 20`, `m 2 20`, `m 3 20`. Confirm each spins the correct direction (`FL/RR = CW`, `FR/RL = CCW`).
4. Send `d` to disarm before installing propellers.

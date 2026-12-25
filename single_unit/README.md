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

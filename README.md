# Isolated CAN-Bus Distributed Avionics Control & IoT Telemetry System

A custom **2-layer universal carrier PCB (100×100 mm)** and distributed embedded control system inspired by UAV avionics architectures. The system connects two **STM32 (Blue Pill / HK32F103CBT6)** nodes over a **galvanically isolated CAN-Bus** and bridges live telemetry to **ThingSpeak** via an **ESP32-WROOM-32D** Wi-Fi gateway.

> Developed as an Electrical & Electronics Engineering Design Project at **Necmettin Erbakan University** (Advisor: Assoc. Prof. Dr. Hakkı SOY, 2026).

![System Overview](Docs/images/system_overview.jpg)

---

## Key Features

- **Universal Carrier PCB (KiCad):** Single 100×100 mm, 2-layer FR-4 (1.6 mm, 1 oz Cu) design serving both the control (TX) and actuator/telemetry (RX) nodes through selective population (DNP).
- **Galvanic Isolation & Protection:** `ISO1050DUB` isolated CAN transceiver + `RFM-0505S` (pin-compatible with `B0505S-1WR3`) isolated DC-DC converter with a **2.5–3.0 mm `GND`/`GNDISO` isolation barrier**, `NUP2105L` CAN ESD/TVS protection, and selectable `120 Ω` termination jumper (`JP1`).
- **Industrial Power Stage:** 9–24 V DC input with `FSMD050-1206-R` resettable PTC fuse, `SS34` reverse-polarity Schottky diode, `SMAJ24A` TVS diode, `XL1509-5.0E1` buck regulator (`744771147` 47 µH inductor), and `AMS1117-3.3` LDO.
- **Deterministic CAN-Bus & Fail-Safe:** Operates at **250 kbit/s** with a 6-byte `0x101` frame. If the CAN bus is disconnected or times out for **500 ms**, the actuator node locks the servo to a safe neutral position (**90° / 1500 µs**), turns on the red `FAILSAFE` LED, and automatically recovers via **ABOM** once restored.
- **HK32F103 Compatibility Workaround:** Includes a register-level `HK32_CAN_SafeInit()` initialization routine to overcome bxCAN initialization timeouts observed on clone `HK32F103CBT6` silicon.
- **Cloud IoT Telemetry:** Standalone ESP32 gateway over `USART3` (`115200 baud`) posting 5 live channels to **ThingSpeak**.

---

## System Architecture

```text
[ Node 1: Control / TX ]                    [ Node 2: Actuator & Gateway / RX ]
  • 10k Potentiometer (PA2 - ADC)             • MG90S Servo (PA1 - TIM2_CH2 PWM)
  • DHT11 Sensor (PB1 - 1-Wire)    CAN-Bus    • 0.96" OLED (PB6/PB7 - I2C1)
  • STM32/HK32F103 (PB8/PB9)  <=============> • STM32/HK32F103 (PB8/PB9)
  • ISO1050 + RFM-0505S         250 kbit/s    • ISO1050 + RFM-0505S
                                (120 Ω Term)  • USART3 (PB10/PB11) ──> ESP32 ──> ThingSpeak
```

---

## Hardware Design (PCB)

![KiCad 3D PCB Render](Docs/images/kicad_3d.png)

---

## Pin Mapping (Carrier Board)

| Peripheral / Net | STM32 Pin | Mode / Interface | Connector |
| :--- | :--- | :--- | :--- |
| `CAN_RX` / `CAN_TX` | `PB8` / `PB9` | CAN1 (Remapped) | `J2` (via ISO1050) |
| `SERVO_PWM` | `PA1` | TIM2_CH2 (50 Hz, 1000–2000 µs) | `J5` |
| `OLED_SCL` / `OLED_SDA` | `PB6` / `PB7` | I2C1 | `J6` |
| `MCU_TX` / `MCU_RX` | `PB10` / `PB11` | USART3 (115200 baud to ESP32) | `J7` |
| `POT_ADC` | `PA2` | ADC1_IN2 | `J8` |
| `DHT_DATA` | `PB1` | GPIO (1-Wire + 4.7 kΩ pull-up) | `J9` |
| `LED_STATUS` (Green `D6`) | `PA6` | GPIO Output (Active-High) | On-board |
| `LED_FAILSAFE` (Red `D7`) | `PA5` | GPIO Output (Active-High) | On-board |

---

## CAN-Bus Configuration & Frame Format (`0x101`)

- **APB1 Clock:** `36 MHz`
- **Bit Timing:** `Prescaler = 9`, `TS1 = 13 TQ`, `TS2 = 2 TQ`, `SJW = 1 TQ` → **250 kbit/s**
- **Standard ID:** `0x101` | **DLC:** `6 bytes` | **Header:** `0xAA`

![PulseView Logic Analyzer Capture](Docs/images/pulseview_0x101.png)

---

## Hardware Verification & Field Test Results

| Test Item | Measured / Verified Result |
| :--- | :--- |
| CAN Bus Termination Impedance | **60 Ω** (two `120 Ω` resistors in parallel) |
| Logic Analyzer (24 MHz PulseView) | Initial 2-byte (`DLC=2`) test capture: 62 bits = 248 µs (**250,000 bit/s**), valid CRC-15 (`0x3D84`), `ACK = 0` |
| Fail-Safe Timeout Response | `CAN_H` disconnected → servo locks to **90° (1500 µs)**, red LED ON, OLED alert |
| ThingSpeak 5-Channel Telemetry | 15-min standalone field run (`Field 1`: Angle, `Field 2`: PWM, `Field 3`: Temp, `Field 4`: Humidity, `Field 5`: CAN Status) |

![Fail-Safe Comparison](Docs/images/failsafe_comparison.jpg)
![ThingSpeak Telemetry Charts](Docs/images/thingspeak_charts.jpeg)

---

## Repository Structure

```text
Avionics-CAN-Telemetry-System/
├── Hardware/
│   ├── KiCad_Project/        # .kicad_pro, .kicad_sch, .kicad_pcb files
│   ├── Gerber_Output/        # Production Gerber & drill ZIP archive
│   └── Schematic_and_BOM/    # Schematic PDF and bill of materials
├── Firmware/
│   ├── CAN_Node1_TX/         # Node 1 (ADC + DHT11 transmitter) STM32CubeIDE project
│   ├── CAN_Node2_RX/         # Node 2 (Servo, OLED, Fail-Safe & UART) STM32CubeIDE project
│   └── ESP32_Gateway/        # ThingSpeak Wi-Fi bridge (.ino, credentials sanitized)
├── Docs/
│   └── images/               # Photos, KiCad 3D renders, PulseView & ThingSpeak captures
├── .gitignore
├── LICENSE
└── README.md
```

---

## Setup & Usage

1. **Firmware (STM32 Nodes):** Open `Firmware/CAN_Node1_TX` and `Firmware/CAN_Node2_RX` in STM32CubeIDE, build, and flash via ST-Link V2 (`SWD`).
2. **ESP32 Gateway:** Open `Firmware/ESP32_Gateway/*.ino` in Arduino IDE and replace the placeholder credentials before flashing:

```cpp
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* THINGSPEAK_API_KEY = "YOUR_THINGSPEAK_WRITE_API_KEY";
```

> **Warning:** Disconnect `J7 Pin 1 (+5V)` while powering the ESP32 via USB during flashing.

3. **CAN Termination:** Enable `JP1` on both end nodes to achieve `60 Ω` bus impedance.

---

## Engineering Challenges & Solutions

- **HK32F103 bxCAN Timeout:** Standard HAL `MX_CAN_Init()` timed out on clone silicon; resolved with `HK32_CAN_SafeInit()` direct register configuration.
- **DHT11 Byte Parsing Overflow:** Newer DHT11 modules transmit fractional bytes in `data[3]`, causing false DHT22 decoding; fixed with range-checked hybrid parsing.
- **ISO1050 Footprint Fix:** Replaced initial `SOIC-8` footprint with `Package_DIP:SMDIP-8_W7.62mm` during pre-production review to preserve isolation creepage.

---

## License

- **Firmware & Software:** Licensed under the [MIT License](LICENSE).
- **Hardware & KiCad Design Files:** Shared for educational and non-commercial reference under **CC BY 4.0** (attribution required).

## Author

**Samed SERT** — Electrical & Electronics Engineering, Necmettin Erbakan University
# stm32-avionics-micro

[![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B?logo=stmicroelectronics)](https://www.st.com/)
[![Firmware](https://img.shields.io/badge/Firmware-C%2FC%2B%2B%20(HAL%2FLL)-00599C?logo=c)](https://www.st.com/en/development-tools/stm32cubeide.html)
[![ECAD](https://img.shields.io/badge/ECAD-KiCad%208-314CB0?logo=kicad)](https://www.kicad.org/)
[![Control Loop](https://img.shields.io/badge/Control%20Loop-500%20Hz%20PID-brightgreen)](#system-architecture)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A from-scratch micro-quadcopter flight controller and handheld 2.4 GHz RF transmitter built on dual **STM32F103C8T6** (ARM Cortex-M3, 72 MHz) microcontrollers. No Betaflight, no Arduino flight stacks—every driver, sensor fusion filter, PID loop, RF protocol, and PCB layout is engineered from first principles.

> **Status:** Phase 1 — Repository scaffold and RF protocol defined; hardware bring-up & KiCad 8 schematic design in progress.

---

## System Architecture

The flight controller runs a deterministic **500 Hz (2 ms) control loop** driven by a hardware timer interrupt. Sensor acquisition, attitude estimation, PID computation, and 16–20 kHz motor PWM updates execute within a strict timing budget, while the RF link operates asynchronously with hardware-backed link-loss detection.

```mermaid
flowchart LR
    subgraph TX["Handheld Transmitter (STM32F103C8T6)"]
        JOY["2x KY-023 Joysticks<br/>(ADC1 + DMA)"] --> MAP["Deadband &<br/>Rate Mapping"]
        BTN["Arming / Kill<br/>Interlocks"] --> PACK["Packet Builder<br/>+ CRC-16"]
        MAP --> PACK
        PACK --> NRF_TX["nRF24L01+<br/>(SPI1)"]
    end

    NRF_TX -. "2.4 GHz RF (50–100 Hz)<br/>13-byte Struct + CRC-16" .-> NRF_RX

    subgraph FC["Flight Controller (STM32F103C8T6 @ 72 MHz)"]
        NRF_RX["nRF24L01+<br/>(SPI1 + EXTI)"] --> FS["Failsafe Watchdog<br/>& State Machine"]
        IMU["MPU6050 IMU<br/>(I2C1 @ 400 kHz)"] --> AHRS["Complementary /<br/>Madgwick Filter"]
        FS --> PID["500 Hz Rate/Angle<br/>PID Controller"]
        AHRS --> PID
        PID --> MIX["X-Config<br/>Motor Mixer"]
        MIX --> PWM["TIM2 4-Ch PWM<br/>(16–20 kHz)"]
        PWM --> FET["4x N-MOSFET<br/>(AO3400) + 1N5819"]
        FET --> MOT["4x 8520 Coreless<br/>Brushed Motors"]
    end
```

---

## Repository Structure

```text
stm32-avionics-micro/
├── docs/
│   ├── architecture/               # Control loop timing budgets & state diagrams
│   ├── flight-logs/                # CSV telemetry dumps & PID step-response plots
│   └── media/                      # KiCad 3D renders & flight test media
├── firmware/
│   ├── common/                     # Shared C headers/sources (rf_protocol.h, CRC-16)
│   ├── flight-controller/          # STM32CubeIDE FC project & Modules/
│   │   └── Modules/                # imu/, estimator/, control/, radio/, safety/
│   └── transmitter/                # STM32CubeIDE TX project & Modules/
│       └── Modules/                # input/, radio/, ui/
├── hardware/
│   ├── kicad/                      # KiCad 8 projects: flight-controller/, transmitter/, libraries/
│   ├── fabrication/                # Versioned Gerbers, drill files, BOM, CPL
│   └── mechanical/                 # 3D-printable frame & TX enclosure (.step / .stl)
└── tools/
    └── telemetry-plotter/          # Python serial telemetry parser & live PID plotter
```

---

## STM32F103C8T6 Pinout Allocation

Pin assignments are chosen to eliminate peripheral conflicts between `SPI1`, `I2C1`, `TIM2`, `USART1`, and `SWD` debug lines.

### Flight Controller (`firmware/flight-controller`)

| Peripheral | Pin(s) | Function | Configuration / Notes |
| :--- | :--- | :--- | :--- |
| **TIM2** | `PA0`, `PA1`, `PA2`, `PA3` | Motor 1–4 PWM | 16–20 kHz PWM, 1000-step resolution |
| **SPI1** | `PA5` (SCK), `PA6` (MISO), `PA7` (MOSI) | nRF24L01+ Data | 4.5–9 MHz SPI clock, Mode 0 |
| **GPIO** | `PA4` (CSN), `PB10` (CE), `PB11` (IRQ) | nRF24L01+ Control | `PB11` configured as falling-edge `EXTI` |
| **I2C1** | `PB6` (SCL), `PB7` (SDA) | MPU6050 IMU | 400 kHz Fast Mode, external 4.7 kΩ pull-ups |
| **ADC1** | `PB0` (`ADC1_IN8`) | Battery Voltage | Voltage divider for 1S LiPo low-voltage cutoff |
| **USART1** | `PA9` (TX), `PA10` (RX) | Telemetry / CLI | 115200 / 921600 baud for Python PID plotter |
| **GPIO** | `PC13`, `PB12` | Status LED / Buzzer | Arming state and fault-code indication |
| **SWD** | `PA13` (SWDIO), `PA14` (SWCLK) | ST-Link V2 Debug | Reserved; never remapped |

### Handheld Transmitter (`firmware/transmitter`)

| Peripheral | Pin(s) | Function | Configuration / Notes |
| :--- | :--- | :--- | :--- |
| **ADC1 + DMA** | `PA0`–`PA3` (`IN0`–`IN3`) | Dual KY-023 Joysticks | Continuous circular DMA (Throttle, Yaw, Pitch, Roll) |
| **SPI1** | `PA5`, `PA6`, `PA7` | nRF24L01+ Data | 4.5–9 MHz SPI clock, Mode 0 |
| **GPIO** | `PA4` (CSN), `PB0` (CE), `PB1` (IRQ) | nRF24L01+ Control | Hardware packet-sent / RX-ACK interrupt |
| **GPIO** | `PB12`, `PB13` | Arm / Kill Switches | Internal pull-up, software debounced |
| **GPIO** | `PC13`, `PB14` | Link & Armed LEDs | Visual interlock feedback |

---

## RF Packet Protocol Specification

Shared between both targets via [`firmware/common/inc/rf_protocol.h`](firmware/common/inc/rf_protocol.h) using packed, fixed-width types to guarantee an identical 13-byte memory layout on both MCUs:

```c
#define RF_SYNC_HEADER      0xAAU
#define RF_FAILSAFE_MS      250U

#define RF_FLAG_ARM_REQ     (1U << 0)
#define RF_FLAG_KILL        (1U << 1)
#define RF_FLAG_ANGLE_MODE  (1U << 2)

typedef struct __attribute__((packed)) {
    uint8_t  header;      /* 0xAA sync byte */
    uint8_t  seq_num;     /* Rolling sequence counter */
    uint16_t throttle;    /* 0 - 1000 */
    int16_t  roll;        /* -500 - +500 */
    int16_t  pitch;       /* -500 - +500 */
    int16_t  yaw;         /* -500 - +500 */
    uint8_t  flags;       /* RF_FLAG_* bitmask */
    uint16_t crc16;       /* CRC-16/CCITT-FALSE */
} rf_control_packet_t;    /* Total: 13 bytes (fits single 32-byte nRF24 payload) */
```

---

## Safety & Failsafe Architecture

1. **Zero-Throttle Arming Interlock:** The flight controller refuses to transition from `DISARMED` to `ARMED` unless throttle is under 5%, `RF_FLAG_ARM_REQ` is set, `RF_FLAG_KILL` is clear, and IMU calibration has passed.
2. **RF Link-Loss Watchdog:** If no valid CRC-verified packet arrives within **250 ms** (`RF_FAILSAFE_MS`), the controller enters `FAILSAFE`, holds level attitude at reduced descent throttle (or cuts motors immediately during bench/tethered testing), and locks out re-arming until link is restored at zero throttle.
3. **Excessive Tilt Cutoff:** If roll or pitch exceeds **±65°** (crash or prop strike), TIM2 PWM outputs immediately drop to `0%` to protect MOSFETs and coreless motor windings.
4. **Hardware Gate Pull-Downs:** 10 kΩ gate pull-down resistors on all four MOSFET gates prevent accidental motor spin-up while STM32 GPIO pins are high-impedance during reset or flashing.

---

## Bill of Materials (Core Subsystems)

| Subsystem | Component | Qty | Key Specification |
| :--- | :--- | :---: | :--- |
| **Compute** | STM32F103C8T6 | 2 | ARM Cortex-M3, 72 MHz, 64 KB Flash, 20 KB SRAM |
| **RF Link** | nRF24L01+ Module | 2 | 2.4 GHz ISM, SPI, 10 µF decoupling cap on VCC |
| **IMU** | MPU6050 | 1 | 6-axis Gyro + Accel, I2C Fast Mode (400 kHz) |
| **Propulsion** | 8520 Coreless Brushed Motors | 4 | 3.7 V, 2x CW + 2x CCW, 55 mm props |
| **Power Stage** | AO3400 / SI2302 N-MOSFET | 4 | Logic-level Vgs(th) < 1.5 V, Id > 4 A |
| **Protection** | 1N5819 Schottky Diode | 4 | Flyback suppression across motor terminals |
| **Power** | 1S LiPo Battery | 1 | 3.7 V, 500–600 mAh, 25C+ discharge |
| **TX Inputs** | KY-023 Dual-Axis Joystick | 2 | 10 kΩ dual-potentiometer analog sticks |

---

## Build & Flash

> **Note:** Firmware projects and Python telemetry tools are scheduled for Phases 1–4 (see [Roadmap](#roadmap) below).

1. Open `firmware/flight-controller` or `firmware/transmitter` in **STM32CubeIDE**.
2. Build the `Release` or `Debug` configuration (`arm-none-eabi-gcc`).
3. Connect **ST-Link V2** to `SWDIO` (`PA13`), `SWCLK` (`PA14`), and `GND`.
4. Flash via `Run -> Debug` or `STM32_Programmer_CLI`.
5. *(Optional)* Run the live telemetry plotter:
   ```bash
   cd tools/telemetry-plotter
   pip install -r requirements.txt
   python plot_pid.py --port COM5 --baud 115200
   ```

---

## Roadmap

- [x] Repository architecture & shared RF protocol specification (`rf_protocol.h`)
- [ ] **Phase 1:** Hardware bring-up (KiCad 8 schematic/PCB, power rails, SWD flash, I2C/SPI bus verification)
- [ ] **Phase 2:** MPU6050 calibration & 500 Hz AHRS filter validation
- [ ] **Phase 3:** nRF24L01+ bidirectional link & 250 ms failsafe testing
- [ ] **Phase 4:** 1-DOF bench PID tuning & telemetry logging
- [ ] **Phase 5:** Tethered hover & free-flight validation

---

## License

This project is licensed under the [MIT License](LICENSE).

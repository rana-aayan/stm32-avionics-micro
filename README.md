\# stm32-avionics-micro



\[!\[MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B?logo=stmicroelectronics)](https://www.st.com/)

\[!\[Language](https://img.shields.io/badge/Firmware-C%2FC%2B%2B%20(HAL%2FLL)-00599C?logo=c)](https://www.st.com/en/development-tools/stm32cubeide.html)

\[!\[ECAD](https://img.shields.io/badge/ECAD-KiCad%208-314CB0?logo=kicad)](https://www.kicad.org/)

\[!\[Control Loop](https://img.shields.io/badge/Control%20Loop-500%20Hz%20PID-brightgreen)](#system-architecture)

\[!\[License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)



A from-scratch micro-quadcopter flight controller and handheld 2.4 GHz RF transmitter built on dual \*\*STM32F103C8T6\*\* (ARM Cortex-M3, 72 MHz) microcontrollers. No Betaflight, no Arduino flight stacks—every driver, sensor fusion filter, PID loop, RF protocol, and PCB layout is engineered from first principles.



> \*\*Status:\*\* Phase 1 — Hardware Bring-Up \& KiCad 8 Schematic Design



\---



\## System Architecture



The flight controller runs a deterministic \*\*500 Hz (2 ms) control loop\*\* driven by a hardware timer interrupt. Sensor acquisition, attitude estimation, PID computation, and 16–20 kHz motor PWM updates execute within a strict timing budget, while the RF link operates asynchronously with hardware-backed link-loss detection.



```mermaid

flowchart LR

&#x20;   subgraph TX\["Handheld Transmitter (STM32F103C8T6)"]

&#x20;       JOY\["2x KY-023 Joysticks<br/>(ADC1 + DMA)"] --> MAP\["Deadband \&<br/>Rate Mapping"]

&#x20;       BTN\["Arming / Kill<br/>Interlock"] --> PACK\["Packet Builder<br/>+ CRC16"]

&#x20;       MAP --> PACK

&#x20;       PACK --> NRF\_TX\["nRF24L01+<br/>(SPI1)"]

&#x20;   end



&#x20;   NRF\_TX -. "2.4 GHz RF (50–100 Hz)<br/>Custom Struct + CRC" .-> NRF\_RX



&#x20;   subgraph FC\["Flight Controller (STM32F103C8T6 @ 72 MHz)"]

&#x20;       NRF\_RX\["nRF24L01+<br/>(SPI1 + EXTI)"] --> FS\["Failsafe Watchdog<br/>\& State Machine"]

&#x20;       IMU\["MPU6050 IMU<br/>(I2C1 @ 400 kHz)"] --> AHRS\["Complementary /<br/>Madgwick Filter"]

&#x20;       FS --> PID\["500 Hz Rate/Angle<br/>PID Controller"]

&#x20;       AHRS --> PID

&#x20;       PID --> MIX\["X-Config<br/>Motor Mixer"]

&#x20;       MIX --> PWM\["TIM2 4-Ch PWM<br/>(16–20 kHz)"]

&#x20;       PWM --> FET\["4x N-MOSFET<br/>(AO3400) + 1N5819"]

&#x20;       FET --> MOT\["4x 8520 Coreless<br/>Brushed Motors"]

&#x20;   end

```



\---



\## STM32F103C8T6 Pinout Allocation



Pin assignments are chosen to eliminate peripheral conflicts between `SPI1`, `I2C1`, `TIM2`, `USART1`, and `SWD` debug lines.



\### Flight Controller (`firmware/flight-controller`)



| Peripheral | Pin(s) | Function | Configuration / Notes |

| :--- | :--- | :--- | :--- |

| \*\*TIM2\*\* | `PA0`, `PA1`, `PA2`, `PA3` | Motor 1–4 PWM | 16–20 kHz PWM, 1000-step resolution |

| \*\*SPI1\*\* | `PA5` (SCK), `PA6` (MISO), `PA7` (MOSI) | nRF24L01+ Data | 4.5–9 MHz SPI clock, Mode 0 |

| \*\*GPIO\*\* | `PA4` (CSN), `PB10` (CE), `PB11` (IRQ) | nRF24L01+ Control | `PB11` configured as falling-edge `EXTI` |

| \*\*I2C1\*\* | `PB6` (SCL), `PB7` (SDA) | MPU6050 IMU | 400 kHz Fast Mode, external 4.7 kOhm pull-ups |

| \*\*ADC1\*\* | `PB0` (`ADC1\_IN8`) | Battery Voltage | Voltage divider for 1S LiPo low-voltage cutoff |

| \*\*USART1\*\* | `PA9` (TX), `PA10` (RX) | Telemetry / CLI | 115200 / 921600 baud for Python PID plotter |

| \*\*GPIO\*\* | `PC13`, `PB12` | Status LED / Buzzer | Arming state and fault-code indication |

| \*\*SWD\*\* | `PA13` (SWDIO), `PA14` (SWCLK) | ST-Link V2 Debug | Reserved; never remapped |



\### Handheld Transmitter (`firmware/transmitter`)



| Peripheral | Pin(s) | Function | Configuration / Notes |

| :--- | :--- | :--- | :--- |

| \*\*ADC1 + DMA\*\* | `PA0`–`PA3` (`IN0`–`IN3`) | Dual KY-023 Joysticks | Continuous circular DMA (Throttle, Yaw, Pitch, Roll) |

| \*\*SPI1\*\* | `PA5`, `PA6`, `PA7` | nRF24L01+ Data | 4.5–9 MHz SPI clock, Mode 0 |

| \*\*GPIO\*\* | `PA4` (CSN), `PB0` (CE), `PB1` (IRQ) | nRF24L01+ Control | Hardware packet-sent / RX-ACK interrupt |

| \*\*GPIO\*\* | `PB12`, `PB13` | Arm / Kill Switches | Internal pull-up, software debounced |

| \*\*GPIO\*\* | `PC13`, `PB14` | Link \& Armed LEDs | Visual interlock feedback |



\---



\## RF Packet Protocol Specification



Shared between both targets via `firmware/common/inc/rf\_protocol.h` using packed, fixed-width types to guarantee identical memory layout.



```c

typedef struct \_\_attribute\_\_((packed)) {

&#x20;   uint8\_t  header;      // 0xAA sync byte

&#x20;   uint8\_t  seq\_num;     // Rolling sequence counter for packet-loss tracking

&#x20;   uint16\_t throttle;    // 0 - 1000

&#x20;   int16\_t  roll;        // -500 - +500

&#x20;   int16\_t  pitch;       // -500 - +500

&#x20;   int16\_t  yaw;         // -500 - +500

&#x20;   uint8\_t  flags;       // Bit 0: ARM\_REQ | Bit 1: KILL | Bit 2: MODE

&#x20;   uint16\_t crc16;       // CRC-16/CCITT-FALSE over preceding bytes

} rf\_control\_packet\_t;    // Total: 13 bytes (fits single 32-byte nRF24 payload)

```



\---



\## Safety \& Failsafe Architecture



1\. \*\*Zero-Throttle Arming Interlock:\*\* The flight controller refuses to transition from `DISARMED` to `ARMED` unless throttle is under 5%, `ARM\_REQ == 1`, `KILL == 0`, and IMU calibration has passed.

2\. \*\*RF Link-Loss Watchdog:\*\* If no valid CRC-verified packet arrives within \*\*250 ms\*\*, the controller enters `FAILSAFE`, holds level attitude at reduced descent throttle (or cuts motors immediately during bench/tethered testing), and locks out re-arming until link is restored at zero throttle.

3\. \*\*Excessive Tilt Cutoff:\*\* If roll or pitch exceeds \*\*±65 degrees\*\* (crash or prop strike), PWM outputs immediately drop to `0%` to protect MOSFETs and coreless windings.

4\. \*\*Hardware Pull-Downs:\*\* 10 kOhm gate pull-down resistors on all four MOSFET gates prevent accidental motor spin-up while STM32 GPIO pins are high-impedance during reset or flashing.



\---



\## Bill of Materials (Core Subsystems)



| Subsystem | Component | Qty | Key Specification |

| :--- | :--- | :---: | :--- |

| \*\*Compute\*\* | STM32F103C8T6 | 2 | ARM Cortex-M3, 72 MHz, 64 KB Flash, 20 KB SRAM |

| \*\*RF Link\*\* | nRF24L01+ Module | 2 | 2.4 GHz ISM, SPI, 10 uF decoupling cap on VCC |

| \*\*IMU\*\* | MPU6050 | 1 | 6-axis Gyro + Accel, I2C Fast Mode |

| \*\*Propulsion\*\* | 8520 Coreless Brushed Motors | 4 | 3.7 V, 2x CW + 2x CCW, 55 mm props |

| \*\*Power Stage\*\* | AO3400 / SI2302 N-MOSFET | 4 | Logic-level Vgs(th) below 1.5 V, Id above 4 A |

| \*\*Protection\*\* | 1N5819 Schottky Diode | 4 | Flyback suppression across motor terminals |

| \*\*Power\*\* | 1S LiPo Battery | 1 | 3.7 V, 500–600 mAh, 25C+ discharge |

| \*\*TX Inputs\*\* | KY-023 Dual-Axis Joystick | 2 | 10 kOhm dual-potentiometer analog sticks |



\---



\## Build \& Flash



1\. Open `firmware/flight-controller` or `firmware/transmitter` in \*\*STM32CubeIDE\*\*.

2\. Build the `Release` or `Debug` configuration (`arm-none-eabi-gcc`).

3\. Connect \*\*ST-Link V2\*\* to `SWDIO` (`PA13`), `SWCLK` (`PA14`), and `GND`.

4\. Flash via `Run -> Debug` or `STM32\_Programmer\_CLI`.

5\. \*(Optional)\* Run the live telemetry plotter:

&#x20;  ```bash

&#x20;  cd tools/telemetry-plotter

&#x20;  pip install -r requirements.txt

&#x20;  python plot\_pid.py --port COM5 --baud 115200

&#x20;  ```



\---



\## Roadmap



\- \[x] Repository architecture \& shared RF protocol specification

\- \[ ] Phase 1: Hardware bring-up (power rails, SWD flash, I2C/SPI bus verification)

\- \[ ] Phase 2: MPU6050 calibration \& 500 Hz AHRS filter validation

\- \[ ] Phase 3: nRF24L01+ bidirectional link \& 250 ms failsafe testing

\- \[ ] Phase 4: 1-DOF bench PID tuning \& telemetry logging

\- \[ ] Phase 5: Tethered hover \& free-flight validation


# Smart 3S Series Lithium-Ion Active Diagnostic Monitor, RTOS & Telemetry Engine

[![MCU](https://img.shields.io/badge/Target-STM32F411CEU6-blue.svg)](https://www.st.com/en/microcontrollers-microprocessors/stm32f411ce.html)
[![Core](https://img.shields.io/badge/Core-ARM%20Cortex--M4F%20%40%2096MHz-brightgreen.svg)]()
[![Display](https://img.shields.io/badge/Display-ST7735%201.8%22%20SPI%20TFT%20(160x128)-orange.svg)]()
[![Accuracy](https://img.shields.io/badge/ADC%20Accuracy-%C2%B14.0%20mV-purple.svg)]()
[![Telemetry](https://img.shields.io/badge/Telemetry-USB%20CDC%20Virtual%20COM-blueviolet.svg)]()
[![License](https://img.shields.io/badge/License-MIT-green.svg)]()

Industrial-grade active cell diagnostic monitor, digital signal processing (DSP) engine, and high-frequency real-time telemetry node for 3S Lithium-Polymer (LiPo) and Lithium-Ion battery systems.

Developed on an **ARM Cortex-M4F (STM32F411CEU6 @ 96 MHz)**, this system addresses the catastrophic failure mode of traditional aggregate pack-level BMS modules by executing continuous sub-millivolt individual cell monitoring, real-time differential divergence ($\Delta V$) tripwires, and zero-flicker 15.38 FPS offscreen graphical rasterization.

---

## Key Technical Features

- **Continuous Individual Cell Telemetry**: Measures $C_1, C_2, C_3$ individually via active differential sensing.
- **Differential Divergence ($\Delta V$) Early Warning**: Detects internal resistance degradation, thermal runaway, and imbalance long before aggregate voltage cutoffs trip.
- **64x Spatial Oversampling Pipeline**: Hardware-managed continuous DMA ring buffering expanding 12-bit SAR ADC resolution to **15-bit effective resolution (ENOB)** ($0.100\,\text{mV/LSB}$).
- **Integer Zero-Drift Calibration & IIR Filtering**: Soft-float-free scaled integer arithmetic with a 40/60 Infinite Impulse Response filter suppressing ESC switching ripple and 50/60 Hz hum.
- **Zero-Flicker SRAM Rendering Canvas**: 13.65 KB offscreen RGB565 memory buffer rendered in SRAM and pushed over SPI in single bursts at 15.38 FPS.
- **Dynamic 0.5V Minimum Auto-Scale**: Enforces an auto-centering $500\,\text{mV}$ minimum vertical window to prevent micro-noise amplification during battery rest.
- **Non-Volatile Embedded Storage**: Commits user thresholds (Low V cutoff, High V limit, Delta V alarm, buzzer state) to STM32 Flash Sector 7 (`0x08060000`).
- **Fail-Safe USB CDC Telemetry**: Virtual COM port data streaming governed by a strict "Drop-Frame" policy to eliminate MCU lockup if the host PC disconnects or sleeps.
- **Multi-Phased Acoustic Alarm**: Non-blocking 20 ms tactile feedback, 120 ms rapid siren for critical faults, and dual-chirp sequence for resting cell imbalance.

---

## Repository Documentation Index

| Document | Description |
|---|---|
| 📄 **[`SYSTEM_DESIGN.md`](SYSTEM_DESIGN.md)** | Full engineering specification (Cortex-M4F 96MHz clock tree, electrochemical divergence equations, DMA oversampling math, IIR filters, Flash Sector 7 persistence). |
| 📊 **[`SYSTEM_DIAGRAM.md`](SYSTEM_DIAGRAM.md)** | High-level system architecture diagrams, signal processing flows, state machines, and power distribution trees in Mermaid format. |
| 🔌 **[`WIRING_DIAGRAM.md`](WIRING_DIAGRAM.md)** | Complete pin-to-pin wiring matrix, JST-XH 3S balance connector pinout, AFE divider schematics, ST7735 SPI connections, and buzzer driver circuitry. |
| 💻 **[`src/main.c`](src/main.c)** | Complete, ready-to-flash STM32 HAL firmware source code. |

---

## Pinout Quick Reference

| STM32 Pin | Function | External Component Connection |
|---|---|---|
| **PA0** | ADC1_IN0 | Cell 1 Tap (via Analog Front-End) |
| **PA1** | ADC1_IN1 | Cell 2 Tap (via Analog Front-End) |
| **PA2** | ADC1_IN2 | Cell 3 Tap / Pack Total (via Analog Front-End) |
| **PA11 / PA12** | USB FS (D- / D+) | USB Virtual COM Port Data Lines |
| **PB3** | SPI1_SCK | ST7735 TFT Clock (`SCLK` / `SCK`) |
| **PB5** | SPI1_MOSI | ST7735 TFT Data (`MOSI` / `SDA`) |
| **PB4** | GPIO Output | ST7735 Reset (`RST`) |
| **PB6** | GPIO Output | ST7735 Data/Command (`DC` / `A0`) |
| **PB7** | GPIO Output | ST7735 Chip Select (`CS`) |
| **PB9** | GPIO Output | ST7735 Backlight Enable (`BL` / `LED`) |
| **PB12** | GPIO Output | Active Piezo Buzzer Transistor Driver |
| **PB13** | GPIO Input (Pull-Up) | Left Button (`DEC` / Previous) |
| **PB14** | GPIO Input (Pull-Up) | Middle Button (`MENU` / `SELECT` / `MUTE`) |
| **PB15** | GPIO Input (Pull-Up) | Right Button (`INC` / Next) |

---

## USB Telemetry Output Format

Streams live telemetry every 65 ms over Virtual COM Port at 115200 baud:

```text
C1:3.842V|C2:3.839V|C3:3.845V|Pack:11.52V|Conn:1
C1:3.840V|C2:3.838V|C3:3.844V|Pack:11.52V|Conn:1
```

---

## Author & Academic Citation

- **Architecture Classification**: Mission-Critical Embedded Systems Engineering, High-Precision Energy Telemetry, and Active Protection
- **Academic Affiliation**: Department of Electrical & Electronic Engineering, United International University
- **Specification Document**: `SPEC-3S-BMS-ARM96-REV7.0`

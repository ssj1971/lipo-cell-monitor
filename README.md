# 🔋 Smart 3S LiPo Active Diagnostic Monitor

<p align="center">
  <a href="https://github.com/ssj1971/lipo-cell-monitor"><img src="https://img.shields.io/badge/STM32-F411CEU6%20%40%2096MHz-007ACC?style=flat-square&logo=stmicroelectronics&logoColor=white" /></a>
  <a href="https://github.com/ssj1971/lipo-cell-monitor"><img src="https://img.shields.io/badge/Display-ST7735%201.8%22%20SPI%20TFT-orange?style=flat-square" /></a>
  <a href="https://github.com/ssj1971/lipo-cell-monitor"><img src="https://img.shields.io/badge/Accuracy-%C2%B14.0%20mV%20(15--bit%20ENOB)-8A2BE2?style=flat-square" /></a>
  <a href="https://github.com/ssj1971/lipo-cell-monitor"><img src="https://img.shields.io/badge/Telemetry-USB%20CDC%20Virtual%20COM-20B2AA?style=flat-square" /></a>
  <a href="https://github.com/ssj1971/lipo-cell-monitor"><img src="https://img.shields.io/badge/License-MIT-brightgreen?style=flat-square" /></a>
</p>

An active battery telemetry engine for **3S LiPo / Li-Ion packs (11.1V – 12.6V)** built on an **STM32F411 (ARM Cortex-M4F @ 96 MHz)**.

Unlike standard BMS boards that only check total pack voltage, this system monitors **each cell individually**, plots live voltage waveforms with **zero screen flicker**, warns of cell divergence ($\Delta V$) before failure happens, and streams data over USB.

---

## ⚡ Quick Specs & Features

| Feature | Details |
|---|---|
| **Supported Battery** | 3S LiPo / Li-Ion (11.1V nominal, 12.6V max) via JST-XH balance connector |
| **Cell Monitoring** | Real-time individual cell tracking ($C_1, C_2, C_3$) + total pack voltage |
| **Divergence Warning ($\Delta V$)** | Alerts when $\Delta V = \max(C) - \min(C) > 60\,\text{mV}$ (cell imbalance) |
| **High Precision ADC** | 64x hardware DMA oversampling boosting 12-bit ADC to **15-bit resolution** |
| **Noise Filtering** | 40/60 IIR smoothing filter removes motor ESC noise & 50/60 Hz hum |
| **Zero-Flicker Display** | 13.65 KB offscreen SRAM buffer flushed via SPI at **15.38 FPS (65 ms)** |
| **Dynamic Auto-Scale** | Automatic 0.5V minimum zoom prevents baseline noise jitter |
| **Flash Memory Storage** | Thresholds saved to Flash Sector 7 (`0x08060000`) without external EEPROM |
| **Fail-Safe USB Telemetry** | Drop-frame Virtual COM port streaming (firmware never hangs if PC disconnects) |
| **Audible Alarm** | 20 ms key clicks, 120 ms critical siren, 10s dual-chirp for cell imbalance |

---

## 🧩 System Architecture

```mermaid
graph LR
    subgraph Battery["3S LiPo Battery"]
        JST["JST-XH Balance Tap\n[GND, C1, C2, C3]"]
    end

    subgraph AFE["Analog Front-End"]
        DIV["Precision Voltage Dividers\n0.1% Resistors + Low-Pass Filter"]
    end

    subgraph MCU["STM32F411CEU6 BlackPill (96 MHz)"]
        ADC["12-Bit ADC\nPA0, PA1, PA2"]
        DMA["64x DMA Buffer\n15-bit Resolution"]
        DSP["DSP & Calibration\nIIR Filter + Delta-V"]
        RAM["SRAM Buffer\nZero-Flicker Canvas"]
        FLASH["Flash Sector 7\nSettings Storage"]

        ADC --> DMA --> DSP
        DSP --> RAM
        DSP <--> FLASH
    end

    subgraph UI["Outputs & Controls"]
        LCD["ST7735 1.8-inch TFT LCD\n160x128 SPI"]
        BUZZ["Active Buzzer\nPB12 Transistor Driver"]
        KEYS["3x Push Buttons\nPB13, PB14, PB15"]
        USB["USB CDC Telemetry\nPC Virtual COM Port"]
    end

    JST --> DIV --> ADC
    RAM --> LCD
    DSP --> BUZZ
    KEYS --> DSP
    DSP --> USB
```

---

## 🖥️ Display Layout (160 x 128 TFT)

The screen is divided into 4 high-contrast cards drawn smoothly without screen flicker:

```text
+-------------------------------------------------------------+
| NORMAL                D  12 mV                     P 11.52V | <- Status & Pack Voltage
+-------------------------------------------------------------+
| C1: 3.84V             C2: 3.83V             C3: 3.85V       | <- Individual Cell Voltages
| [████████░░░░]        [████████░░░░]        [████████░░░░]  |    & Color-Coded Gauges
+-------------------------------------------------------------+
| 4.20V ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── |
|       ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ | <- Rolling Waveform Graph
|       (Pink: C1,  Amber: C2,  Emerald: C3)                  |    (9.88s history, 15 FPS)
| 3.70V ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── |
+-------------------------------------------------------------+
| [ < DEC ]                    [ MENU ]               [ INC > ] | <- Bottom Navigation Bar
+-------------------------------------------------------------+
```

---

## 🔌 Quick Wiring Guide

Connect your STM32F411 BlackPill board to the peripherals as shown below:

```text
               STM32F411 BlackPill
               +─────────────────+
(Cell 1 Tap) ──| PA0         PB3 |── Display SCK
(Cell 2 Tap) ──| PA1         PB4 |── Display RST
(Cell 3 Tap) ──| PA2         PB5 |── Display MOSI
               |             PB6 |── Display DC
      USB D- ──| PA11        PB7 |── Display CS
      USB D+ ──| PA12        PB9 |── Display Backlight
               |            PB12 |── Buzzer Drive (via 1k + Transistor)
    Left Key ──| PB13       PB14 |── Mid Key (Menu / Mute)
   Right Key ──| PB15        3V3 |── Display VCC (3.3V)
         GND ──| GND         GND |── Ground
               +─────────────────+
```

| Component | Pin Label | STM32 Pin | Details |
|---|---|---|---|
| **3S Battery Tap** | Pin 2 (Cell 1) | **PA0** | Through 10k/20k divider ($0 - 2.83\,\text{V}$) |
| | Pin 3 (Cell 2) | **PA1** | Through 30k/15k divider ($0 - 2.83\,\text{V}$) |
| | Pin 4 (Cell 3) | **PA2** | Through 47k/13k divider ($0 - 2.77\,\text{V}$) |
| | Pin 1 (B-) | **GND** | Battery Ground Reference |
| **ST7735 Display** | SCK / SCLK | **PB3** | SPI Clock |
| | MOSI / SDA | **PB5** | SPI Data |
| | RESET / RST | **PB4** | Hardware Reset |
| | A0 / DC | **PB6** | Command (0) / Data (1) |
| | CS | **PB7** | Chip Select |
| | LED / BL | **PB9** | Backlight Control |
| **Buzzer** | Signal | **PB12** | Via $1\,\text{k}\Omega$ to 2N2222 / 2N3904 base |
| **Buttons** | Left (`DEC`) | **PB13** | Momentary push button to GND (Internal Pull-Up) |
| | Mid (`MENU`) | **PB14** | Short press: menu / edit. Long press: save / mute |
| | Right (`INC`) | **PB15** | Momentary push button to GND (Internal Pull-Up) |
| **USB** | D- / D+ | **PA11 / PA12** | Virtual COM Port (115200 baud) |

---

## 🎛️ Navigation & Settings Menu

Use the 3 push buttons to customize protection limits on the fly:

- **Enter Menu**: Short-press **MID** button from Dashboard.
- **Select Parameter**: Use **LEFT / RIGHT** to navigate through `LOW`, `HIGH`, `DELTA`, `BUZZ`, `SAVE`.
- **Edit Value**: Press **MID** to toggle edit mode (`*`), then use **LEFT / RIGHT** to change value.
- **Save & Exit**: Long-press **MID** ($\ge 500\,\text{ms}$) or select `SAVE + EXIT`. All settings are permanently saved to STM32 Flash memory!
- **Mute Alarm**: Long-press **MID** during an active alarm to silence it.

| Parameter | Default | Range | Step | Description |
|---|---|---|---|---|
| **LOW** | 3.20V | 2.80V – 3.60V | 50 mV | Low-voltage cutoff trigger |
| **HIGH** | 4.25V | 4.10V – 4.35V | 20 mV | Over-voltage alert limit |
| **DELTA** | 60 mV | 20 mV – 200 mV | 10 mV | Max allowed cell-to-cell imbalance |
| **BUZZ** | ON | ON / OFF | - | Enable or disable buzzer |

---

## 📡 Live USB Telemetry

Open any serial terminal (115200 baud, 8N1) via the USB Type-C port:

```text
C1:3.842V|C2:3.839V|C3:3.845V|Pack:11.52V|Conn:1
C1:3.841V|C2:3.838V|C3:3.844V|Pack:11.52V|Conn:1
```

Data packets stream every **65 ms** for live graphing and automated flight controller integration.

---

## 📂 Project Files

```text
lipo-cell-monitor/
├── lipo-cell-monitor.ioc           <- STM32CubeMX Project Configuration File
├── main.c                          <- Production Firmware Source Code
├── src/main.c                      <- Source File Copy
├── README.md                       <- This User Guide
├── SYSTEM_DESIGN.md                <- Deep Technical Whitepaper & Math Details
├── SYSTEM_DIAGRAM.md               <- Full Architectural Diagrams
├── WIRING_DIAGRAM.md               <- Complete Pin-by-Pin Schematics
└── Smart_3S_BMS_Whitepaper_v7.pdf  <- Academic Research Whitepaper (Rev 7.0)
```

---

## 🛠️ How to Build & Flash

1. **Clone Repository**:
   ```bash
   git clone https://github.com/ssj1971/lipo-cell-monitor.git
   ```
2. **Open in STM32CubeIDE**:
   - Open STM32CubeIDE $\rightarrow$ `File` $\rightarrow$ `Import` $\rightarrow$ `Existing Projects into Workspace`.
   - Or open [`lipo-cell-monitor.ioc`](lipo-cell-monitor.ioc) directly in STM32CubeMX.
3. **Build & Flash**:
   - Connect ST-LINK V2 or USB DFU bootloader.
   - Press **Build** (`Ctrl+B`) and **Run** (`Ctrl+F11`).

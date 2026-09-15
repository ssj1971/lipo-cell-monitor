# 🔋 Smart 3S Lithium-Ion Active Diagnostic Monitor & Telemetry Engine

<p align="center">
  <img src="https://img.shields.io/badge/MCU-STM32F411CEU6%20%28BlackPill%29-007ACC?style=for-the-badge&logo=stmicroelectronics&logoColor=white" />
  <img src="https://img.shields.io/badge/Core-ARM%20Cortex--M4F%20%40%2096MHz-009639?style=for-the-badge&logo=arm&logoColor=white" />
  <img src="https://img.shields.io/badge/Display-ST7735%201.8%22%20SPI%20TFT-E95420?style=for-the-badge" />
  <img src="https://img.shields.io/badge/Accuracy-%C2%B14.0%20mV%20%2815--bit%20ENOB%29-8A2BE2?style=for-the-badge" />
  <img src="https://img.shields.io/badge/Telemetry-USB%20CDC%20Virtual%20COM-20B2AA?style=for-the-badge" />
  <img src="https://img.shields.io/badge/License-MIT-brightgreen?style=for-the-badge" />
</p>

An industrial-grade active battery diagnostic telemetry node, high-precision analog front-end (AFE), and real-time RTOS super-loop monitor for **3S Lithium-Polymer (LiPo) and Lithium-Ion battery packs (11.1V – 12.6V)**.

Unlike traditional Battery Management Systems (BMS) that only monitor aggregate total pack voltage ($\sum V_k$), this system monitors **individual cells in real time**, continuously plots historical voltage curves on an offscreen framebuffer with **zero display flicker**, calculates cell-to-cell divergence ($\Delta V$) tripwires, streams live USB telemetry, and persists safety thresholds to on-chip Flash memory.

---

## 📑 Table of Contents

- [Key Technical Highlights](#-key-technical-highlights)
- [System Architecture Block Diagram](#-system-architecture-block-diagram)
- [Zero-Flicker LCD Dashboard UI Layout](#-zero-flicker-lcd-dashboard-ui-layout)
- [Full Hardware Pinout & Wiring Diagram](#-full-hardware-pinout--wiring-diagram)
- [Analog Front-End (AFE) Circuitry](#-analog-front-end-afe-circuitry)
- [Signal Processing & DSP Math Pipeline](#-signal-processing--dsp-math-pipeline)
- [User Controls & On-Screen Configuration Menu](#-user-controls--on-screen-configuration-menu)
- [USB CDC Telemetry Streaming](#-usb-cdc-telemetry-streaming)
- [Repository File Structure](#-repository-file-structure)
- [Bill of Materials (BOM)](#-bill-of-materials-bom)
- [Getting Started & Build Instructions](#-getting-started--build-instructions)

---

## 🚀 Key Technical Highlights

| Feature | Specification / Implementation | Benefit |
|---|---|---|
| **Individual Cell Telemetry** | Active sensing on $C_1, C_2, C_3$ via JST-XH 4-pin balance tap | Prevents silent cell degradation and catastrophic copper dissolution ($< 2.50\,\text{V}$) |
| **Divergence Tripwire ($\Delta V$)** | $\Delta V = \max(C_1, C_2, C_3) - \min(C_1, C_2, C_3)$ | Detects failing cells, thermal gradient, and imbalance before pack cutoffs trip |
| **Hardware DMA Oversampling** | 64x spatial oversampling via `DMA2_Stream0` continuous ring buffer | Boosts 12-bit SAR ADC to **15-bit effective resolution (ENOB)** ($0.100\,\text{mV/LSB}$) |
| **Zero-Drift Integer Math** | Pre-scaled 32-bit integer arithmetic with $50\,\text{mV}$ op-amp offset calibration | Zero soft-float emulation overhead; deterministic execution latency |
| **IIR Smoothing Filter** | 40/60 Infinite Impulse Response (EMA): $y[n] = (40x[n] + 60y[n-1])/100$ | Suppresses motor ESC PWM ripple, DC-DC noise, and 50/60 Hz hum |
| **Zero-Flicker Graphics** | 13.65 KB offscreen RGB565 SRAM framebuffer ($152 \times 46 \times 2$ bytes) | Flushed via single continuous SPI burst at **15.38 FPS (65 ms)** with zero screen tearing |
| **Dynamic 0.5V Minimum Auto-Scale** | Auto-centering $500\,\text{mV}$ minimum vertical window | Eliminates trace jumping and visual noise magnification during battery rest |
| **Flash Sector 7 Persistence** | Direct non-volatile serialization at `0x08060000` (Magic: `0x5333424D`) | Preserves low/high cutoffs and alarm configuration across power cycles without EEPROMs |
| **Fail-Safe USB CDC Protocol** | Strict "Drop-Frame" policy on Virtual COM port | Safety monitoring is never locked up if host PC disconnects, crashes, or sleeps |
| **Multi-Tier Acoustic Alarms** | Non-blocking 20 ms key clicks, 120 ms critical siren, 10s dual-burst imbalance chirp | Distinct audible diagnostics with single-click middle button mute |

---

## 🧩 System Architecture Block Diagram

```mermaid
graph TB
    subgraph Battery["3S Lithium Energy Storage (11.1V - 12.6V)"]
        C1["Cell 1 (+3.7V Nom)"]
        C2["Cell 2 (+7.4V Nom)"]
        C3["Cell 3 (+11.1V Nom)"]
        JST["JST-XH 4-Pin Balance Connector\n[Pin 1: GND | Pin 2: C1 | Pin 3: C2 | Pin 4: C3]"]
        C1 --- JST
        C2 --- JST
        C3 --- JST
    end

    subgraph AFE["Analog Front-End (AFE)"]
        ATT["Precision Attenuator Network\n0.1% Resistors: 10k/20k, 30k/15k, 47k/13k"]
        AMP["Active Rail-to-Rail Differential Op-Amp Buffers"]
        LPF["RC Anti-Aliasing Low-Pass Filters\n(fc = 1.59 kHz)"]
        JST ==> ATT ==> AMP ==> LPF
    end

    subgraph STM32["STM32F411CEU6 BlackPill (ARM Cortex-M4F @ 96 MHz)"]
        direction TB
        ADC["12-Bit SAR ADC (ADC1)\nPA0 (Ch0), PA1 (Ch1), PA2 (Ch2)\nt_sample = 40.0 µs"]
        DMA["DMA2 Stream 0\nCircular Continuous Mode\n192 Words in SRAM"]
        DSP["DSP & Calibration Engine\n- 64x Accumulation (+3 bits)\n- Scaled Integer Calibration\n- 40/60 IIR EMA Filter"]
        SCHED["SysTick Super-Loop Scheduler\n- 65ms UI Cadence\n- 20ms Button Debounce\n- Multi-phase Alarm Engine"]
        MEM_SRAM["128 KB SRAM\n- 13.65 KB Offscreen Framebuffer\n- Historical Voltage Vectors (152 cols)"]
        MEM_FLASH["512 KB Flash\nSector 7 (0x08060000)\nMagic: 0x5333424D"]

        LPF ==> ADC
        ADC --> DMA --> MEM_SRAM
        MEM_SRAM <--> DSP
        DSP --> SCHED
        SCHED <--> MEM_FLASH
    end

    subgraph Peripherals["Peripherals & User Interface"]
        LCD["ST7735 1.8\" SPI TFT (160 x 128)\nPB3 (SCK), PB5 (MOSI), PB7 (CS)\nPB6 (DC), PB4 (RST), PB9 (BL)"]
        BUZZ["5V Active Piezo Buzzer\nPB12 -> 2N2222 Driver"]
        KEYS["3x Navigation Push-Buttons\nPB13 (Left), PB14 (Mid), PB15 (Right)"]
        USB["Full-Speed USB 2.0 (12 Mbps)\nPA11 (D-), PA12 (D+)\nDrop-Frame Telemetry"]
    end

    SCHED ==>|High-Speed SPI Burst| LCD
    SCHED ==>|GPIO Drive| BUZZ
    KEYS ==>|Active-Low Inputs| SCHED
    SCHED ==>|Virtual COM Stream| USB
```

---

## 🖥️ Zero-Flicker LCD Dashboard UI Layout

The system utilizes an offscreen **13.65 KB RGB565 canvas ($152 \times 46 \times 2$ bytes)** rendered directly in internal SRAM and transmitted in a single high-speed SPI burst every 65 ms. 

```text
+-------------------------------------------------------------------------+
| [CARD 1: Status Bar]                                                    |
|  NORMAL                D  12 mV                   P 11.52V              |
|  (Green/Red Fault)     (Cell Delta Divergence)    (Total Pack Voltage)  |
+-------------------------------------------------------------------------+
| [CARD 2: Real-Time Cell Voltages & Gradient Fuel Gauges]                |
|  [||] C1  3.84V        [||] C2  3.83V        [||] C3  3.85V             |
|  [████████░░░░]        [████████░░░░]        [████████░░░░]             |
|  (Pink Accent)         (Amber Accent)        (Emerald Accent)           |
+-------------------------------------------------------------------------+
| [CARD 3: 152x46 Offscreen Oscilloscope Buffer - 9.88s Rolling History]  |
|  4.20V ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ──   |
|        ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~  |
|        ~~ C1 Trace (Pink)                                               |
|        ~~ C2 Trace (Amber)        [Scrolling Grid Line Moving Left]     |
|        ~~ C3 Trace (Emerald)                                            |
|  3.70V ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ── ──   |
+-------------------------------------------------------------------------+
| [CARD 4: Footer Navigation Bar]                                         |
|    [ < DEC ]                 [  MENU  ]                 [ INC > ]       |
+-------------------------------------------------------------------------+
```

---

## 🔌 Full Hardware Pinout & Wiring Diagram

### Pin Connection Matrix

```text
                       STM32F411CEU6 BlackPill
                        +───────────────────+
       (Cell 1 Tap) ──> | PA0           PB3 | ──> ST7735 SCK  (Display Clock)
       (Cell 2 Tap) ──> | PA1           PB4 | ──> ST7735 RST  (Display Reset)
  (Cell 3 / Pack V) ──> | PA2           PB5 | ──> ST7735 MOSI (Display Data)
                        | ...           PB6 | ──> ST7735 DC   (Data / Command)
            USB D- <──> | PA11          PB7 | ──> ST7735 CS   (Chip Select)
            USB D+ <──> | PA12          PB9 | ──> ST7735 BL   (Backlight Enable)
                        |              PB12 | ──> Buzzer Driver (Transistor Base)
          Left Key ───> | PB13         PB14 | <── Mid Key (Menu / Select / Mute)
         Right Key ───> | PB15          ... |
           +3.3V In <── | 3V3           GND | <── Common Ground Plane
                        +───────────────────+
```

| MCU Pin | Peripheral | Signal / Component | Level | Function |
|---|---|---|---|---|
| **PA0** | ADC1_IN0 | Cell 1 AFE Output | $0.0 - 2.8\,\text{V}$ Analog | Measures Cell 1 voltage |
| **PA1** | ADC1_IN1 | Cell 2 AFE Output | $0.0 - 2.8\,\text{V}$ Analog | Measures Cell 2 voltage |
| **PA2** | ADC1_IN2 | Cell 3 AFE Output | $0.0 - 2.8\,\text{V}$ Analog | Measures Cell 3 voltage (Pack total) |
| **PA11** | USB OTG FS | USB D- (via $22\,\Omega$) | $3.3\,\text{V}$ Differential | Virtual COM Port USB Telemetry |
| **PA12** | USB OTG FS | USB D+ (via $22\,\Omega$) | $3.3\,\text{V}$ Differential | Virtual COM Port USB Telemetry |
| **PB3** | SPI1_SCK | ST7735 `SCK` / `SCLK` | $3.3\,\text{V}$ Digital | Hardware display SPI clock |
| **PB4** | GPIO Out | ST7735 `RESET` / `RST` | $3.3\,\text{V}$ Digital | Display hardware reset line |
| **PB5** | SPI1_MOSI| ST7735 `SDA` / `MOSI` | $3.3\,\text{V}$ Digital | Display serial data input |
| **PB6** | GPIO Out | ST7735 `A0` / `DC` | $3.3\,\text{V}$ Digital | Data (HIGH) / Command (LOW) select |
| **PB7** | GPIO Out | ST7735 `CS` | $3.3\,\text{V}$ Digital | Display active-low chip select |
| **PB9** | GPIO Out | ST7735 `LED` / `BL` | $3.3\,\text{V}$ Digital | Display backlight enable |
| **PB12** | GPIO Out | Active Buzzer Base | $3.3\,\text{V}$ Logic | Drives 2N2222 NPN transistor gate |
| **PB13** | GPIO In | Left Button (`DEC`) | Active-Low ($0\,\text{V}$) | Internal Pull-Up, menu decrement |
| **PB14** | GPIO In | Middle Button (`MENU` / `MUTE`) | Active-Low ($0\,\text{V}$) | Internal Pull-Up, enter / mute / save |
| **PB15** | GPIO In | Right Button (`INC`) | Active-Low ($0\,\text{V}$) | Internal Pull-Up, menu increment |

---

## ⚡ Analog Front-End (AFE) Circuitry

The 3S balance tap delivers sequential potentials up to $12.60\,\text{V}$. Precision 0.1% resistor dividers scale each channel safely below the STM32 ADC reference voltage ($V_{\text{REF}} = 3.30\,\text{V}$):

```text
[JST Pin 2: Tap 1 (0-4.25V)]  ──[ 10k 0.1% ]──┬──[ 20k 0.1% ]── GND  --> [ 1k ]──┬──> PA0 (ADC1_IN0)
                                              │                                  │
                                                                             [ 100nF ]
                                                                                 │
                                                                                GND

[JST Pin 3: Tap 2 (0-8.50V)]  ──[ 30k 0.1% ]──┬──[ 15k 0.1% ]── GND  --> [ 1k ]──┬──> PA1 (ADC1_IN1)
                                              │                                  │
                                                                             [ 100nF ]
                                                                                 │
                                                                                GND

[JST Pin 4: Tap 3 (0-12.75V)] ──[ 47k 0.1% ]──┬──[ 13k 0.1% ]── GND  --> [ 1k ]──┬──> PA2 (ADC1_IN2)
                                              │                                  │
                                                                             [ 100nF ]
                                                                                 │
                                                                                GND

[JST Pin 1: Battery GND]      ─────────────────────────────────────────────────────────> COMMON SYSTEM GND
```

- **Anti-Aliasing Filter**: $f_c = \frac{1}{2\pi \cdot 1\,\text{k}\Omega \cdot 100\,\text{nF}} \approx 1.59\,\text{kHz}$, eliminating high-frequency motor ESC noise.
- **Sampling Settling Time**: Configured with `ADC_SAMPLETIME_480CYCLES` ($40.0\,\mu\text{s}$ per channel) to guarantee $< 0.5\,\text{LSB}$ settling error across the multiplexer.

---

## 🧠 Signal Processing & DSP Math Pipeline

```text
[ Raw 12-Bit Analog Samples from PA0, PA1, PA2 ]
                     │
                     ▼
  [ 64x Hardware Spatial Accumulation in DMA Buffer ]
  Summing 64 consecutive samples per channel:
  ENOB Increase: p = log4(64) = 3.0 Bits
  Effective Resolution: 12 bits + 3 bits = 15-Bit ENOB (0.100 mV/LSB)
                     │
                     ▼
  [ 32-Bit Scaled Integer Calibration (Zero Float Jitter) ]
  r[k] = ( (A[k] / 64) * 100000 / K[k] ) - 50 mV Op-Amp Bias Offset
  (K0 = 69690,  K1 = 69928,  K2 = 68643)
                     │
                     ▼
  [ Infinite Impulse Response (IIR) EMA Filter ]
  y[n] = ( 40 * x[n] + 60 * y[n - 1] ) / 100
  (Reaches 95% steady-state in ~390 ms; completely smooths motor ripple)
                     │
                     ▼
  [ Voltage Divergence (Delta-V) & Comparator Engine ]
  Delta-V = Max(C1, C2, C3) - Min(C1, C2, C3)
  - Normal: Delta-V < 60 mV (Quiet)
  - Warning: Delta-V > 60 mV (Dual-chirp cadence every 10s)
  - Critical: Cell < Low_V or Cell > High_V (Continuous 120ms siren)
                     │
                     ▼
  [ Zero-Flicker SRAM Framebuffer ] ---> [ High-Speed SPI Push to ST7735 ]
  [ Drop-Frame USB Telemetry Buffer ] --> [ Virtual COM Port Stream ]
```

---

## 🎛️ User Controls & On-Screen Configuration Menu

| Action | Control Gesture | Result |
|---|---|---|
| **Enter Settings Menu** | Short Press **MID** (`PB14`) | Switches from Dashboard to interactive parameter menu |
| **Toggle Parameter Edit** | Short Press **MID** (`PB14`) | Enters value adjustment mode (indicated by `*` icon) |
| **Adjust Value (+ / -)** | Short Press **LEFT** (`PB13`) / **RIGHT** (`PB15`) | Increments or decrements selected parameter in calibrated steps |
| **Save & Exit Menu** | Long Press **MID** (`PB14` $\ge 500\,\text{ms}$) or select `SAVE + EXIT` | Serializes configuration and writes to **Flash Sector 7 (`0x08060000`)** |
| **Mute Active Alarm** | Long Press **MID** (`PB14` $\ge 500\,\text{ms}$) while in Dashboard | Toggles alarm silence mode during active cell warning |

### Configurable Safety Thresholds

```text
+─────────────────────────────────────────────────────────────+
|  PARAMETER      DEFAULT VALUE    ADJUSTMENT RANGE    STEP   |
|─────────────────────────────────────────────────────────────|
|  LOW VOLT       3.20 V           2.80 V - 3.60 V     50 mV  |
|  HIGH VOLT      4.25 V           4.10 V - 4.35 V     20 mV  |
|  DELTA VOLT     60 mV            20 mV - 200 mV      10 mV  |
|  BUZZER         ON               ON / OFF            Toggle |
|  SAVE + EXIT    [SELECT]         Commits to Flash Sector 7  |
+─────────────────────────────────────────────────────────────+
```

---

## 📡 USB CDC Telemetry Streaming

The device enumerates as a standard USB Virtual COM Port (115200 baud, 8N1). Telemetry strings are pushed every 65 ms:

```text
C1:3.842V|C2:3.839V|C3:3.845V|Pack:11.52V|Conn:1
C1:3.841V|C2:3.839V|C3:3.844V|Pack:11.52V|Conn:1
C1:3.840V|C2:3.838V|C3:3.844V|Pack:11.52V|Conn:1
```

> [!IMPORTANT]
> **Anti-Lockup "Drop-Frame" Protocol**:
> Conventional ST HAL `CDC_Transmit_FS` routines enter infinite blocking loops if the host PC goes to sleep or crashes. The firmware incorporates an asynchronous drop-frame failsafe: if the host endpoint is unavailable, the telemetry frame is immediately dropped, ensuring critical battery protection loops are **never starved**.

---

## 📂 Repository File Structure

```text
lipo-cell-monitor/
├── lipo-cell-monitor.ioc           <-- Main STM32CubeMX Project Configuration File
├── main.c                          <-- Production Firmware Source Code (Root convenience)
├── src/
│   └── main.c                      <-- Formatted Embedded C Source Code
├── README.md                       <-- Visual Repository Landing Page
├── SYSTEM_DESIGN.md                <-- 11-Section Comprehensive Technical Specification
├── SYSTEM_DIAGRAM.md               <-- Full Architectural & State Machine Mermaid Diagrams
├── WIRING_DIAGRAM.md               <-- Master Pin-to-Pin Schematics & Electrical Guide
├── Smart_3S_BMS_Whitepaper_v7.pdf  <-- Official University Research Specification (Rev 7.0)
└── .gitignore                      <-- Embedded Build Artifact & IDE Ignore Rules
```

---

## 🛒 Bill of Materials (BOM)

| Item | Component Description | Recommended Model / Source | Qty |
|---|---|---|---|
| 1 | Microcontroller Board | STMicroelectronics STM32F411CEU6 (WeAct BlackPill V3.0+) | 1 |
| 2 | Display Module | ST7735 1.8" SPI TFT LCD (160 x 128) | 1 |
| 3 | Balance Cable & Socket | JST-XH 4-Pin 2.54mm Pitch Connector | 1 |
| 4 | Precision Resistors (0.1%) | 10k$\Omega$, 20k$\Omega$, 30k$\Omega$, 15k$\Omega$, 47k$\Omega$, 13k$\Omega$ | 1 ea |
| 5 | Filter Capacitors | 100nF Multi-Layer Ceramic (MLCC) | 3 |
| 6 | Transistor Driver | 2N2222 / 2N3904 / S8050 NPN BJT | 1 |
| 7 | Protection Diode | 1N4148 Fast Switching Flyback Diode | 1 |
| 8 | Acoustic Alarm | 5V Active Piezo Buzzer | 1 |
| 9 | Tactile Switches | 6x6mm Momentary Push Buttons | 3 |
| 10 | USB Connection | USB Type-C Cable | 1 |

---

## 🛠️ Getting Started & Build Instructions

1. **Clone the Repository**:
   ```bash
   git clone https://github.com/ssj1971/lipo-cell-monitor.git
   cd lipo-cell-monitor
   ```
2. **Open the Project**:
   - Double-click [`lipo-cell-monitor.ioc`](lipo-cell-monitor.ioc) in **STM32CubeMX** to inspect pinouts, clock tree, or generate IDE toolchains (STM32CubeIDE, Keil MDK-ARM, or Makefile).
3. **Compile & Flash**:
   - In STM32CubeIDE: Press `Ctrl + B` to build, and `F11` to debug/flash via ST-LINK or DFU.
4. **Connect Live Telemetry**:
   - Connect the USB Type-C cable to your PC and open any serial monitor (PuTTY, Arduino Serial Monitor, or TeraTerm) at **115200 baud**.

---

## 📜 Citation & Credits

- **Author**: Lead Systems Engineer, Department of Electrical & Electronic Engineering, United International University
- **Architecture Classification**: Mission-Critical Embedded Systems Engineering, High-Precision Energy Telemetry, and Active Protection
- **Document Reference**: `SPEC-3S-BMS-ARM96-REV7.0`

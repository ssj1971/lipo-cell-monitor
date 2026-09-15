# Full System Architecture Diagrams

## Smart 3S Series Lithium-Ion Active Diagnostic Monitor & Telemetry Engine

This document contains full architectural block diagrams, power distribution trees, signal processing pipelines, and state machine flows for the STM32F411-based 3S Active Diagnostic Monitor.

---

## 1. High-Level Hardware Architecture Diagram

```mermaid
graph TB
    subgraph BatterySystem["3S Lithium-Ion / LiPo Energy Pack (11.1V - 12.6V)"]
        CELL1["Cell 1 (+3.7V Nom)"]
        CELL2["Cell 2 (+7.4V Nom)"]
        CELL3["Cell 3 (+11.1V Nom)"]
        JST["JST-XH 4-Pin Balance Connector\n[Pin 1: GND | Pin 2: C1 | Pin 3: C2 | Pin 4: C3]"]
        CELL1 --- JST
        CELL2 --- JST
        CELL3 --- JST
    end

    subgraph AFE["Active Analog Front-End (AFE)"]
        DIVIDER["Precision Resistor Attenuator Network\n0.1% Tolerance Low-PPM Dividers"]
        OPAMP["Active Low-Impedance Differential Buffers\nRail-to-Rail Operational Amplifiers"]
        FILTER["RC Anti-Aliasing Low-Pass Filters\nfc ~ 1.5 kHz"]
        JST --> DIVIDER --> OPAMP --> FILTER
    end

    subgraph MCU["STM32F411CEU6 BlackPill (ARM Cortex-M4F @ 96 MHz)"]
        ADC["12-Bit SAR ADC (ADC1)\nPA0 (Ch0), PA1 (Ch1), PA2 (Ch2)\nt_sample = 40 µs (480 cycles)"]
        DMA["DMA2 Stream 0\nCircular Continuous Mode\n3 Ch x 64 = 192 Words"]
        SRAM["128 KB SRAM\n- 13.65 KB Offscreen Framebuffer\n- Circular ADC Buffers\n- Historical Curves (152 cols)"]
        CPU["ARM Cortex-M4F Core (96 MHz)\n- FPv4-SP FPU & DSP SIMD\n- 32-Bit Integer Scaling Engine\n- 40/60 IIR EMA Smoothing Filter\n- SysTick Window Scheduler"]
        FLASH["512 KB Flash Memory\nSector 7 (0x08060000)\nNon-Volatile Magic: 0x5333424D"]
        SPI["High-Speed SPI Driver\nPB3 (SCK), PB5 (MOSI)\nPB4 (RST), PB6 (DC), PB7 (CS)"]
        USB_CORE["USB 2.0 Full-Speed OTG Core\nPA11 (D-), PA12 (D+)\nVirtual COM Port Telemetry"]
        GPIO_CTRL["GPIO Output Drivers\nPB9 (Backlight PWM/EN)\nPB12 (Active Buzzer Base)"]
        GPIO_IN["GPIO Input Keypad\nPB13 (Left), PB14 (Mid), PB15 (Right)\nInternal Pull-Ups + 20ms Debounce"]

        FILTER --> ADC
        ADC --> DMA
        DMA --> SRAM
        SRAM <--> CPU
        CPU <--> FLASH
        CPU --> SPI
        CPU --> USB_CORE
        CPU --> GPIO_CTRL
        GPIO_IN --> CPU
    end

    subgraph DisplaySubsystem["Display & Visual Telemetry"]
        TFT["ST7735 1.8-inch TFT Display (160 x 128)\n- RGB565 High Dynamic Range\n- Offscreen Direct Push (Zero Flicker)\n- 15.38 FPS (65 ms Cadence)"]
        SPI --> TFT
        GPIO_CTRL -.->|PB9 BL Enable| TFT
    end

    subgraph AlarmSubsystem["Acoustic & Tactile Feedback"]
        BUZZER_TR["NPN Transistor Driver (2N2222/2N3904)\n+ 1k Base Resistor + Flyback Diode"]
        BUZZER["5V Active Piezo Buzzer\n- 20ms Non-Blocking Key Beep\n- 120ms Toggle Critical Siren\n- Dual Burst Imbalance Cadence"]
        GPIO_CTRL -->|PB12| BUZZER_TR --> BUZZER
    end

    subgraph InputSubsystem["Tactile Navigation Interface"]
        KEYS["3x Momentary Tactile Push Buttons\n[Left: DEC] [Mid: MENU/EDIT/MUTE] [Right: INC]"]
        KEYS --> GPIO_IN
    end

    subgraph HostSystem["External Host DAQ / Ground Station"]
        PC["Host PC / Flight Computer\n- Virtual COM Port (115200/FS USB)\n- Real-Time Live Telemetry Parsing\n- Drop-Frame Failsafe Protected"]
        USB_CORE <===>|USB Cable| PC
    end

    subgraph PowerTree["Power Regulation Network"]
        PWR_IN["Power Source\n(5V USB VBUS or 3S Battery Step-Down)"]
        REG_3V3["Ultra-Low Noise 3.3V LDO\n(Supplies STM32 VDD & Analog VDDA)"]
        PWR_IN --> REG_3V3
        REG_3V3 --> MCU
        PWR_IN --> DisplaySubsystem
        PWR_IN --> AlarmSubsystem
    end
```

---

## 2. Analog Acquisition & Signal Processing Dataflow

```mermaid
flowchart TD
    subgraph Acquisition["1. Acquisition (Continuous Hardware DMA)"]
        A1["3S Battery Balance Tap"] --> A2["AFE Attenuation & Op-Amp Buffer"]
        A2 --> A3["ADC1 Ingestion: PA0, PA1, PA2\nSampling Clock: 12 MHz\nSample Time: 480 cycles = 40.0 µs"]
        A3 --> A4["DMA2 Stream 0\n192-Word Circular Ring Buffer in SRAM"]
    end

    subgraph DSP["2. Digital Signal Processing (Every 65 ms Cadence)"]
        B1["Ingest DMA Ring Buffer\nSum 64 samples per channel\nGain = +3.0 Bits Resolution (15-bit ENOB)"]
        B2["32-Bit Integer Voltage Calibration\nSubtract 50 mV op-amp bias offset\nScaled by K0=69690, K1=69928, K2=68643"]
        B3["Infinite Impulse Response (IIR) EMA Filter\ny[n] = (40 * x[n] + 60 * y[n-1]) / 100\nEliminates ESC PWM ripple & 50/60 Hz hum"]
        B4["Aggregate Total Pack Voltage Computation\nPack_V = Cell_1 + Cell_2 + Cell_3"]
        B5["Differential Divergence Calculation\nDelta_V = Max(C1, C2, C3) - Min(C1, C2, C3)"]

        A4 --> B1 --> B2 --> B3 --> B4 --> B5
    end

    subgraph Decision["3. Comparator & Failsafe Logic"]
        C1{"All Cells < 500 mV?"}
        C2{"Cell < Low_V or Cell > High_V?"}
        C3{"Delta_V > Set_Delta_V?"}
        C4["Normal State"]

        B5 --> C1
        C1 -- Yes --> S_DISC["Set State: DISCONNECTED\nSilence Buzzer"]
        C1 -- No --> C2
        C2 -- Yes --> S_CRIT["Set State: CELL FAULT\nTrigger 120ms Rapid Siren"]
        C2 -- No --> C3
        C3 -- Yes --> S_IMB["Set State: IMBALANCE\nTrigger 10s Dual Chirp"]
        C3 -- No --> C4["Set State: NORMAL\nGreen Accents, Silence Buzzer"]
    end

    subgraph Output["4. Multi-Channel Output Engines"]
        D1["Offscreen Framebuffer Rasterization (13.65 KB)\n- Auto-scaled 0.5V Min Graph\n- Color-coded C1, C2, C3 Historical Vectors\n- Upper & Lower Voltage Labels"]
        D2["High-Speed SPI Display Push (15.38 FPS)\nZero-Flicker Viewport Stream to ST7735"]
        D3["USB CDC Telemetry Stream (Virtual COM)\nDrop-Frame Policy (Non-blocking discard if busy)"]
        
        S_DISC --> D1
        S_CRIT --> D1
        S_IMB --> D1
        C4 --> D1
        D1 --> D2
        B5 --> D3
    end
```

---

## 3. UI Navigation & Button State Machine

```mermaid
stateDiagram-v2
    [*] --> DASHBOARD_VIEW: Power On / Boot

    state DASHBOARD_VIEW {
        [*] --> RunningDashboard
        RunningDashboard: Real-time 15.38 FPS Graph & Text
        RunningDashboard: Shows C1, C2, C3, Total Pack, Delta-V
        RunningDashboard: Flashes Warning / Imbalance Banners
    }

    state SETTINGS_MENU {
        [*] --> NavigatingMenu
        NavigatingMenu: Cursor on parameter (LOW, HIGH, DELTA, BUZZ, SAVE)
        EditingParameter: Adjust active parameter value (+/- step)

        NavigatingMenu --> EditingParameter: Short Press Middle Button (PB14)
        EditingParameter --> NavigatingMenu: Short Press Middle Button (PB14)

        NavigatingMenu --> NavigatingMenu: Left (PB13) / Right (PB15) (Change Cursor)
        EditingParameter --> EditingParameter: Left (PB13) / Right (PB15) (Modify Value)
    }

    DASHBOARD_VIEW --> SETTINGS_MENU: Short Press Middle Button (PB14)
    DASHBOARD_VIEW --> DASHBOARD_VIEW: Long Press Middle Button (PB14 >= 500ms)\n[Toggle Alarm Mute]

    SETTINGS_MENU --> DASHBOARD_VIEW: Long Press Middle Button (PB14 >= 500ms)\n[Save to Flash Sector 7 & Return]
    SETTINGS_MENU --> DASHBOARD_VIEW: Select 'SAVE + EXIT' with Middle Button\n[Save to Flash Sector 7 & Return]
```

---

## 4. Acoustic Alarm Timing & Phasing Architecture

```mermaid
gantt
    title Acoustic Alert Sequencing & Phasing
    dateFormat X
    axisFormat %s ms

    section Critical Alarm (Continuous 120ms Toggle)
    Buzzer ON (120 ms)      :active, a1, 0, 120
    Buzzer OFF (120 ms)     :crit, a2, 120, 240
    Buzzer ON (120 ms)      :active, a3, 240, 360
    Buzzer OFF (120 ms)     :crit, a4, 360, 480

    section Imbalance Alarm (Periodic Dual Burst)
    Burst 1 ON (70 ms)      :active, b1, 0, 70
    Inter-Burst Gap (80 ms) :crit, b2, 70, 150
    Burst 2 ON (70 ms)      :active, b3, 150, 220
    Long Silence (9.78 s)   :done, b4, 220, 10000

    section Tactile Button Beep
    Key Press Beep (20 ms)  :active, c1, 0, 20
    Normal Execution        :done, c2, 20, 100
```

---

## 5. Memory Allocation & Flash Sector 7 Organization

```mermaid
classDiagram
    class STM32F411_Memory_Map {
        +0x08000000 Flash Sector 0 (16 KB) - Boot & Vector Table
        +0x08004000 Flash Sector 1-5 (368 KB) - Application Firmware
        +0x08060000 Flash Sector 7 (128 KB) - Persistent Non-Volatile Config
        +0x20000000 SRAM (128 KB) - Execution Memory
    }

    class Flash_Sector_7_Storage {
        +uint32_t magic = 0x5333424D ("S3BM")
        +uint32_t low_v_mv (Default: 3200 mV)
        +uint32_t high_v_mv (Default: 4250 mV)
        +uint32_t delta_v_mv (Default: 60 mV)
        +uint32_t buzzer_en (Default: 1)
    }

    class SRAM_RAM_Allocation {
        +uint16_t graph_buf[152 x 46] : 13.65 KB (Offscreen Framebuffer)
        +uint16_t adc_buffer[3 x 64] : 0.38 KB (DMA Ring Buffer)
        +uint16_t hist_c1/c2/c3[152] : 0.91 KB (Time-Series History)
        +Stack & Heap : ~4.0 KB
        +Free Available SRAM : ~109 KB (>85% Available)
    }

    STM32F411_Memory_Map --> Flash_Sector_7_Storage
    STM32F411_Memory_Map --> SRAM_RAM_Allocation
```

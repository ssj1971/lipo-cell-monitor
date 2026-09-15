# Complete Pin-to-Pin Wiring Diagram & Hardware Interconnection Guide

## Smart 3S Series Lithium-Ion Active Diagnostic Monitor & Telemetry Engine

**Silicon**: STMicroelectronics STM32F411CEU6 (WeAct BlackPill V3.0 / V3.1)  
**Display**: ST7735 1.8" Color TFT LCD SPI Module (160 x 128)  
**Battery Target**: 3S LiPo / Li-Ion (11.1V Nominal, 12.6V Max)  
**Acoustic Alarm**: 5V Active Magnetic Piezo Buzzer  
**Input Interface**: 3x Tactile Push Buttons (Active-Low)  

---

## 1. Master MCU Pin Interconnection Matrix

The following table details all hardware connections between the STM32F411 microcontroller and peripheral subsystems.

| MCU Pin | STM32 Alternate Function | Subsystem | Signal Name | Connected Component & Pin | Signal Level | Functional Objective |
|---|---|---|---|---|---|---|
| **PA0** | ADC1_IN0 | Analog Front-End | `ADC_CELL_1` | AFE Output Ch 0 (Cell 1 Tap) | $0.0\,\text{V} - 3.0\,\text{V}$ Analog | Primary Cell 1 conversion channel |
| **PA1** | ADC1_IN1 | Analog Front-End | `ADC_CELL_2` | AFE Output Ch 1 (Cell 2 Tap) | $0.0\,\text{V} - 3.0\,\text{V}$ Analog | Primary Cell 2 conversion channel |
| **PA2** | ADC1_IN2 | Analog Front-End | `ADC_CELL_3` | AFE Output Ch 2 (Cell 3 Tap) | $0.0\,\text{V} - 3.0\,\text{V}$ Analog | Primary Cell 3 conversion channel |
| **PA11** | OTG_FS_DM | USB Telemetry | `USB_D_MINUS` | USB Connector D- Line | $3.3\,\text{V}$ Differential | Virtual COM Port USB Telemetry |
| **PA12** | OTG_FS_DP | USB Telemetry | `USB_D_PLUS` | USB Connector D+ Line | $3.3\,\text{V}$ Differential | Virtual COM Port USB Telemetry |
| **PB3** | GPIO_Output (SPI1_SCK) | Display SPI | `TFT_SCLK` | ST7735 Pin: `SCK` / `SCLK` / `CLK` | $3.3\,\text{V}$ High-Speed CMOS | Hardware display serial clock line |
| **PB4** | GPIO_Output | Display Control | `TFT_RST` | ST7735 Pin: `RESET` / `RST` | $3.3\,\text{V}$ CMOS (Active Low) | Display hardware reset line |
| **PB5** | GPIO_Output (SPI1_MOSI)| Display SPI | `TFT_MOSI` | ST7735 Pin: `SDA` / `DIN` / `MOSI` | $3.3\,\text{V}$ High-Speed CMOS | Display serial data input |
| **PB6** | GPIO_Output | Display Control | `TFT_DC` | ST7735 Pin: `A0` / `DC` | $3.3\,\text{V}$ CMOS | Data (HIGH) / Command (LOW) toggle |
| **PB7** | GPIO_Output | Display Control | `TFT_CS` | ST7735 Pin: `CS` | $3.3\,\text{V}$ CMOS (Active Low) | Display chip select enable line |
| **PB9** | GPIO_Output | Display Backlight | `TFT_BL` | ST7735 Pin: `LED` / `BL` | $3.3\,\text{V}$ CMOS (Active High) | Backlight driver transistor enable |
| **PB12** | GPIO_Output | Acoustic Alarm | `BUZZER_CTRL` | Transistor Base (via $1\,\text{k}\Omega$) | $3.3\,\text{V}$ Logic | Active Buzzer ON/OFF driver gate |
| **PB13** | GPIO_Input (Pull-Up) | Tactile Keypad | `BTN_LEFT` | Momentary Tactile Switch (Left) | Active-Low ($0\,\text{V}$ when pressed) | Menu Decrement / Left Navigation |
| **PB14** | GPIO_Input (Pull-Up) | Tactile Keypad | `BTN_MID` | Momentary Tactile Switch (Mid) | Active-Low ($0\,\text{V}$ when pressed) | Menu Enter / Parameter Edit / Mute |
| **PB15** | GPIO_Input (Pull-Up) | Tactile Keypad | `BTN_RIGHT` | Momentary Tactile Switch (Right)| Active-Low ($0\,\text{V}$ when pressed) | Menu Increment / Right Navigation |
| **3V3** | Power Output / Rail | Power Grid | `+3V3` | Display VDD, STM32 VDD/VDDA | $+3.3\,\text{V}$ Regulated DC | Microcontroller & Logic power rail |
| **5V** | Power Input / Rail | Power Grid | `+5V` | Active Buzzer VCC, Display LED | $+5.0\,\text{V}$ DC (USB / Buck) | Peripheral high-drive rail |
| **GND** | Ground Plane | Ground Grid | `GND` | Common Star Ground Plane | $0\,\text{V}$ Ground Reference | Common ground reference plane |

---

## 2. JST-XH 3S Balance Connector Pinout & Tap Wiring

The 3S balance tap delivers sequential individual cell access along the battery string.

```
       JST-XH 4-Pin Receptacle (Top View - Looking into Pin Openings)
                 +-------------------------------+
                 |  [1]     [2]     [3]     [4]  |
                 +---+-------+-------+-------+---+
                     |       |       |       |
                    GND     TAP1    TAP2    TAP3
                    (B-)   (C1+)   (C2+)   (C3+)
```

| Balance Pin | Wire Color (Typical) | Battery Interconnection | Absolute Potential to GND (Nominal) | Absolute Potential to GND (Full Charge) |
|---|---|---|---|---|
| **Pin 1** | Black | Battery Negative (`B-`) | $0.00\,\text{V}$ (System Ground Reference) | $0.00\,\text{V}$ |
| **Pin 2** | White / Blue | Cell 1 Positive (`C1+` / `C2-`) | $+3.70\,\text{V}$ | $+4.20\,\text{V} - 4.25\,\text{V}$ |
| **Pin 3** | Yellow | Cell 2 Positive (`C2+` / `C3-`) | $+7.40\,\text{V}$ | $+8.40\,\text{V} - 8.50\,\text{V}$ |
| **Pin 4** | Red | Cell 3 Positive (`C3+` / `B+`) | $+11.10\,\text{V}$ (Pack Total) | $+12.60\,\text{V} - 12.75\,\text{V}$ |

---

## 3. Analog Front-End (AFE) Schematic & Divider Topology

Because the STM32F411 internal ADC operates with a reference voltage of $V_{\text{DDA}} = 3.30\,\text{V}$, input voltages exceeding $3.3\,\text{V}$ will destroy the microcontroller. The AFE scales all three taps into the safe linear range of $0.0\,\text{V} - 2.8\,\text{V}$.

### 3.1 Precision Attenuation & Buffer Schematic

```
                                  ANALOG FRONT-END (CHANNELS 1, 2, 3)
   ================================================================================================

   [JST Pin 2: Tap 1 (0 to 4.25V)]
              │
              ├──[ R1: 10k 0.1% ]──┬──[ R2: 20k 0.1% ]── GND   (Division Ratio = 20k/30k = 0.667)
                                   │                           Max Vout = 4.25V * 0.667 = 2.83V
                                   ├──[ Rf: 1k ]──┬──────────> PA0 (ADC1_IN0)
                                                  │
                                               [ Cf: 100nF ]
                                                  │
                                                 GND

   [JST Pin 3: Tap 2 (0 to 8.50V)]
              │
              ├──[ R3: 30k 0.1% ]──┬──[ R4: 15k 0.1% ]── GND   (Division Ratio = 15k/45k = 0.333)
                                   │                           Max Vout = 8.50V * 0.333 = 2.83V
                                   ├──[ Rf: 1k ]──┬──────────> PA1 (ADC1_IN1)
                                                  │
                                               [ Cf: 100nF ]
                                                  │
                                                 GND

   [JST Pin 4: Tap 3 (0 to 12.75V)]
              │
              ├──[ R5: 47k 0.1% ]──┬──[ R6: 13k 0.1% ]── GND   (Division Ratio = 13k/60k = 0.217)
                                   │                           Max Vout = 12.75V * 0.217 = 2.77V
                                   ├──[ Rf: 1k ]──┬──────────> PA2 (ADC1_IN2)
                                                  │
                                               [ Cf: 100nF ]
                                                  │
                                                 GND

   [JST Pin 1: B- / GND]
              │
              └──────────────────────────────────────────────> COMMON SYSTEM GND PLANE
```

### 3.2 Anti-Aliasing Filter Cutoff

Each channel includes a low-pass $RC$ filter with $R_f = 1\,\text{k}\Omega$ and $C_f = 100\,\text{nF}$:

$$f_c = \frac{1}{2 \pi \cdot R_f \cdot C_f} = \frac{1}{2 \pi \cdot 1000\,\Omega \cdot 100 \times 10^{-9}\,\text{F}} \approx 1.59\,\text{kHz}$$

This filter completely attenuates high-frequency switching noise from Electronic Speed Controllers (ESCs, typically 16 kHz – 48 kHz PWM) and DC-DC converters without introducing phase delay at the 15.38 FPS UI sampling rate.

### 3.3 Active Differential Op-Amp Option (Whitepaper Rev 7.0)

For environments with heavy motor currents where ground offsets can distort passive dividers, an active quad rail-to-rail op-amp (such as the **MCP6004** or **TLV2374**) is configured as three unity-gain difference amplifiers to measure cell-to-cell differences directly. The firmware calibration parameters:
- `VOLTAGE_OFFSET_MV = 50` ($50\,\text{mV}$ op-amp input bias offset).
- Calibration scalars $K_0 = 69690, K_1 = 69928, K_2 = 68643$.

---

## 4. ST7735 1.8" SPI TFT Display Wiring

The ST7735 is an 8-pin SPI TFT display. Fast direct register writes on `GPIOB->BSRR` achieve full-speed screen flushes.

```
       +---------------------------------------------+
       |           ST7735 1.8" SPI TFT DISPLAY       |
       |                   (160 x 128)               |
       +---------------------------------------------+
       | [1] VCC  ──> +3.3V / +5V (Module LDO In)    |
       | [2] GND  ──> Common Ground (GND)            |
       | [3] CS   ──> STM32 PB7                      |
       | [4] RST  ──> STM32 PB4                      |
       | [5] A0/DC──> STM32 PB6                      |
       | [6] SDA  ──> STM32 PB5 (SPI1 MOSI)          |
       | [7] SCK  ──> STM32 PB3 (SPI1 SCK)           |
       | [8] LED  ──> STM32 PB9 (Backlight Enable)   |
       +---------------------------------------------+
```

> [!TIP]
> **Backlight Control (PB9)**:
> If the display's `LED` pin draws more than 15 mA, do not drive it directly from the STM32 GPIO. Route `PB9` through a 1k resistor to the base of a small NPN transistor (e.g., 2N3904) switching the `LED` cathode to GND, with an anode series resistor ($10\,\Omega - 33\,\Omega$) connected to $+5\text{V}$ or $+3.3\text{V}$.

---

## 5. Tactile Push Button Navigation Keypad

Three momentary tactile push buttons provide full interactive navigation and threshold configuration. The firmware enables internal weak pull-up resistors on `PB13`, `PB14`, and `PB15` (`GPIO_PULLUP`).

```
                    PUSH BUTTON INPUT CIRCUIT
   ===========================================================

       +3.3V (Internal MCU Pull-Up ~40k)
         │
    PB13 ├───┐
             │   Left Button (DEC / PREV)
             o   [SW1]
              \  
             o
             │
            GND

       +3.3V (Internal MCU Pull-Up ~40k)
         │
    PB14 ├───┐
             │   Middle Button (MENU / EDIT / MUTE / SAVE)
             o   [SW2]
              \  
             o
             │
            GND

       +3.3V (Internal MCU Pull-Up ~40k)
         │
    PB15 ├───┐
             │   Right Button (INC / NEXT)
             o   [SW3]
              \  
             o
             │
            GND
```

*Note: Optional 100 nF ceramic capacitors across each switch to ground provide hardware ESD protection and supplementary analog debounce.*

---

## 6. Acoustic Alarm Piezo Buzzer Circuit

Because microcontrollers cannot source the $30\,\text{mA} - 50\,\text{mA}$ current required by an electromagnetic buzzer, a low-side NPN BJT driver is required:

```
                  ACTIVE PIEZO BUZZER DRIVER CIRCUIT
   ==================================================================

                           +5V Rail
                              │
                              ├───┐
                              │   │
                             [+]  │
                           [BUZZER] [D1: 1N4148 Flyback Diode]
                             [-]  │ (Cathode to +5V, Anode to Collector)
                              │   │
                              ├───┘
                              │
                           Collector
                          c
             1k Resistor  b  Q1: 2N2222 / 2N3904 / S8050 NPN
    PB12 ────[ 1000 Ω ]───┤
                          e  Emitter
                              │
                             GND
```

- **PB12 = HIGH ($3.3\,\text{V}$)**: Base current saturates $Q_1$, pulling collector to $\approx 0.2\,\text{V}$, turning ON the buzzer.
- **PB12 = LOW ($0.0\,\text{V}$)**: Transistor turns OFF, silencing the buzzer.
- **Flyback Diode ($D_1$)**: Prevents inductive flyback spikes from destroying the switching transistor.

---

## 7. USB Full-Speed Telemetry Port

The STM32F411 incorporates an on-chip Full-Speed USB PHY.

```
       STM32F411 Pin              USB Receptacle (Type-C / Micro-B)
       ─────────────              ─────────────────────────────────
       PA11 ────────[ 22 Ω ]───── USB D- (Data Minus)
       PA12 ────────[ 22 Ω ]───── USB D+ (Data Plus)
       GND  ───────────────────── USB GND (Shield & Ground)
```

*The $22\,\Omega$ series resistors match transmission line impedance and suppress ringing.*

---

## 8. Grounding Strategy & Power Decoupling Guidelines

To maintain **$\pm 4\,\text{mV}$ absolute voltage accuracy** and prevent digital switching noise from corrupting ADC readings:

1. **Star Ground Topology**:
   - Establish a central ground point near the negative terminal of the 3S balance tap (`JST Pin 1`).
   - Separate the high-current return paths of the buzzer ($50\,\text{mA}$) and display backlight ($30\,\text{mA}$) from the sensitive analog ground return of the AFE resistor network.
2. **Decoupling Capacitors**:
   - Place a $10\,\mu\text{F}$ tantalum or low-ESR ceramic capacitor in parallel with a $100\,\text{nF}$ multi-layer ceramic capacitor (MLCC) directly across the STM32 $V_{\text{DD}}$ and $V_{\text{DDA}}$ pins.
   - Ground planes must be continuous on the bottom layer of the PCB to minimize parasitic loop inductance.

<p align="center">
  <img src="./docs/hero_banner.svg" alt="STM32 Smart Battery Monitor & Analyzer" width="100%" />
</p>

<p align="center">
  <img alt="MCU" src="https://img.shields.io/badge/MCU-STM32F411CEU6%20%40%2096MHz-1f6feb?style=flat-square" />
  <img alt="Display" src="https://img.shields.io/badge/Display-ST7735%20160x128%20SPI1-0ea5e9?style=flat-square" />
  <img alt="Firmware" src="https://img.shields.io/badge/Firmware-47%20KB%20Pure%20CMSIS-22c55e?style=flat-square" />
  <img alt="Packs" src="https://img.shields.io/badge/Cells-1S%E2%80%933S%20Li--ion%20%7C%20LiPo-f59e0b?style=flat-square" />
  <img alt="License" src="https://img.shields.io/badge/License-MIT-64748b?style=flat-square" />
</p>

> Dual-mode **3S balance cell monitor**, **constant-current electronic load**, and **6-point DC-IR analyzer** on an STM32F411 Black Pill — featuring dual-battery auto-detection, Dark/White UI themes, auto PWM cooling, 6 saved Flash profiles, 5-run curve history, and zero-flicker atomic rendering.

---

## Hardware Build

<table>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/photos/02_board_top_1s_load.jpg" alt="Full Board Top View - 1S Load Running" width="100%" /><br />
      <sub><strong>Complete Perfboard Build (White Theme)</strong> — 1S load at 1.49 A (5.6 W, fan 64%, IR 72 mΩ)</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/photos/01_dual_batt_bench.jpg" alt="Dual-Battery Bench Setup" width="100%" /><br />
      <sub><strong>Dual-Battery Mode (<code>2-BATT</code>)</strong> — powered via 3S JST, testing external pack (<code>BAL:OFF</code>)</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/photos/04_result_curve_1s_dark.jpg" alt="1S Discharge Result Curve" width="100%" /><br />
      <sub><strong>Saved Result Curve (1S, Dark Theme)</strong> — 2243 mAh · 7.83 Wh · 94 mΩ @ 2.0 A</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/photos/03_result_curve_multi.jpg" alt="Multi-Cell Discharge Result Curve" width="100%" /><br />
      <sub><strong>Saved Result Curve (12.3 → 9.3 V)</strong> — 2534 mAh · 28.20 Wh · 168 mΩ @ 1.0 A</sub>
    </td>
  </tr>
  <tr>
    <td colspan="2" align="center">
      <img src="./docs/photos/05_perfboard_solder_side.jpg" alt="Perfboard Solder Side Routing" width="68%" /><br />
      <sub><strong>Underside Solder Routing</strong> — high-current power buses &amp; clean point-to-point tracks</sub>
    </td>
  </tr>
</table>

---

## System Architecture

<p align="center">
  <img src="./docs/system_architecture.svg" alt="System Architecture" width="100%" />
</p>

| Spec | Value |
| --- | --- |
| **MCU** | STM32F411CEU6 (ARM Cortex-M4F, 96 MHz, 512 KB Flash, 128 KB SRAM) |
| **Supported Packs** | 1S–3S Li-ion & LiPo (`1S: 2.0 A` · `2S: 1.5 A` · `3S: 1.0 A` default load; 2.8 A / 20 W OVP) |
| **Acquisition** | 12-bit `ADC1`, 64–96× oversampling, dummy mux read, EMA smoothing |
| **DC-IR Engine** | 6-point pulse sweep (`0.3–3.0 A`, median-of-3) + 1-min background refresh |
| **Dual-Battery Mode** | Auto-detects `|V_jst − V_main| > 10%` → powers from JST, tests main DUT (`BAL:OFF`) |
| **Persistence** | Flash Sector 6: 6 profiles (`Li-ion/LiPo × 1S–3S`) · Sector 7: last 5 runs + 48-pt curve |
| **Display & Themes** | 1.8" ST7735 (`SPI1` 12 MHz, pipelined TXE), Dark & White themes, 3s invisible recovery |
| **Audio & Status LED** | `TIM4` buzzer (`0–100%`, `5–250 ms`, warble alarms, 5-beep end) · `PC13` `TIM3` 20 kHz LED |

---

## UI Screens

<p align="center">
  <img src="./docs/ui_screens.svg" alt="UI Screen Gallery" width="100%" />
</p>

---

## Controls & Navigation

<p align="center">
  <img src="./docs/navigation_flow.svg" alt="Navigation Flow" width="100%" />
</p>

---

## Complete Wiring Schematic

<p align="center">
  <a href="./docs/wiring_diagram.html">
    <img src="./docs/wiring_diagram.png" alt="Complete Wiring Diagram" width="100%" />
  </a>
</p>

<p align="center">
  <a href="./docs/wiring_diagram.html"><strong>Open Interactive Layer-Filter Schematic (<code>docs/wiring_diagram.html</code>)</strong></a>
</p>

### STM32F411CEU6 Pin Map

| Pin | Peripheral | Function |
| --- | --- | --- |
| `PA0`–`PA2` | `ADC1_IN0..2` | 3S cell voltages via LM324N subtractors (`Rin=10kΩ`, `Rf=5.6kΩ`, `1kΩ` + `3.3V` Zener) |
| `PA4` | `ADC1_IN4` | Main load terminal voltage (`56kΩ / 10kΩ` divider + `10kΩ` series + `3.3V` Zener) |
| `PA5` | `ADC1_IN5` | Load shunt current (`1Ω 5W–10W` shunt + `10kΩ` series + `3.3V` Zener) |
| `PA8` | `TIM1_CH1` | Fan PWM (`100 Hz`) → `470Ω` → `2N2222` NPN + `1N4007` flyback |
| `PA11` / `PA12` | USB FS | Onboard USB-C kept free |
| `PA15` | `TIM2_CH1` | Current setpoint PWM (`96 kHz`) → `10kΩ + 100nF` RC → `LM358P` Pin 3 |
| `PB3` / `PB5` | `SPI1` (12 MHz) | ST7735 `SCK` / `MOSI` (`PB4` RST · `PB6` DC · `PB7` CS · `PB9` BL) |
| `PB12` | `TIM4` SW PWM | Active buzzer (`333 Hz` volume PWM / `30–90 Hz` warbles) |
| `PB13`–`PB15` | GPIO Pull-Up | Left / Middle / Right push buttons (active LOW) |
| `PC13` | `TIM3` 20 kHz | Onboard status LED (sigma-delta PWM, active LOW) |

<details>
<summary><strong>Bill of Materials (BOM)</strong></summary>

| Subsystem | Parts |
| --- | --- |
| **Core & UI** | STM32F411CEU6 Black Pill · 1.8" ST7735 TFT (160×128 SPI) · 3× tactile buttons · active buzzer |
| **3S Monitor AFE** | LM324N (DIP-14) · 6× `10kΩ` (1%) · 6× `5.6kΩ` (1%) · 3× `1kΩ` · 3× `3.3V` Zener · `100nF` · JST-XH 4-pin |
| **Electronic Load** | LM358P (DIP-8, `+9V`) · IRLZ24N N-MOSFET + heatsink · `1Ω` 5W–10W shunt · `1kΩ` · `100Ω` · `10kΩ` · `1nF` · `100nF` |
| **Sense & Fan** | `56kΩ` · 3× `10kΩ` · 2× `3.3V` Zener · `2N2222` NPN · `1N4007` diode · `470Ω` · 9V/12V cooling fan |

</details>

---

## SOC % & Auto Cooling Fan Curves

<p align="center">
  <img src="./docs/soc_and_fan_curves.svg" alt="SOC and Fan Curves" width="100%" />
</p>

| Li-ion Uniform Scale | 0% | 10% | 20% | 30% | 40% | **50%** | 60% | 70% | 80% | 90% | 100% |
| --- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |
| **Cell Voltage (V)** | 2.80 | 2.96 | 3.12 | 3.28 | 3.44 | **3.60** | 3.72 | 3.84 | 3.96 | 4.08 | 4.20 |

<sub>LiPo uses a resting OCV curve spanning `3.40 V (0%)` to `4.20 V (100%)`. Auto fan kicks in at `2 W` (35% floor, 250 ms kick), scales linearly to `100%` at `10 W+`, turns off below `1.7 W`, and runs at `100%` during DC-IR sweeps (+3 s cool-down).</sub>

---

## Build & Flash

**Flash prebuilt firmware (`46.95 KB`):**
```bash
STM32_Programmer_CLI -c port=SWD -w firmware/battery_system_final.bin 0x08000000 -v -rst
```

**Build from source (`arm-none-eabi-gcc` + STM32CubeF4 CMSIS headers):**
```bash
make CMSIS_CORE=/path/to/CMSIS/Include CMSIS_DEV=/path/to/Device/ST/STM32F4xx/Include
```

<sub>Flash layout: Sectors `0–2` = Firmware · Sector `6` (`0x08040000`) = Saved profiles & settings · Sector `7` (`0x08060000`) = Last 5 test curves.</sub>

---

## Repository Layout

```text
├── docs/
│   ├── photos/                   # Real hardware build & live UI photos
│   ├── hero_banner.svg           # Header banner
│   ├── system_architecture.svg   # Hardware & firmware block diagram
│   ├── ui_screens.svg            # Dark & White theme screen mockups
│   ├── navigation_flow.svg       # Button state machine
│   ├── soc_and_fan_curves.svg    # Li-ion/LiPo SOC & auto fan PWM curves
│   ├── wiring_diagram.png        # High-DPI combined schematic render
│   └── wiring_diagram.html       # Interactive layer-filter schematic
├── firmware/
│   └── battery_system_final.bin  # Ready-to-flash binary (48,072 bytes)
├── src/
│   ├── main.c                    # Full dual-mode firmware (pure CMSIS)
│   ├── crisp_fonts.h             # Sharp 1-bit UI font glyphs
│   ├── hw_test_main.c            # Standalone hardware bring-up test
│   ├── system_stm32f4xx.c        # System clock setup (96 MHz)
│   └── startup_stm32f411ceux.s   # Vector table & reset handler
├── STM32F411CEUX_FLASH.ld        # Linker script
└── Makefile                      # Portable GCC build script
```

## License

MIT — open hardware & firmware.

/**
  ******************************************************************************
  * @file    main.c
  * @brief   Full-System Hardware Diagnostic & Self-Test Firmware
  *          STM32F411CEU6 ("Black Pill", 96 MHz, Pure CMSIS Register)
  *
  * Pinout (Matches User's Exact Wiring):
  *   PA0-PA3 : Existing 4S/3S Cell Monitor ADC (ADC1_IN0..IN3)
  *   PA4     : Load Voltage Divider 56k/10k    (ADC1_IN4)
  *   PA5     : Load Current 1-ohm Shunt        (ADC1_IN5)
  *   PA8     : Cooling Fan PWM 25 kHz          (TIM1_CH1, AF1)
  *   PA15    : Op-Amp Current-Set PWM 96 kHz   (TIM2_CH1, AF1)
  *   PB3/PB5 : ST7735 TFT SPI1 SCK / MOSI      (12 MHz, AF5)
  *   PB4/6/7/9: ST7735 RST / DC / CS / BL
  *   PB12    : Active Buzzer
  *   PB13-15 : Buttons Left (<) / Mid (SEL) / Right (>)
  *   PC13    : Onboard Blue Heartbeat LED (Active Low)
  ******************************************************************************
  */

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdio.h>

/* Calibration & Limits (3S Mode: C1-C3 on PA0-PA2) */
#define NUM_CELLS           3
#define OVERSAMPLES         64
#define CAL_DIV_C1          69690UL
#define CAL_DIV_C2          69928UL
#define CAL_DIV_C3          68643UL
#define VOLTAGE_OFFSET_MV   50

#define VREF_MV             3300UL
#define DIV_TOP_K           56UL
#define DIV_BOT_K           10UL

#define I_SET_MAX_MA        1500UL
#define I_SET_STEP_MA       50UL
#define I_SAFETY_TRIP_MA    1850UL
#define P_SAFETY_TRIP_MW    18000UL

/* Display Dimensions */
#define TFT_WIDTH           160
#define TFT_HEIGHT          128

/* GPIOB Macros */
#define TFT_RST_HIGH()      (GPIOB->BSRR = (1U << 4))
#define TFT_RST_LOW()       (GPIOB->BSRR = (1U << (4 + 16)))
#define TFT_DC_HIGH()       (GPIOB->BSRR = (1U << 6))
#define TFT_DC_LOW()        (GPIOB->BSRR = (1U << (6 + 16)))
#define TFT_CS_HIGH()       (GPIOB->BSRR = (1U << 7))
#define TFT_CS_LOW()        (GPIOB->BSRR = (1U << (7 + 16)))
#define TFT_BL_HIGH()       (GPIOB->BSRR = (1U << 9))
#define BUZZER_ON()         (GPIOB->BSRR = (1U << 12))
#define BUZZER_OFF()        (GPIOB->BSRR = (1U << (12 + 16)))
#define LED_TOGGLE()        (GPIOC->ODR ^= (1U << 13))

#define BTN_LEFT()          (!(GPIOB->IDR & (1U << 13)))
#define BTN_MID()           (!(GPIOB->IDR & (1U << 14)))
#define BTN_RIGHT()         (!(GPIOB->IDR & (1U << 15)))

/* RGB565 Palette (Ubuntu Dark-Slate) */
#define C_BG                0x18E3
#define C_PANEL             0x2124
#define C_SEL               0x31A6
#define C_GRID              0x39E7
#define C_TEXT              0xE73C
#define C_WHITE             0xFFFF
#define C_ORANGE            0xFD20
#define C_GREEN             0xAFE5
#define C_CYAN              0x07FF
#define C_BLUE              0x3DFF
#define C_RED               0xF800
#define C_GRAY              0x8410

/* ASCII 32..90 5x7 Font */
static const uint8_t font5x7[][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
  {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x7F,0x20,0x18,0x20,0x7F},
  {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

/* Global State */
static volatile uint32_t uwTick = 0;

static uint32_t i_set_ma      = 0;     /* 0..1500 mA (SAFE at boot) */
static uint8_t  fan_pct       = 0;     /* 0..100 % */
static uint8_t  fan_freq_idx  = 1;     /* 0=30Hz, 1=100Hz (default), 2=500Hz, 3=2kHz, 4=24kHz */
static uint8_t  sel_row       = 0;     /* 0=I_SET, 1=FAN, 2=FFREQ, 3=BUZZ */
static uint8_t  safety_trip   = 0;
static uint32_t beep_until_ms = 0;

static const uint16_t fan_psc_tbl[5]  = { 3199, 959, 191, 47, 3 };
static const char    *fan_freq_lbl[5] = { " 30HZ", "100HZ", "500HZ", " 2KHZ", "24KHZ" };

static uint32_t last_btn_ms   = 0;
static uint32_t mid_down_ms   = 0;
static uint8_t  mid_long_done = 0;

static char buf[36];

void SysTick_Handler(void) {
  uwTick++;
}

static void delay_ms(uint32_t ms) {
  uint32_t start = uwTick;
  while ((uwTick - start) < ms) {}
}

static void trigger_beep(uint32_t ms) {
  BUZZER_ON();
  beep_until_ms = uwTick + ms;
}

/* 25 MHz HSE -> 96 MHz SYSCLK, 48 MHz APB1 (96 MHz TIM), 96 MHz APB2 */
static void clock_init(void) {
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  PWR->CR |= PWR_CR_VOS; /* Scale 1 */

  RCC->CR |= RCC_CR_HSEON;
  uint32_t timeout = 500000;
  while (!(RCC->CR & RCC_CR_HSERDY) && --timeout) {}

  FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_3WS;

  if (RCC->CR & RCC_CR_HSERDY) {
    /* HSE = 25 MHz -> PLLM=25, PLLN=192, PLLP=/2 (96 MHz), PLLQ=4 (48 MHz) */
    RCC->PLLCFGR = (25U << 0) | (192U << 6) | (0U << 16) | RCC_PLLCFGR_PLLSRC_HSE | (4U << 24);
  } else {
    /* Fallback: HSI = 16 MHz -> PLLM=16, PLLN=192, PLLP=/2 (96 MHz) */
    RCC->PLLCFGR = (16U << 0) | (192U << 6) | (0U << 16) | (4U << 24);
  }

  RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {}

  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

  SystemCoreClock = 96000000UL;
  SysTick_Config(SystemCoreClock / 1000UL);
}

static void gpio_init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;

  /* PA0..PA2 (3S cells) + PA4 (Load V) + PA5 (Load I): Analog ADC inputs */
  GPIOA->MODER |= (3U<<0)|(3U<<2)|(3U<<4)|(3U<<8)|(3U<<10);
  GPIOA->PUPDR &= ~((3U<<0)|(3U<<2)|(3U<<4)|(3U<<8)|(3U<<10));

  /* PA8: TIM1_CH1 (AF1) - Fan PWM */
  GPIOA->MODER   = (GPIOA->MODER & ~(3U << 16)) | (2U << 16);
  GPIOA->OSPEEDR |= (2U << 16);
  GPIOA->AFR[1]  = (GPIOA->AFR[1] & ~(0xFU << 0)) | (1U << 0);

  /* PA15: TIM2_CH1 (AF1) - Op-Amp Current-Set PWM (remaps JTDI -> TIM2_CH1) */
  GPIOA->MODER   = (GPIOA->MODER & ~(3U << 30)) | (2U << 30);
  GPIOA->OSPEEDR |= (2U << 30);
  GPIOA->AFR[1]  = (GPIOA->AFR[1] & ~(0xFU << 28)) | (1U << 28);

  /* PB3 (SCK) & PB5 (MOSI): SPI1 AF5 */
  GPIOB->MODER   = (GPIOB->MODER & ~((3U<<6)|(3U<<10))) | (2U<<6) | (2U<<10);
  GPIOB->OSPEEDR |= (3U<<6) | (3U<<10);
  GPIOB->AFR[0]  = (GPIOB->AFR[0] & ~((0xFU<<12)|(0xFU<<20))) | (5U<<12) | (5U<<20);

  /* PB4 (RST), PB6 (DC), PB7 (CS), PB9 (BL), PB12 (Buzzer): Output Push-Pull */
  GPIOB->BSRR    = (1U<<4) | (1U<<7) | (1U<<9) | (1U<<(6+16)) | (1U<<(12+16));
  GPIOB->MODER   = (GPIOB->MODER & ~((3U<<8)|(3U<<12)|(3U<<14)|(3U<<18)|(3U<<24)))
                 | (1U<<8)|(1U<<12)|(1U<<14)|(1U<<18)|(1U<<24);
  GPIOB->OSPEEDR |= (3U<<8)|(3U<<12)|(3U<<14)|(3U<<18);

  /* PB13, PB14, PB15: Input with Pull-Up */
  GPIOB->MODER  &= ~((3U<<26)|(3U<<28)|(3U<<30));
  GPIOB->PUPDR   = (GPIOB->PUPDR & ~((3U<<26)|(3U<<28)|(3U<<30))) | (1U<<26)|(1U<<28)|(1U<<30);

  /* PC13: Onboard Blue LED */
  GPIOC->MODER   = (GPIOC->MODER & ~(3U<<26)) | (1U<<26);
  GPIOC->BSRR    = (1U << 13); /* OFF initially (active low) */
}

/* TIM2_CH1 (PA15) = 96 kHz, ARR=999 (1000 steps) */
static void pwm_load_init(void) {
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
  TIM2->PSC   = 0;
  TIM2->ARR   = 999;
  TIM2->CCR1  = 0;
  TIM2->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
  TIM2->CCER  = TIM_CCER_CC1E;
  TIM2->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
  TIM2->EGR   = TIM_EGR_UG;
}

/* TIM1_CH1 (PA8) - ARR=999 (1000 steps), default 100 Hz for 2-wire BLDC fans */
static void pwm_fan_init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
  TIM1->PSC   = fan_psc_tbl[fan_freq_idx];
  TIM1->ARR   = 999;
  TIM1->CCR1  = 0;
  TIM1->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
  TIM1->CCER  = TIM_CCER_CC1E;
  TIM1->BDTR  = TIM_BDTR_MOE; /* Mandatory for TIM1! */
  TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
  TIM1->EGR   = TIM_EGR_UG;
}

static void apply_outputs(void) {
  /* PA15: 1 V = 1 A across 1-ohm shunt, VDD = 3300 mV */
  uint32_t load_ccr = (i_set_ma * 1000UL) / VREF_MV;
  if (load_ccr > 999UL) load_ccr = 999UL;
  TIM2->CCR1 = load_ccr;

  /* PA8: selectable frequency (30Hz..24kHz), always 1000 steps (ARR=999) */
  TIM1->PSC  = fan_psc_tbl[fan_freq_idx];
  uint32_t fan_ccr = (uint32_t)fan_pct * 10UL; /* 100% -> 1000 (> ARR=999 => pure DC HIGH) */
  TIM1->CCR1 = fan_ccr;
  TIM1->EGR  = TIM_EGR_UG;
}

static void adc_init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
  ADC->CCR = ADC_CCR_ADCPRE_1 | ADC_CCR_ADCPRE_0; /* 96/8 = 12 MHz */
  ADC1->SMPR2 = (7U<<0)|(7U<<3)|(7U<<6)|(7U<<9)|(7U<<12)|(7U<<15); /* 480 cycles CH0..CH5 */
  ADC1->CR2 = ADC_CR2_ADON;
  delay_ms(5);
}

static uint16_t adc_read_avg(uint8_t ch, uint16_t samples) {
  uint32_t sum = 0;
  ADC1->SQR1 = 0;
  ADC1->SQR3 = ch & 0x1F;
  for (uint16_t i = 0; i < samples; i++) {
    ADC1->SR = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC)) {}
    sum += (ADC1->DR & 0x0FFF);
  }
  return (uint16_t)(sum / samples);
}

/* Pure Register Hardware SPI1 (12 MHz) */
static void spi1_init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
  SPI1->CR1 = 0;
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_BR_1 | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE;
  (void)SPI1->SR;
  (void)SPI1->DR;
}

static inline void tft_byte(uint8_t d) {
  while (!(SPI1->SR & SPI_SR_TXE)) {}
  *(volatile uint8_t *)&SPI1->DR = d;
  while (!(SPI1->SR & SPI_SR_RXNE)) {}
  (void)SPI1->DR;
}

static void tft_cmd(uint8_t cmd) {
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_DC_LOW(); TFT_CS_LOW();
  tft_byte(cmd);
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_CS_HIGH();
}

static void tft_data(uint8_t dt) {
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_DC_HIGH(); TFT_CS_LOW();
  tft_byte(dt);
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_CS_HIGH();
}

static void tft_window(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
  tft_cmd(0x2A); tft_data(0); tft_data(x0); tft_data(0); tft_data(x1);
  tft_cmd(0x2B); tft_data(0); tft_data(y0); tft_data(0); tft_data(y1);
  tft_cmd(0x2C);
}

static void tft_fill(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t color) {
  tft_window(x, y, (uint8_t)(x + w - 1), (uint8_t)(y + h - 1));
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_DC_HIGH(); TFT_CS_LOW();
  uint8_t hi = (uint8_t)(color >> 8), lo = (uint8_t)(color & 0xFF);
  uint32_t total = (uint32_t)w * h;
  for (uint32_t i = 0; i < total; i++) { tft_byte(hi); tft_byte(lo); }
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_CS_HIGH();
}

static void tft_char(uint8_t x, uint8_t y, char c, uint16_t fg, uint16_t bg) {
  if (c >= 'a' && c <= 'z') c -= 32;
  if (c < 32 || c > 90) c = ' ';
  uint8_t idx = (uint8_t)(c - 32);
  tft_window(x, y, (uint8_t)(x + 5), (uint8_t)(y + 7));
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_DC_HIGH(); TFT_CS_LOW();
  for (uint8_t row = 0; row < 8; row++) {
    for (uint8_t col = 0; col < 6; col++) {
      uint16_t p = (col < 5 && row < 7 && ((font5x7[idx][col] >> row) & 1U)) ? fg : bg;
      tft_byte((uint8_t)(p >> 8));
      tft_byte((uint8_t)(p & 0xFF));
    }
  }
  while (SPI1->SR & SPI_SR_BSY) {}
  TFT_CS_HIGH();
}

static void tft_str(uint8_t x, uint8_t y, const char *s, uint16_t fg, uint16_t bg) {
  while (*s) {
    tft_char(x, y, *s++, fg, bg);
    x += 6;
  }
}

static void tft_init(void) {
  TFT_BL_HIGH();
  TFT_RST_HIGH(); delay_ms(20);
  TFT_RST_LOW();  delay_ms(50);
  TFT_RST_HIGH(); delay_ms(150);

  tft_cmd(0x01); delay_ms(120);
  tft_cmd(0x11); delay_ms(150);

  tft_cmd(0xB1); tft_data(0x01); tft_data(0x2C); tft_data(0x2D);
  tft_cmd(0xB4); tft_data(0x07);
  tft_cmd(0xC0); tft_data(0xA2); tft_data(0x02); tft_data(0x84);
  tft_cmd(0xC1); tft_data(0xC5);
  tft_cmd(0xC5); tft_data(0x0E);
  tft_cmd(0x3A); tft_data(0x05);
  tft_cmd(0x36); tft_data(0xA0); /* 160x128 Landscape */
  tft_cmd(0x29); delay_ms(50);

  tft_fill(0, 0, TFT_WIDTH, TFT_HEIGHT, C_BG);
}

static void draw_static_ui(void) {
  tft_fill(0, 0, 160, 15, C_PANEL);
  tft_str(3, 4, "TEST", C_CYAN, C_PANEL);

  /* Control Panel Background */
  tft_fill(0, 46, 160, 46, C_PANEL);
  tft_fill(0, 45, 160, 1, C_GRID);
  tft_fill(0, 92, 160, 1, C_GRID);

  /* Bottom Navigation Bar */
  tft_fill(0, 114, 160, 14, C_PANEL);
  tft_str(4,   117, "<DEC", C_ORANGE, C_PANEL);
  tft_str(44,  117, "SEL/HLD:0", C_WHITE, C_PANEL);
  tft_str(132, 117, "INC>", C_ORANGE, C_PANEL);
}

static void handle_buttons(void) {
  uint32_t now = uwTick;
  uint8_t l = BTN_LEFT();
  uint8_t m = BTN_MID();
  uint8_t r = BTN_RIGHT();

  /* Middle Button: Short = Next Control Row, Long (>=500ms) = EMERGENCY ZERO */
  if (m) {
    if (mid_down_ms == 0) {
      mid_down_ms = now;
      mid_long_done = 0;
    } else if (!mid_long_done && (now - mid_down_ms >= 500)) {
      mid_long_done = 1;
      i_set_ma = 0;
      fan_pct = 0;
      safety_trip = 0;
      apply_outputs();
      trigger_beep(120);
    }
  } else if (mid_down_ms > 0) {
    if (!mid_long_done && (now - mid_down_ms >= 25)) {
      sel_row = (uint8_t)((sel_row + 1) % 4);
      trigger_beep(25);
    }
    mid_down_ms = 0;
    mid_long_done = 0;
  }

  /* Left / Right Adjust */
  if ((l || r) && (now - last_btn_ms >= 140)) {
    last_btn_ms = now;
    if (sel_row == 0) {
      safety_trip = 0;
      if (r && i_set_ma < I_SET_MAX_MA) i_set_ma += I_SET_STEP_MA;
      if (l && i_set_ma >= I_SET_STEP_MA) i_set_ma -= I_SET_STEP_MA;
      apply_outputs();
      trigger_beep(15);
    } else if (sel_row == 1) {
      if (r && fan_pct < 100) fan_pct = (uint8_t)(fan_pct + 10);
      if (l && fan_pct >= 10) fan_pct = (uint8_t)(fan_pct - 10);
      apply_outputs();
      trigger_beep(15);
    } else if (sel_row == 2) {
      if (r) fan_freq_idx = (uint8_t)((fan_freq_idx + 1) % 5);
      if (l) fan_freq_idx = (uint8_t)((fan_freq_idx + 4) % 5);
      apply_outputs();
      trigger_beep(15);
    } else {
      trigger_beep(100);
    }
  }
}

int main(void) {
  clock_init();
  gpio_init();
  pwm_load_init();
  pwm_fan_init();
  adc_init();
  spi1_init();
  tft_init();
  draw_static_ui();

  /* Startup confirmation double chirp */
  trigger_beep(60); delay_ms(90); BUZZER_OFF(); delay_ms(60);
  trigger_beep(60);

  const uint32_t cal_divs[NUM_CELLS] = { CAL_DIV_C1, CAL_DIV_C2, CAL_DIV_C3 };
  uint32_t last_ui = 0;
  uint32_t last_led = 0;

  while (1) {
    handle_buttons();

    if (beep_until_ms && (int32_t)(uwTick - beep_until_ms) >= 0) {
      BUZZER_OFF();
      beep_until_ms = 0;
    }

    if (uwTick - last_led >= 500) {
      last_led = uwTick;
      LED_TOGGLE();
    }

    if (uwTick - last_ui >= 120) {
      last_ui = uwTick;

      /* Read 3S Cell Channels (PA0..PA2) */
      uint32_t cell_mv[NUM_CELLS];
      uint32_t pack_mv = 0;
      for (uint8_t c = 0; c < NUM_CELLS; c++) {
        uint16_t raw = adc_read_avg(c, OVERSAMPLES);
        uint32_t mv = ((uint32_t)raw * 100000UL) / cal_divs[c];
        cell_mv[c] = (mv > VOLTAGE_OFFSET_MV) ? (mv - VOLTAGE_OFFSET_MV) : 0;
        pack_mv += cell_mv[c];
      }

      /* Read Load Voltage (PA4 = 56k/10k divider) */
      uint16_t raw_v = adc_read_avg(4, OVERSAMPLES);
      uint32_t pin_v_mv = ((uint32_t)raw_v * VREF_MV) / 4095UL;
      uint32_t v_batt_mv = (pin_v_mv * (DIV_TOP_K + DIV_BOT_K)) / DIV_BOT_K;

      /* Read Load Current (PA5 = 1-ohm shunt, 1 V = 1 A) */
      uint16_t raw_i = adc_read_avg(5, OVERSAMPLES);
      uint32_t i_meas_ma = ((uint32_t)raw_i * VREF_MV) / 4095UL;

      /* Power in mW */
      uint32_t p_mw = (v_batt_mv * i_meas_ma) / 1000UL;

      /* Safety Auto-Cutoff */
      if (i_meas_ma > I_SAFETY_TRIP_MA || p_mw > P_SAFETY_TRIP_MW) {
        i_set_ma = 0;
        safety_trip = 1;
        apply_outputs();
        trigger_beep(250);
      }

      /* 1. Top Status Badge + Live Button Indicators (L M R) */
      if (safety_trip) {
        tft_str(31, 4, "!TRIP!", C_WHITE, C_RED);
      } else if (i_set_ma > 0) {
        tft_str(31, 4, " LOAD ", C_BG, C_ORANGE);
      } else {
        tft_str(31, 4, " SAFE ", C_BG, C_GREEN);
      }
      tft_str(116, 4, "L", BTN_LEFT()  ? C_BG : C_GRAY, BTN_LEFT()  ? C_ORANGE : C_PANEL);
      tft_str(130, 4, "M", BTN_MID()   ? C_BG : C_GRAY, BTN_MID()   ? C_ORANGE : C_PANEL);
      tft_str(144, 4, "R", BTN_RIGHT() ? C_BG : C_GRAY, BTN_RIGHT() ? C_ORANGE : C_PANEL);

      /* 2. Load Voltage (PA4), Current (PA5), Power & Loop Diagnostic */
      snprintf(buf, sizeof(buf), "V(A4):%2lu.%02luV  R:%4u ", v_batt_mv/1000UL, (v_batt_mv%1000UL)/10UL, raw_v);
      tft_str(3, 16, buf, C_BLUE, C_BG);

      snprintf(buf, sizeof(buf), "I(A5):%lu.%03luA  R:%4u ", i_meas_ma/1000UL, i_meas_ma%1000UL, raw_i);
      tft_str(3, 26, buf, C_CYAN, C_BG);

      const char *loop_txt = "IDLE";
      uint16_t loop_col = C_GRAY;
      if (safety_trip) {
        loop_txt = "OVP!"; loop_col = C_RED;
      } else if (i_set_ma >= 100) {
        if (v_batt_mv < 1500) {
          loop_txt = "NOBAT"; loop_col = C_ORANGE;
        } else {
          uint32_t low  = (i_set_ma * 70UL) / 100UL;
          uint32_t high = (i_set_ma * 130UL) / 100UL + 50UL;
          if (i_meas_ma >= low && i_meas_ma <= high) { loop_txt = "OK   "; loop_col = C_GREEN; }
          else { loop_txt = "CHECK"; loop_col = C_RED; }
        }
      }
      snprintf(buf, sizeof(buf), "P:%2lu.%luW  OP:%-5s   ", p_mw/1000UL, (p_mw%1000UL)/100UL, loop_txt);
      tft_str(3, 36, buf, loop_col, C_BG);

      /* 3. Interactive Controls */
      uint32_t pwm_pct = (i_set_ma * 100UL) / VREF_MV;
      snprintf(buf, sizeof(buf), "%cISET(A15):%4lumA %2lu%%", (sel_row==0)?'>':' ', i_set_ma, pwm_pct);
      tft_str(3, 48, buf, (sel_row==0)?C_ORANGE:C_TEXT, (sel_row==0)?C_SEL:C_PANEL);

      snprintf(buf, sizeof(buf), "%cFAN (A8): %3u%%      ", (sel_row==1)?'>':' ', fan_pct);
      tft_str(3, 59, buf, (sel_row==1)?C_ORANGE:C_TEXT, (sel_row==1)?C_SEL:C_PANEL);

      snprintf(buf, sizeof(buf), "%cFFREQ:    %s     ", (sel_row==2)?'>':' ', fan_freq_lbl[fan_freq_idx]);
      tft_str(3, 70, buf, (sel_row==2)?C_ORANGE:C_TEXT, (sel_row==2)?C_SEL:C_PANEL);

      snprintf(buf, sizeof(buf), "%cBUZZ(B12): PRESS <> ", (sel_row==3)?'>':' ');
      tft_str(3, 81, buf, (sel_row==3)?C_ORANGE:C_TEXT, (sel_row==3)?C_SEL:C_PANEL);

      /* 4. Existing 3S Cell Readings (PA0..PA2) + Pack Total */
      snprintf(buf, sizeof(buf), "C1:%lu.%02luV  C2:%lu.%02luV  ",
               cell_mv[0]/1000UL, (cell_mv[0]%1000UL)/10UL,
               cell_mv[1]/1000UL, (cell_mv[1]%1000UL)/10UL);
      tft_str(3, 94, buf, C_GREEN, C_BG);

      snprintf(buf, sizeof(buf), "C3:%lu.%02luV  PK:%2lu.%02luV ",
               cell_mv[2]/1000UL, (cell_mv[2]%1000UL)/10UL,
               pack_mv/1000UL, (pack_mv%1000UL)/10UL);
      tft_str(3, 104, buf, C_BLUE, C_BG);
    }
  }
}

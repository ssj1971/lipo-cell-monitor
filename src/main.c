/**
 ******************************************************************************
 * @file    main.c
 * @brief   STM32F411CEU6 3S Smart Battery Analyzer OS (v4 Flagship)
 *
 * Highlights:
 *   - ZERO-FLICKER dirty-checked rendering + shared RAM framebuffer
 *   - Crisp 1-bit Bahnschrift Bold fonts (zero blur on 160x128 ST7735)
 *   - Buzzer loudness control (OFF/LOW/MED/HIGH soft-PWM in 1ms SysTick)
 *     + distinct tone patterns per page/action (nav, click, start, stop, ir,
 * done, fault)
 *   - Strict hold behavior: HOLD MID starts/stops ONLY on CAP LIVE;
 *     HOLD MID triggers 2s DC-IR sweep ONLY on IR TEST page
 *   - Smooth colorful DC-IR line graph (mOhm vs A, gradient fill) + -10% IR cal
 *   - Live Graph removed -> replaced by RESULTS (Last 5 saved tests in Flash
 *     Sector 7 with selector, detail screen & full V-vs-Time curve!)
 *   - Persistent settings in Flash Sector 6 (saves mode, page, vol, chem, etc.)
 *   - Auto/Manual Fan (2W->35..100%->10W+, always resets to AUTO on boot)
 *   - Dynamic current limits: 1S=2.0A, 2S=1.5A, 3S=1.0A
 *   - Calibrated load voltage (11.85 -> 12.05V) + anti-jitter EMA + deadband
 ******************************************************************************
 */

#include "crisp_fonts.h"
#include "stm32f4xx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ========================================================================= */
/*  CONSTANTS & HARDWARE MAP                                                 */
/* ========================================================================= */
#define MAX_CELLS 3
#define CELL_DETECT_MV 1200UL

#define CAL_DIV_C1 69690UL
#define CAL_DIV_C2 69928UL
#define CAL_DIV_C3 68643UL
#define VOLTAGE_OFFSET_MV 50

#define VREF_MV 3300UL
#define DIV_TOP_K 56UL
#define DIV_BOT_K 10UL
#define DEFAULT_VCAL_PM 1017U /* 12050 / 11850 = 1.0169 */
#define IR_CAL_PCT 90UL       /* -10% IR calibration per user request */

#define I_SET_MIN_MA 100UL
#define I_SET_STEP_MA 50UL
#define I_LIMIT_1S_MA 2000UL
#define I_LIMIT_2S_MA 1500UL
#define I_LIMIT_3S_MA 1000UL
#define I_CONT_TRIP_MA 2800UL
#define I_IR_TRIP_MA 3350UL
#define P_CONT_TRIP_MW 20000UL

#define V_CUT_MIN_MV 2500UL
#define V_CUT_MAX_MV 12600UL
#define V_CUT_STEP_MV 100UL
#define C_MIN_MIN_MV 2500UL
#define C_MIN_MAX_MV 3800UL
#define C_MIN_STEP_MV 50UL

/* Auto Fan Power Curve */
#define FAN_OFF_MW 1700UL
#define FAN_ON_MW 2000UL
#define FAN_FULL_MW 10000UL
#define FAN_MIN_RUN_PCT 35U
#define FAN_KICK_MS 250UL

/* Flash Storage (STM32F411CEU6 512KB) */
#define FLASH_CFG_ADDR 0x08040000UL /* Sector 6: Settings (128 KB) */
#define FLASH_CFG_MAGIC_V1 0x42415437UL
#define FLASH_CFG_MAGIC 0x42415438UL /* v2: per-chem/cell profiles + END BP */
#define FLASH_HIST_ADDR                                                        \
  0x08060000UL /* Sector 7: Last 5 Test Results (128 KB) */
#define FLASH_HIST_MAGIC 0x48495333UL /* Bumped for dual V+I curves */
#define MAX_RESULTS 5U
#define CURVE_PTS 40U

/* Display */
#define TFT_WIDTH 160
#define TFT_HEIGHT 128
#define MON_GRAPH_X 26
#define MON_GRAPH_W 132
#define MON_GRAPH_Y 17
#define MON_GRAPH_H 52
#define GFX_BUF_W 148
#define GFX_BUF_H 60
#define LOOP_MS 100UL

/* GPIOB Macros */
#define TFT_RST_HIGH() (GPIOB->BSRR = (1U << 4))
#define TFT_RST_LOW() (GPIOB->BSRR = (1U << (4 + 16)))
#define TFT_DC_HIGH() (GPIOB->BSRR = (1U << 6))
#define TFT_DC_LOW() (GPIOB->BSRR = (1U << (6 + 16)))
#define TFT_CS_HIGH() (GPIOB->BSRR = (1U << 7))
#define TFT_CS_LOW() (GPIOB->BSRR = (1U << (7 + 16)))
#define TFT_BL_HIGH() (GPIOB->BSRR = (1U << 9))
#define BUZZER_HIGH() (GPIOB->BSRR = (1U << 12))
#define BUZZER_LOW() (GPIOB->BSRR = (1U << (12 + 16)))
#define LED_ON() (GPIOC->BSRR = (1U << (13 + 16))) /* PC13 active LOW */
#define LED_OFF() (GPIOC->BSRR = (1U << 13))

#define BTN_LEFT() (!(GPIOB->IDR & (1U << 13)))
#define BTN_MID() (!(GPIOB->IDR & (1U << 14)))
#define BTN_RIGHT() (!(GPIOB->IDR & (1U << 15)))

/* Active Theme Palette (Dark & White/Light modes via apply_theme()) */
#define C_PURE_WHITE 0xFFFF
static uint16_t C_BG, C_CARD, C_CARD_HI, C_BORDER, C_GRID, C_MUTED, C_TEXT;
static uint16_t C_WHITE, C_ORANGE, C_RED, C_LIME, C_CYAN, C_BLUE, C_DISC;
static uint16_t C_PURPLE;

static uint16_t MON_BG, MON_PANEL, MON_GRID, MON_TEXT;
static uint16_t MON_RED, MON_ORANGE, MON_LIME, MON_PACK, MON_DISC;

/* Debounce */
#define BTN_DEBOUNCE_MS 30U
#define BTN_LONG_MS 550U
#define BTN_REPEAT_DELAY_MS 450U
#define BTN_REPEAT_RATE_MS 130U

/* ========================================================================= */
/*  TYPES                                                                    */
/* ========================================================================= */
typedef enum { MODE_MONITOR = 0, MODE_CAPACITY } AppMode_t;
typedef enum { CHEM_LION = 0, CHEM_LIPO } ChemType_t;
typedef enum { CELL_AUTO = 0, CELL_MAN_1S, CELL_MAN_2S, CELL_MAN_3S } CellCfg_t;
typedef enum {
  CAP_IDLE = 0,
  CAP_RUNNING,
  CAP_PAUSED,
  CAP_DONE,
  CAP_LOW_CELL,
  CAP_TRIP
} CapState_t;
typedef enum {
  STOP_NONE = 0,
  STOP_MANUAL,
  STOP_PACK_CUT,
  STOP_LOW_CELL,
  STOP_OVP
} StopReason_t;
typedef enum { FAN_AUTO = 0, FAN_MANUAL } FanMode_t;
typedef enum { VOL_OFF = 0, VOL_LOW, VOL_MED, VOL_HIGH } BuzzerVol_t;

typedef enum { CP_MENU = 0, CP_LIVE, CP_RESULTS, CP_IR } CapPage_t;

typedef enum {
  SND_NONE = 0,
  SND_NAV,      /* Page swipe tick */
  SND_CLICK,    /* Menu scroll / value step */
  SND_SELECT,   /* Double micro-pip */
  SND_START,    /* Bold double rising */
  SND_STOP,     /* Long-short falling */
  SND_IR_DONE,  /* Crisp triple pip */
  SND_DONE,     /* 3-beep completion */
  SND_FAULT,    /* Urgent 4-beep fault */
  SND_FINISH_5, /* 5 full-volume beeps over 2s total */
  SND_CONN_1S,  /* 1 short low beep for 1S connect */
  SND_CONN_2S,  /* 2 short low beeps for 2S connect */
  SND_CONN_3S,  /* 3 short low beeps for 3S connect */
  SND_NO_BATT   /* Descending multi-frequency warning tone */
} SoundId_t;

typedef struct {
  uint16_t v_cut_mv;
  uint16_t cell_min_cut_mv;
  uint16_t i_set_ma;
  uint16_t pad;
} CellProfile_t;

/* Legacy v1 Settings Struct (Sector 6 migration only) */
typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t v_cal_pm;
  uint8_t app_mode;
  uint8_t mon_page;
  uint8_t cap_page;
  uint8_t chem_type;
  uint8_t cell_cfg;
  uint8_t bal_test_en;
  uint8_t buzzer_vol;
  uint8_t reserved;
  uint32_t i_set_ma;
  uint32_t v_cut_mv;
  uint32_t cell_min_cut_mv;
  uint32_t set_low_v_mv;
  uint32_t set_high_v_mv;
  uint32_t set_delta_v_mv;
  uint32_t checksum;
} PersistCfgV1_t;

/* 80-byte Legacy v2 Settings Struct (Sector 6 migration only) */
typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t v_cal_pm;
  uint8_t app_mode;
  uint8_t mon_page;
  uint8_t cap_page;
  uint8_t chem_type;
  uint8_t cell_cfg;
  uint8_t bal_test_en;
  uint8_t buzzer_vol;
  uint8_t done_alarm_en;
  uint32_t set_low_v_mv;
  uint32_t set_high_v_mv;
  uint32_t set_delta_v_mv;
  CellProfile_t profiles[2][3]; /* [CHEM_LION/LIPO][1S/2S/3S] */
  uint32_t checksum;
} PersistCfgV2_t;

/* 84-byte Legacy v3 Settings Struct (Sector 6 migration only) */
typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t v_cal_pm;
  uint8_t app_mode;
  uint8_t mon_page;
  uint8_t cap_page;
  uint8_t chem_type;
  uint8_t cell_cfg;
  uint8_t bal_test_en;
  uint8_t buzzer_vol;
  uint8_t done_alarm_en;
  uint32_t set_low_v_mv;
  uint32_t set_high_v_mv;
  uint32_t set_delta_v_mv;
  CellProfile_t profiles[2][3]; /* [CHEM_LION/LIPO][1S/2S/3S] */
  uint32_t beep_dur_ms;
  uint32_t checksum;
} PersistCfgV3_t;

/* 88-byte Settings Struct v4 (Sector 6, 4-byte aligned) */
typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t v_cal_pm;
  uint8_t app_mode;
  uint8_t mon_page;
  uint8_t cap_page;
  uint8_t chem_type;
  uint8_t cell_cfg;
  uint8_t bal_test_en;
  uint8_t buzzer_vol;
  uint8_t done_alarm_en;
  uint32_t set_low_v_mv;
  uint32_t set_high_v_mv;
  uint32_t set_delta_v_mv;
  CellProfile_t profiles[2][3]; /* [CHEM_LION/LIPO][1S/2S/3S] */
  uint32_t beep_dur_ms;
  uint8_t led_en;
  uint8_t light_mode;
  uint16_t pad_v4;
  uint32_t checksum;
} PersistCfg_t;

/* Saved Single Test Result (188 bytes, exact 4-byte aligned) */
typedef struct {
  uint32_t mah;
  uint32_t wh_x100;
  uint32_t elapsed_sec;
  uint16_t v_start_mv;
  uint16_t v_end_mv;
  uint16_t i_set_ma;
  uint16_t ir_mohm;
  uint8_t cells;
  uint8_t chem;
  uint8_t stop_reason;
  uint8_t trip_cell;
  uint8_t num_pts;
  uint8_t pad[3];
  uint16_t v_curve[CURVE_PTS];
  uint16_t i_curve[CURVE_PTS];
} TestResult_t;

/* Last 5 Test Results in Flash Sector 7 (~556 bytes) */
typedef struct {
  uint32_t magic;
  uint32_t count;
  TestResult_t items[MAX_RESULTS];
  uint32_t checksum;
} HistoryStore_t;

typedef struct {
  uint8_t stable;
  uint8_t raw_cnt;
  uint32_t press_ms;
  uint32_t next_rep_ms;
  uint8_t long_fired;
} BtnState_t;

/* Crisp 5x7 ASCII 32..90 Font */
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x5F, 0x00, 0x00},
    {0x00, 0x07, 0x00, 0x07, 0x00}, {0x14, 0x7F, 0x14, 0x7F, 0x14},
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, {0x23, 0x13, 0x08, 0x64, 0x62},
    {0x36, 0x49, 0x55, 0x22, 0x50}, {0x00, 0x05, 0x03, 0x00, 0x00},
    {0x00, 0x1C, 0x22, 0x41, 0x00}, {0x00, 0x41, 0x22, 0x1C, 0x00},
    {0x08, 0x2A, 0x1C, 0x2A, 0x08}, {0x08, 0x08, 0x3E, 0x08, 0x08},
    {0x00, 0x50, 0x30, 0x00, 0x00}, {0x08, 0x08, 0x08, 0x08, 0x08},
    {0x00, 0x60, 0x60, 0x00, 0x00}, {0x20, 0x10, 0x08, 0x04, 0x02},
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31},
    {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E},
    {0x00, 0x36, 0x36, 0x00, 0x00}, {0x00, 0x56, 0x36, 0x00, 0x00},
    {0x08, 0x14, 0x22, 0x41, 0x00}, {0x14, 0x14, 0x14, 0x14, 0x14},
    {0x00, 0x41, 0x22, 0x14, 0x08}, {0x02, 0x01, 0x51, 0x09, 0x06},
    {0x32, 0x49, 0x79, 0x41, 0x3E}, {0x7E, 0x11, 0x11, 0x11, 0x7E},
    {0x7F, 0x49, 0x49, 0x49, 0x36}, {0x3E, 0x41, 0x41, 0x41, 0x22},
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, {0x7F, 0x49, 0x49, 0x49, 0x41},
    {0x7F, 0x09, 0x09, 0x09, 0x01}, {0x3E, 0x41, 0x49, 0x49, 0x7A},
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, {0x00, 0x41, 0x7F, 0x41, 0x00},
    {0x20, 0x40, 0x41, 0x3F, 0x01}, {0x7F, 0x08, 0x14, 0x22, 0x41},
    {0x7F, 0x40, 0x40, 0x40, 0x40}, {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, {0x3E, 0x41, 0x41, 0x41, 0x3E},
    {0x7F, 0x09, 0x09, 0x09, 0x06}, {0x3E, 0x41, 0x51, 0x21, 0x5E},
    {0x7F, 0x09, 0x19, 0x29, 0x46}, {0x46, 0x49, 0x49, 0x49, 0x31},
    {0x01, 0x01, 0x7F, 0x01, 0x01}, {0x3F, 0x40, 0x40, 0x40, 0x3F},
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, {0x7F, 0x20, 0x18, 0x20, 0x7F},
    {0x63, 0x14, 0x08, 0x14, 0x63}, {0x07, 0x08, 0x70, 0x08, 0x07},
    {0x61, 0x51, 0x49, 0x45, 0x43}};

static const uint8_t glyph_ohm[5] = {0x46, 0x49, 0x41, 0x49, 0x46};
static const uint8_t glyph_m_lower[5] = {0x7C, 0x04, 0x78, 0x04, 0x78};
static const uint8_t glyph_v_lower[5] = {0x0C, 0x30, 0x40, 0x30, 0x0C};
static const uint8_t glyph_sub[3][5] = {
    {0x00, 0x48, 0x7C, 0x40, 0x00}, /* subscript 1 */
    {0x48, 0x64, 0x54, 0x48, 0x00}, /* subscript 2 */
    {0x44, 0x54, 0x54, 0x28, 0x00}  /* subscript 3 */
};
static volatile uint8_t buzzer_vol = 60; /* 0..100% in 10% steps */

/* ========================================================================= */
/*  GLOBAL STATE                                                             */
/* ========================================================================= */
static volatile uint32_t uwTick = 0;
static volatile BtnState_t btn_l = {0}, btn_m = {0}, btn_r = {0};
static volatile uint8_t ev_left = 0, ev_right = 0, ev_mid_short = 0,
                        ev_mid_long = 0;
static volatile uint8_t ev_left_rep = 0, ev_right_rep = 0;

/* Non-blocking buzzer soft-PWM loudness engine */
static volatile uint8_t buzz_active = 0;
static volatile uint8_t buzz_force_full = 0;
static volatile uint8_t buzz_force_low = 0;
static volatile uint8_t buzz_pwm_cnt = 0;
static volatile uint16_t buzz_freq_hz = 0; /* 0 = DC/soft-PWM active tone */
static volatile uint8_t buzz_phase = 0;

typedef struct {
  uint16_t dur_ms;
  uint8_t on;
  uint16_t freq_hz; /* 0 = solid/DC active tone; >0 = modulated/pitch Hz */
} ToneStep_t;
static const ToneStep_t *tone_seq = NULL;
static SoundId_t tone_id = SND_NONE;
static uint8_t tone_len = 0, tone_idx = 0;
static uint32_t tone_end_ms = 0;
static uint16_t beep_dur_ms = 60; /* Normal UI beep duration (5..250 ms) */

/* Active-buzzer tuned tones: 0 Hz = solid clear beep (uses SysTick soft-PWM
 * 3/8=LOW, 5/8=MED, 8/8=HI); low 30..90 Hz = loud audible warble/growl! */
static const ToneStep_t SEQ_NAV[] = {{60, 1, 0}, {15, 0, 0}};
static const ToneStep_t SEQ_CLICK[] = {{60, 1, 0}};
static const ToneStep_t SEQ_SELECT[] = {{50, 1, 0}, {35, 0, 0}, {70, 1, 0}};
static const ToneStep_t SEQ_START[] = {{55, 1, 80}, {35, 0, 0}, {110, 1, 0}};
static const ToneStep_t SEQ_STOP[] = {{85, 1, 0}, {35, 0, 0}, {85, 1, 60}};
static const ToneStep_t SEQ_IR_DONE[] = {
    {50, 1, 0}, {40, 0, 0}, {50, 1, 0}, {40, 0, 0}, {90, 1, 0}};
static const ToneStep_t SEQ_DONE[] = {
    {80, 1, 0}, {50, 0, 0}, {80, 1, 0}, {50, 0, 0}, {160, 1, 0}};
/* Alternating solid / low-growl siren for faults */
static const ToneStep_t SEQ_FAULT[] = {
    {120, 1, 0}, {120, 1, 60}, {120, 1, 0}, {120, 1, 60}};
/* Distinct loud warble-to-growl warning horn for no-battery */
static const ToneStep_t SEQ_NO_BATT[] = {
    {130, 1, 0}, {110, 1, 90}, {190, 1, 45}, {45, 0, 0}, {240, 1, 30}};
/* 5 full-volume beeps spanning ~2.0s (5x250 + 4x185 = 1990 ms) */
static const ToneStep_t SEQ_FINISH_5[] = {
    {250, 1, 0}, {185, 0, 0}, {250, 1, 0}, {185, 0, 0}, {250, 1, 0},
    {185, 0, 0}, {250, 1, 0}, {185, 0, 0}, {250, 1, 0}};
static const ToneStep_t SEQ_CONN_1S[] = {{60, 1, 0}};
static const ToneStep_t SEQ_CONN_2S[] = {{60, 1, 0}, {80, 0, 0}, {60, 1, 0}};
static const ToneStep_t SEQ_CONN_3S[] = {
    {60, 1, 0}, {80, 0, 0}, {60, 1, 0}, {80, 0, 0}, {60, 1, 0}};

static char disp_str[40];

/* Single Shared RAM Framebuffer (saves ~18KB SRAM!) */
static uint16_t gfx_buf[GFX_BUF_W * GFX_BUF_H];

/* Persistent Settings */
static AppMode_t app_mode = MODE_CAPACITY;
static uint8_t mon_page = 0;
static CapPage_t cap_page = CP_LIVE;
static uint8_t in_mon_settings = 0;
static ChemType_t chem_type = CHEM_LION;
static CellCfg_t cell_cfg = CELL_AUTO;
static uint16_t v_cal_pm = DEFAULT_VCAL_PM;
static uint32_t i_set_ma = 500;
static uint32_t v_cut_mv = 9000;
static uint8_t bal_test_en = 1;
static uint32_t cell_min_cut_mv = 3200;
static uint32_t set_low_v_mv = 3200;
static uint32_t set_high_v_mv = 4250;
static uint32_t set_delta_v_mv = 60;
static uint8_t done_alarm_en = 1;
static uint8_t led_en = 1;
static uint8_t light_mode = 0; /* 0 = Dark, 1 = White */
static volatile uint8_t led_br_pct = 0;
static volatile uint8_t led_pwm_acc = 0;
static uint8_t inplace_refresh = 0;
static uint32_t last_tft_refresh_ms = 0;
static CellProfile_t profiles[2][3];

static void apply_theme(uint8_t light) {
  light_mode = light ? 1 : 0;
  if (!light_mode) {
    /* Rich Deep-Slate Dark Theme */
    C_BG = 0x0842;
    C_CARD = 0x10A4;
    C_CARD_HI = 0x2188;
    C_BORDER = 0x2966;
    C_GRID = 0x2125;
    C_MUTED = 0x9CD5;
    C_TEXT = 0xEF7F;
    C_WHITE = 0xFFFF;
    C_ORANGE = 0xFD20;
    C_RED = 0xF945;
    C_LIME = 0x2FE8;
    C_CYAN = 0x06FF;
    C_BLUE = 0x3CFF;
    C_DISC = 0x632D;
    C_PURPLE = 0xB9FF;

    /* Classic Ubuntu Monitor Dark Theme */
    MON_BG = 0x18E3;
    MON_PANEL = 0x2124;
    MON_GRID = 0x39E7;
    MON_TEXT = 0xE73C;
    MON_RED = 0xF800;
    MON_ORANGE = 0xFD20;
    MON_LIME = 0xAFE5;
    MON_PACK = 0x3DFF;
    MON_DISC = 0x8410;
  } else {
    /* Crisp High-Contrast White/Light Theme */
    C_BG = 0xEF7D;
    C_CARD = 0xFFFF;
    C_CARD_HI = 0xD6DF;
    C_BORDER = 0xBDF7;
    C_GRID = 0xDF1B;
    C_MUTED = 0x5AEB;
    C_TEXT = 0x18E3;
    C_WHITE = 0x0841; /* Crisp ink black for hero text on white cards */
    C_ORANGE = 0xE340;
    C_RED = 0xD883;
    C_LIME = 0x04A4;
    C_CYAN = 0x0416;
    C_BLUE = 0x02BF;
    C_DISC = 0x9492;
    C_PURPLE = 0x7818;

    /* Crisp Monitor Light Theme */
    MON_BG = 0xF7BE;
    MON_PANEL = 0xDEDB;
    MON_GRID = 0xCE79;
    MON_TEXT = 0x18E3;
    MON_RED = 0xD000;
    MON_ORANGE = 0xD340;
    MON_LIME = 0x04A0;
    MON_PACK = 0x035F;
    MON_DISC = 0x8C71;
  }
}
static uint8_t cfg_dirty = 0;
static uint32_t cfg_save_tick = 0;
static uint32_t popup_until_ms = 0;
static uint8_t need_redraw = 1;

/* Saved Test History (Last 5 Results in Flash Sector 7) */
static HistoryStore_t hist;
static uint8_t res_selecting = 0; /* 0=browsing pages, 1=selecting row */
static uint8_t res_detail = 0;    /* 1=viewing selected result + V/Time graph */
static uint8_t res_cursor = 0;    /* 0..hist.count-1 */

/* Active Test Recording Curve (Adaptive downsampling for ANY test length) */
static uint16_t rec_curve[CURVE_PTS];
static uint16_t rec_icurve[CURVE_PTS];
static uint8_t rec_pts = 0;
static uint32_t rec_int_ms = 2000;
static uint32_t rec_next_ms = 0;
static uint16_t rec_v_start_mv = 0;

/* Cells & Monitor Graph */
static uint32_t smooth_mv[MAX_CELLS] = {0, 0, 0};
static uint8_t auto_cells = 0, active_cells = 0, battery_connected = 0;
static uint8_t dual_batt = 0, dual_cnt = 0, main_cells = 0;
static uint8_t last_dut_cells = 0;
static uint8_t conn_beep_last = 0, conn_beep_cand = 0, conn_beep_cnt = 0,
               conn_boot_done = 0;
static uint16_t mon_hist[MAX_CELLS][MON_GRAPH_W];
static uint8_t hist_primed = 0, grid_offset = 0;
static uint32_t active_max_mv = 4200, active_min_mv = 3000;

/* Load Measurements (Filtered & Deadbanded) */
static uint32_t load_v_filt_mv = 0, load_v_disp_mv = 0;
static uint32_t load_i_filt_ma = 0, load_i_disp_ma = 0;
static uint32_t load_p_mw = 0;
static uint8_t load_primed = 0;

/* Capacity Test State */
static CapState_t cap_state = CAP_IDLE;
static StopReason_t stop_reason = STOP_NONE;
static uint8_t trip_cell_idx = 0;
static uint32_t v_oc_live_mv = 0;
static uint32_t live_ir_mohm = 0;
static uint64_t cap_ma_ms = 0;
static uint64_t eng_mw_ms = 0;
static uint32_t elapsed_ms = 0;
static uint32_t last_int_ms = 0;
static uint32_t next_ir_refresh_ms = 60000UL;
static uint8_t low_pack_cnt = 0, low_cell_cnt = 0;

/* DC-IR Sweep Data (6 points: 0.3 .. 3.0 A) */
static const uint16_t ir_targets[6] = {300, 600, 1000, 1500, 2000, 3000};
static const char *ir_labels[6] = {"0.3", "0.6", "1.0", "1.5", "2.0", "3.0"};
static uint16_t ir_mohm[6] = {0};
static uint8_t ir_valid[6] = {0};
static uint16_t ir_avg_mohm = 0;
static uint16_t ir_cell_mohm[MAX_CELLS] = {0, 0, 0};
static uint8_t ir_cell_cnt = 0;
static uint32_t ir_voc_mv = 0;
static uint8_t ir_has_data = 0, ir_running = 0;
static uint8_t last_bal_conn = 0xFF;

/* Fan (ALWAYS resets to AUTO on boot!) */
static FanMode_t fan_mode = FAN_AUTO;
static uint8_t fan_man_pct = 50, fan_out_pct = 0, fan_auto_on = 0;
static uint32_t fan_kick_end = 0;
static uint32_t fan_boost_end = 0; /* 3s full-speed post-IR cool-down */
static const uint8_t fan_steps[7] = {0, 40, 50, 60, 70, 80, 100};
static uint8_t fan_step_idx = 2;

/* Alarms */
static uint8_t warn_c[MAX_CELLS] = {0, 0, 0};
static uint8_t critical_fault = 0, imbalance_fault = 0, is_muted = 0,
               flash_state = 0;
static uint8_t imbalance_phase = 0, fault_beep_on = 0;
static uint32_t imbalance_phase_tick = 0, last_delta_beep_cycle = 0,
                last_buzzer_toggle = 0;

/* Menu Cursors */
static int8_t cap_menu_cur = 0; /* 0..11 (incl. SOUND!) */
static uint8_t cap_menu_edit = 0;
static int8_t mon_set_cur = 0; /* 0..7 */
static uint8_t mon_set_edit = 0;

/* Dirty-Check Render Cache (Eliminates ALL Flicker!) */
static uint32_t c_hdr_hash, c_ftr_hash;
static uint32_t c_row_hash[6];
static uint32_t c_mah, c_wh, c_sec, c_ir, c_v, c_i, c_p, c_fan, c_pwr_v;
static uint32_t c_mah, c_wh, c_sec, c_ir, c_v, c_i, c_p, c_fan, c_pwr_v,
    c_cut_key;
static uint32_t c_cell[MAX_CELLS];
static uint8_t c_pw, c_cells, c_bal, c_ed, c_st, c_dual, c_done, c_led_th;
static int8_t c_cur, c_sb_start;

static void reset_ui_cache(void) {
  c_hdr_hash = 0xFFFFFFFFUL;
  c_ftr_hash = 0xFFFFFFFFUL;
  for (uint8_t k = 0; k < 6; k++)
    c_row_hash[k] = 0xFFFFFFFFUL;
  c_mah = c_wh = c_sec = c_ir = c_v = c_i = c_p = c_fan = c_pwr_v = c_mah =
      c_wh = c_sec = c_ir = c_v = c_i = c_p = c_fan = c_pwr_v = c_cut_key =
          0xFFFFFFFFUL;
  for (uint8_t k = 0; k < MAX_CELLS; k++)
    c_cell[k] = 0xFFFFFFFFUL;
  c_pw = c_cells = c_bal = c_ed = c_st = c_dual = c_done = c_led_th = 0xFF;
  c_cur = -1;
  c_sb_start = -1;
}

/* ========================================================================= */
/*  SYSTICK: 1 ms DEBOUNCER + SOFT-PWM BUZZER LOUDNESS                       */
/* ========================================================================= */
static void debounce_nav(volatile BtnState_t *b, uint8_t raw,
                         volatile uint8_t *ev_p, volatile uint8_t *ev_r) {
  if (raw != b->stable) {
    if (++b->raw_cnt >= BTN_DEBOUNCE_MS) {
      b->raw_cnt = 0;
      b->stable = raw;
      if (raw) {
        b->press_ms = uwTick;
        b->next_rep_ms = uwTick + BTN_REPEAT_DELAY_MS;
        *ev_p = 1;
      }
    }
  } else {
    b->raw_cnt = 0;
    if (b->stable && (int32_t)(uwTick - b->next_rep_ms) >= 0) {
      b->next_rep_ms = uwTick + BTN_REPEAT_RATE_MS;
      *ev_r = 1;
    }
  }
}

static void debounce_mid(volatile BtnState_t *b, uint8_t raw) {
  if (raw != b->stable) {
    if (++b->raw_cnt >= BTN_DEBOUNCE_MS) {
      b->raw_cnt = 0;
      b->stable = raw;
      if (raw) {
        b->press_ms = uwTick;
        b->long_fired = 0;
      } else if (!b->long_fired) {
        ev_mid_short = 1;
      }
    }
  } else {
    b->raw_cnt = 0;
    if (b->stable && !b->long_fired && (uwTick - b->press_ms >= BTN_LONG_MS)) {
      b->long_fired = 1;
      ev_mid_long = 1;
    }
  }
}

static void buzzer_timer_init(void) {
  RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
  TIM4->PSC = 95; /* 96 MHz / 96 = 1 MHz (1 us resolution) */
  TIM4->ARR = 1000;
  TIM4->DIER = TIM_DIER_UIE;
  TIM4->CR1 = 0;
  NVIC_SetPriority(TIM4_IRQn, 2);
  NVIC_EnableIRQ(TIM4_IRQn);
}

static void buzzer_set_freq(uint16_t hz) {
  buzz_freq_hz = hz;
  if (!buzz_active || (!buzz_force_full && buzzer_vol == 0)) {
    TIM4->CR1 &= ~TIM_CR1_CEN;
    TIM4->SR = 0;
    BUZZER_LOW();
    return;
  }
  if (hz == 0 && (buzz_force_full || (buzzer_vol == 100 && !buzz_force_low))) {
    TIM4->CR1 &= ~TIM_CR1_CEN;
    TIM4->SR = 0;
    BUZZER_HIGH();
    return;
  }
  /* Use smooth 333 Hz (3 ms) PWM for volume control so short beeps never
   * stutter like multiple pulses; use exact hz for 30..90 Hz warning warbles */
  uint32_t target_hz = (hz > 0) ? (uint32_t)hz : 333UL;
  uint32_t period_us = 1000000UL / target_hz;
  if (period_us < 200UL)
    period_us = 200UL;
  uint32_t half_us = period_us / 2UL;
  TIM4->ARR = half_us - 1UL;
  TIM4->CNT = 0;
  TIM4->EGR = TIM_EGR_UG;
  TIM4->SR = 0;
  buzz_phase = 0;
  TIM4->CR1 |= TIM_CR1_CEN;
}

void TIM4_IRQHandler(void) {
  if (!(TIM4->SR & TIM_SR_UIF))
    return;
  TIM4->SR = 0;
  if (!buzz_active || (!buzz_force_full && buzzer_vol == 0)) {
    BUZZER_LOW();
    TIM4->CR1 &= ~TIM_CR1_CEN;
    return;
  }
  if (buzz_freq_hz == 0 &&
      (buzz_force_full || (buzzer_vol == 100 && !buzz_force_low))) {
    BUZZER_HIGH();
    TIM4->CR1 &= ~TIM_CR1_CEN;
    return;
  }
  uint32_t target_hz = (buzz_freq_hz > 0) ? (uint32_t)buzz_freq_hz : 333UL;
  uint32_t period_us = 1000000UL / target_hz;
  if (period_us < 200UL)
    period_us = 200UL;

  uint8_t duty_pct;
  if (buzz_freq_hz > 0) {
    duty_pct = buzz_force_full  ? 75U
               : buzz_force_low ? ((buzzer_vol < 35U) ? buzzer_vol : 35U)
                                : ((buzzer_vol >= 75U) ? 75U : buzzer_vol);
    if (duty_pct < 15U)
      duty_pct = 15U;
  } else {
    duty_pct =
        buzz_force_low ? ((buzzer_vol < 30U) ? buzzer_vol : 30U) : buzzer_vol;
    if (duty_pct < 10U)
      duty_pct = 10U;
    if (duty_pct > 95U)
      duty_pct = 95U;
  }

  uint32_t on_us = (period_us * duty_pct) / 100UL;
  if (on_us < 30UL)
    on_us = 30UL;
  if (on_us > period_us - 30UL)
    on_us = period_us - 30UL;
  if (!buzz_phase) {
    BUZZER_HIGH();
    TIM4->ARR = on_us - 1UL;
    buzz_phase = 1;
  } else {
    BUZZER_LOW();
    TIM4->ARR = (period_us - on_us) - 1UL;
    buzz_phase = 0;
  }
}

static void led_timer_init(void) {
  RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
  TIM3->PSC = 95; /* 96 MHz / 96 = 1 MHz */
  TIM3->ARR = 49; /* 50 us tick = 20 kHz sigma-delta PWM (zero dim flicker!) */
  TIM3->DIER = TIM_DIER_UIE;
  TIM3->CR1 = TIM_CR1_CEN;
  NVIC_SetPriority(TIM3_IRQn, 3);
  NVIC_EnableIRQ(TIM3_IRQn);
}

void TIM3_IRQHandler(void) {
  if (!(TIM3->SR & TIM_SR_UIF))
    return;
  TIM3->SR = 0;
  if (!led_en || led_br_pct == 0) {
    LED_OFF();
    led_pwm_acc = 0;
    return;
  }
  uint16_t acc = (uint16_t)led_pwm_acc + led_br_pct;
  if (acc >= 100U) {
    led_pwm_acc = (uint8_t)(acc - 100U);
    LED_ON();
  } else {
    led_pwm_acc = (uint8_t)acc;
    LED_OFF();
  }
}

void SysTick_Handler(void) {
  uwTick++;
  debounce_nav(&btn_l, BTN_LEFT(), &ev_left, &ev_left_rep);
  debounce_nav(&btn_r, BTN_RIGHT(), &ev_right, &ev_right_rep);
  debounce_mid(&btn_m, BTN_MID());

  /* TIM4 drives smooth 333 Hz volume PWM & 30..90 Hz warning warbles */
  if (!buzz_active || (!buzz_force_full && buzzer_vol == 0)) {
    TIM4->CR1 &= ~TIM_CR1_CEN;
    BUZZER_LOW();
    buzz_pwm_cnt = 0;
  } else if (buzz_freq_hz == 0 &&
             (buzz_force_full || (buzzer_vol == 100 && !buzz_force_low))) {
    TIM4->CR1 &= ~TIM_CR1_CEN;
    BUZZER_HIGH();
  } else if (!(TIM4->CR1 & TIM_CR1_CEN)) {
    buzzer_set_freq(buzz_freq_hz);
  }

  /* Smooth Sigma-Delta PWM Status LED (PC13, active LOW, 1 kHz, zero flicker!)
   */
  if (!led_en) {
    LED_OFF();
    led_pwm_acc = 0;
  } else {
    uint8_t br = 0; /* 0..100% smooth brightness */
    if (ir_running) {
      /* Rapid shimmer sweep during DC-IR sweep (120 ms cycle) */
      uint32_t ph = uwTick % 120UL;
      br = (uint8_t)((ph < 60UL) ? ((ph * 100UL) / 60UL)
                                 : (((120UL - ph) * 100UL) / 60UL));
    } else if (cap_state == CAP_TRIP || cap_state == CAP_LOW_CELL ||
               (app_mode == MODE_MONITOR && critical_fault)) {
      /* Urgent pulsing beacon (220 ms cycle) */
      uint32_t ph = uwTick % 220UL;
      br = (uint8_t)((ph < 55UL) ? 100UL
                                 : (20UL + (((220UL - ph) * 60UL) / 165UL)));
    } else if (cap_state == CAP_RUNNING) {
      /* Energetic fast brightness sweep while discharging (520 ms cycle) */
      uint32_t ph = uwTick % 520UL;
      uint32_t t = (ph < 260UL) ? ph : (520UL - ph);
      br = (uint8_t)(6UL + (t * t * 94UL) / (260UL * 260UL));
    } else if (cap_state == CAP_PAUSED) {
      /* Calm medium breathing glow while paused (1800 ms cycle) */
      uint32_t ph = uwTick % 1800UL;
      uint32_t t = (ph < 900UL) ? ph : (1800UL - ph);
      br = (uint8_t)(10UL + (t * 45UL) / 900UL);
    } else if (cap_state == CAP_DONE) {
      /* Gentle breathing glow + double twinkle (2000 ms cycle) */
      uint32_t ph = uwTick % 2000UL;
      if (ph < 100UL)
        br = (uint8_t)((ph * 100UL) / 100UL);
      else if (ph < 220UL)
        br = (uint8_t)(100UL - ((ph - 100UL) * 85UL) / 120UL);
      else if (ph < 320UL)
        br = (uint8_t)(15UL + ((ph - 220UL) * 85UL) / 100UL);
      else if (ph < 900UL)
        br = (uint8_t)(100UL - ((ph - 320UL) * 92UL) / 580UL);
      else
        br = (uint8_t)(8UL + (((ph - 900UL) < 550UL)
                                  ? (((ph - 900UL) * 20UL) / 550UL)
                                  : (((2000UL - ph) * 20UL) / 550UL)));
    } else if (app_mode == MODE_MONITOR && imbalance_fault) {
      /* Asymmetric double-throb attention warning (1100 ms cycle) */
      uint32_t ph = uwTick % 1100UL;
      if (ph < 90UL)
        br = (uint8_t)((ph * 100UL) / 90UL);
      else if (ph < 220UL)
        br = (uint8_t)(100UL - ((ph - 90UL) * 85UL) / 130UL);
      else if (ph < 310UL)
        br = (uint8_t)(15UL + ((ph - 220UL) * 85UL) / 90UL);
      else if (ph < 580UL)
        br = (uint8_t)(100UL - ((ph - 310UL) * 96UL) / 270UL);
      else
        br = 4;
    } else if (app_mode == MODE_MONITOR && battery_connected) {
      /* Smooth cardiac lub-dub heartbeat effect (1600 ms cycle) */
      uint32_t ph = uwTick % 1600UL;
      if (ph < 70UL)
        br = (uint8_t)((ph * 100UL) / 70UL);
      else if (ph < 210UL)
        br = (uint8_t)(100UL - ((ph - 70UL) * 85UL) / 140UL);
      else if (ph < 280UL)
        br = (uint8_t)(15UL + ((ph - 210UL) * 55UL) / 70UL);
      else if (ph < 520UL)
        br = (uint8_t)(70UL - ((ph - 280UL) * 66UL) / 240UL);
      else
        br = 3;
    } else {
      /* Slow silky standby breathing sweep (3200 ms cycle, quadratic easing) */
      uint32_t ph = uwTick % 3200UL;
      uint32_t t = (ph < 1600UL) ? ph : (3200UL - ph);
      br = (uint8_t)(4UL + (t * t * 72UL) / (1600UL * 1600UL));
    }
    led_br_pct = br;
  }
  if (!led_en)
    led_br_pct = 0;
}

static uint16_t tone_step_dur(SoundId_t id, uint8_t idx) {
  if (id == SND_CLICK || id == SND_NAV) {
    if (tone_seq[idx].on)
      return beep_dur_ms;
  } else if (id == SND_SELECT) {
    if (idx == 0)
      return beep_dur_ms;
    if (idx == 1)
      return (beep_dur_ms >= 50U) ? (uint16_t)(beep_dur_ms / 2U) : 25U;
    if (idx == 2)
      return (uint16_t)(beep_dur_ms + 15U);
  } else if (id == SND_CONN_1S || id == SND_CONN_2S || id == SND_CONN_3S) {
    if (tone_seq[idx].on)
      return beep_dur_ms;
    return (beep_dur_ms > 80U) ? beep_dur_ms : 80U;
  }
  return tone_seq[idx].dur_ms;
}

static void play_sound(SoundId_t id) {
  if (id == SND_FINISH_5) {
    buzz_force_full = 1;
    buzz_force_low = 0;
    tone_id = id;
    tone_seq = SEQ_FINISH_5;
    tone_len = 9;
    tone_idx = 0;
    buzz_active = tone_seq[0].on;
    buzzer_set_freq(tone_seq[0].on ? tone_seq[0].freq_hz : 0);
    tone_end_ms = uwTick + tone_seq[0].dur_ms;
    return;
  }
  if (buzzer_vol == 0)
    return;
  buzz_force_full = 0;
  buzz_force_low =
      (id == SND_CONN_1S || id == SND_CONN_2S || id == SND_CONN_3S);
  switch (id) {
  case SND_NAV:
    tone_seq = SEQ_NAV;
    tone_len = 2;
    break;
  case SND_CLICK:
    tone_seq = SEQ_CLICK;
    tone_len = 1;
    break;
  case SND_SELECT:
    tone_seq = SEQ_SELECT;
    tone_len = 3;
    break;
  case SND_START:
    tone_seq = SEQ_START;
    tone_len = 3;
    break;
  case SND_STOP:
    tone_seq = SEQ_STOP;
    tone_len = 3;
    break;
  case SND_IR_DONE:
    tone_seq = SEQ_IR_DONE;
    tone_len = 5;
    break;
  case SND_DONE:
    tone_seq = SEQ_DONE;
    tone_len = 5;
    break;
  case SND_FAULT:
    tone_seq = SEQ_FAULT;
    tone_len = 4;
    break;
  case SND_CONN_1S:
    tone_seq = SEQ_CONN_1S;
    tone_len = 1;
    break;
  case SND_CONN_2S:
    tone_seq = SEQ_CONN_2S;
    tone_len = 3;
    break;
  case SND_CONN_3S:
    tone_seq = SEQ_CONN_3S;
    tone_len = 5;
    break;
  case SND_NO_BATT:
    tone_seq = SEQ_NO_BATT;
    tone_len = 5;
    break;
  default:
    return;
  }
  tone_id = id;
  tone_idx = 0;
  buzz_active = tone_seq[0].on;
  buzzer_set_freq(tone_seq[0].on ? tone_seq[0].freq_hz : 0);
  tone_end_ms = uwTick + tone_step_dur(id, 0);
}

static void delay_ms(uint32_t ms) {
  uint32_t t = uwTick;
  while ((uwTick - t) < ms) {
  }
}

static void clear_nav_events(void) {
  __disable_irq();
  ev_left = 0;
  ev_right = 0;
  ev_left_rep = 0;
  ev_right_rep = 0;
  __enable_irq();
}

/* ========================================================================= */
/*  FLASH STORAGE (SECTOR 6 = SETTINGS, SECTOR 7 = LAST 5 TEST RESULTS)      */
/* ========================================================================= */
static uint32_t fnv1a_words(const void *p, uint32_t bytes) {
  const uint32_t *w = (const uint32_t *)p;
  uint32_t n = (bytes / 4U) - 1U;
  uint32_t h = 0x811C9DC5UL;
  for (uint32_t i = 0; i < n; i++) {
    h ^= w[i];
    h *= 0x01000193UL;
  }
  return h;
}

static uint8_t flash_wait(void) {
  uint32_t to = 4000000UL;
  while ((FLASH->SR & FLASH_SR_BSY) && --to) {
  }
  return (to > 0);
}

static uint8_t flash_write_sector(uint8_t sector, uint32_t addr,
                                  const void *buf, uint32_t bytes) {
  /* Force buzzer & TIM4 LOW before erasing Flash: STM32F411 single-bank erase
   * stalls SysTick for ~1s, which would otherwise hold PB12 HIGH! */
  uint8_t prev_buzz = buzz_active;
  buzz_active = 0;
  TIM4->CR1 &= ~TIM_CR1_CEN;
  BUZZER_LOW();

  if (!flash_wait()) {
    buzz_active = prev_buzz;
    return 0;
  }
  if (FLASH->CR & FLASH_CR_LOCK) {
    FLASH->KEYR = 0x45670123UL;
    FLASH->KEYR = 0xCDEF89ABUL;
  }
  FLASH->SR = 0xF3U;
  FLASH->CR = FLASH_CR_SER | ((uint32_t)sector << 3) | (2U << 8);
  FLASH->CR |= FLASH_CR_STRT;
  if (!flash_wait()) {
    FLASH->CR = FLASH_CR_LOCK;
    buzz_active = prev_buzz;
    return 0;
  }
  FLASH->CR &= ~(FLASH_CR_SER | (0xFU << 3));

  const uint32_t *src = (const uint32_t *)buf;
  volatile uint32_t *dst = (volatile uint32_t *)addr;
  FLASH->CR = FLASH_CR_PG | (2U << 8);
  for (uint32_t i = 0; i < (bytes / 4U); i++) {
    dst[i] = src[i];
    if (!flash_wait()) {
      FLASH->CR = FLASH_CR_LOCK;
      buzz_active = prev_buzz;
      return 0;
    }
  }
  FLASH->CR &= ~FLASH_CR_PG;
  FLASH->CR |= FLASH_CR_LOCK;
  buzz_active = prev_buzz;
  return 1;
}

static void mark_cfg_dirty(void) {
  cfg_dirty = 1;
  cfg_save_tick = uwTick + 1500UL;
}

static void init_default_profiles(void) {
  const uint16_t max_i[3] = {I_LIMIT_1S_MA, I_LIMIT_2S_MA, I_LIMIT_3S_MA};
  const uint16_t lion_vc[3] = {2800, 5500, 8200};
  const uint16_t lipo_vc[3] = {3300, 6600, 9900};
  for (uint8_t s = 0; s < 3; s++) {
    profiles[0][s].v_cut_mv = lion_vc[s];
    profiles[0][s].cell_min_cut_mv = 2800;
    profiles[0][s].i_set_ma = max_i[s];
    profiles[0][s].pad = 0;

    profiles[1][s].v_cut_mv = lipo_vc[s];
    profiles[1][s].cell_min_cut_mv = 3300;
    profiles[1][s].i_set_ma = max_i[s];
    profiles[1][s].pad = 0;
  }
}

static void sanitize_profiles(void) {
  const uint16_t max_i[3] = {I_LIMIT_1S_MA, I_LIMIT_2S_MA, I_LIMIT_3S_MA};
  const uint16_t def_vc[2][3] = {{2800, 5500, 8200}, {3300, 6600, 9900}};
  const uint16_t def_cm[2] = {2800, 3300};
  for (uint8_t ch = 0; ch < 2; ch++) {
    for (uint8_t s = 0; s < 3; s++) {
      uint16_t vmax = (uint16_t)((s + 1U) * 4250U);
      if (profiles[ch][s].v_cut_mv < V_CUT_MIN_MV ||
          profiles[ch][s].v_cut_mv > vmax)
        profiles[ch][s].v_cut_mv = def_vc[ch][s];
      if (profiles[ch][s].cell_min_cut_mv < C_MIN_MIN_MV ||
          profiles[ch][s].cell_min_cut_mv > C_MIN_MAX_MV)
        profiles[ch][s].cell_min_cut_mv = def_cm[ch];
      if (profiles[ch][s].i_set_ma < I_SET_MIN_MA ||
          profiles[ch][s].i_set_ma > max_i[s])
        profiles[ch][s].i_set_ma = max_i[s];
      profiles[ch][s].pad = 0;
    }
  }
}

static uint8_t norm_buzzer_pct(uint8_t raw) {
  if (raw == 0)
    return 0;
  if (raw == 1)
    return 30;
  if (raw == 2)
    return 60;
  if (raw == 3)
    return 100;
  if (raw > 100)
    return 100;
  return (uint8_t)(((raw + 5U) / 10U) * 10U);
}

static void cfg_load(void) {
  init_default_profiles();
  beep_dur_ms = 60;
  led_en = 1;
  light_mode = 0;
  const PersistCfg_t *f = (const PersistCfg_t *)FLASH_CFG_ADDR;
  if (f->magic == FLASH_CFG_MAGIC && f->version == 4U &&
      f->checksum == fnv1a_words(f, sizeof(PersistCfg_t))) {
    v_cal_pm = (f->v_cal_pm >= 950 && f->v_cal_pm <= 1080) ? f->v_cal_pm
                                                           : DEFAULT_VCAL_PM;
    app_mode = (f->app_mode == MODE_MONITOR) ? MODE_MONITOR : MODE_CAPACITY;
    mon_page = (f->mon_page <= 1) ? f->mon_page : 0;
    cap_page = (f->cap_page <= CP_IR && f->cap_page != CP_MENU)
                   ? (CapPage_t)f->cap_page
                   : CP_LIVE;
    chem_type = (f->chem_type == CHEM_LIPO) ? CHEM_LIPO : CHEM_LION;
    cell_cfg =
        (f->cell_cfg <= CELL_MAN_3S) ? (CellCfg_t)f->cell_cfg : CELL_AUTO;
    bal_test_en = f->bal_test_en ? 1 : 0;
    buzzer_vol = norm_buzzer_pct(f->buzzer_vol);
    done_alarm_en = f->done_alarm_en ? 1 : 0;
    led_en = f->led_en ? 1 : 0;
    light_mode = f->light_mode ? 1 : 0;
    set_low_v_mv = (f->set_low_v_mv >= 2500 && f->set_low_v_mv <= 3600)
                       ? f->set_low_v_mv
                       : 3200;
    set_high_v_mv = (f->set_high_v_mv >= 4100 && f->set_high_v_mv <= 4350)
                        ? f->set_high_v_mv
                        : 4250;
    set_delta_v_mv = (f->set_delta_v_mv >= 20 && f->set_delta_v_mv <= 200)
                         ? f->set_delta_v_mv
                         : 60;
    beep_dur_ms = (f->beep_dur_ms >= 5 && f->beep_dur_ms <= 250)
                      ? (uint16_t)(((f->beep_dur_ms + 2U) / 5U) * 5U)
                      : 60U;
    memcpy(profiles, f->profiles, sizeof(profiles));
    sanitize_profiles();
  } else {
    const PersistCfgV3_t *v3 = (const PersistCfgV3_t *)FLASH_CFG_ADDR;
    const PersistCfgV2_t *v2 = (const PersistCfgV2_t *)FLASH_CFG_ADDR;
    const PersistCfgV1_t *v1 = (const PersistCfgV1_t *)FLASH_CFG_ADDR;
    if (v3->magic == FLASH_CFG_MAGIC && v3->version == 3U &&
        v3->checksum == fnv1a_words(v3, sizeof(PersistCfgV3_t))) {
      v_cal_pm = (v3->v_cal_pm >= 950 && v3->v_cal_pm <= 1080)
                     ? v3->v_cal_pm
                     : DEFAULT_VCAL_PM;
      app_mode = (v3->app_mode == MODE_MONITOR) ? MODE_MONITOR : MODE_CAPACITY;
      mon_page = (v3->mon_page <= 1) ? v3->mon_page : 0;
      cap_page = (v3->cap_page <= CP_IR && v3->cap_page != CP_MENU)
                     ? (CapPage_t)v3->cap_page
                     : CP_LIVE;
      chem_type = (v3->chem_type == CHEM_LIPO) ? CHEM_LIPO : CHEM_LION;
      cell_cfg =
          (v3->cell_cfg <= CELL_MAN_3S) ? (CellCfg_t)v3->cell_cfg : CELL_AUTO;
      bal_test_en = v3->bal_test_en ? 1 : 0;
      buzzer_vol = norm_buzzer_pct(v3->buzzer_vol);
      done_alarm_en = v3->done_alarm_en ? 1 : 0;
      set_low_v_mv = (v3->set_low_v_mv >= 2500 && v3->set_low_v_mv <= 3600)
                         ? v3->set_low_v_mv
                         : 3200;
      set_high_v_mv = (v3->set_high_v_mv >= 4100 && v3->set_high_v_mv <= 4350)
                          ? v3->set_high_v_mv
                          : 4250;
      set_delta_v_mv = (v3->set_delta_v_mv >= 20 && v3->set_delta_v_mv <= 200)
                           ? v3->set_delta_v_mv
                           : 60;
      beep_dur_ms = (v3->beep_dur_ms >= 5 && v3->beep_dur_ms <= 250)
                        ? (uint16_t)(((v3->beep_dur_ms + 2U) / 5U) * 5U)
                        : 60U;
      memcpy(profiles, v3->profiles, sizeof(profiles));
      sanitize_profiles();
    } else if (v2->magic == FLASH_CFG_MAGIC && v2->version == 2U &&
               v2->checksum == fnv1a_words(v2, sizeof(PersistCfgV2_t))) {
      v_cal_pm = (v2->v_cal_pm >= 950 && v2->v_cal_pm <= 1080)
                     ? v2->v_cal_pm
                     : DEFAULT_VCAL_PM;
      app_mode = (v2->app_mode == MODE_MONITOR) ? MODE_MONITOR : MODE_CAPACITY;
      mon_page = (v2->mon_page <= 1) ? v2->mon_page : 0;
      cap_page = (v2->cap_page <= CP_IR && v2->cap_page != CP_MENU)
                     ? (CapPage_t)v2->cap_page
                     : CP_LIVE;
      chem_type = (v2->chem_type == CHEM_LIPO) ? CHEM_LIPO : CHEM_LION;
      cell_cfg =
          (v2->cell_cfg <= CELL_MAN_3S) ? (CellCfg_t)v2->cell_cfg : CELL_AUTO;
      bal_test_en = v2->bal_test_en ? 1 : 0;
      buzzer_vol = norm_buzzer_pct(v2->buzzer_vol);
      done_alarm_en = v2->done_alarm_en ? 1 : 0;
      set_low_v_mv = (v2->set_low_v_mv >= 2500 && v2->set_low_v_mv <= 3600)
                         ? v2->set_low_v_mv
                         : 3200;
      set_high_v_mv = (v2->set_high_v_mv >= 4100 && v2->set_high_v_mv <= 4350)
                          ? v2->set_high_v_mv
                          : 4250;
      set_delta_v_mv = (v2->set_delta_v_mv >= 20 && v2->set_delta_v_mv <= 200)
                           ? v2->set_delta_v_mv
                           : 60;
      memcpy(profiles, v2->profiles, sizeof(profiles));
      sanitize_profiles();
    } else if (v1->magic == FLASH_CFG_MAGIC_V1 && v1->version == 1U &&
               v1->checksum == fnv1a_words(v1, sizeof(PersistCfgV1_t))) {
      v_cal_pm = (v1->v_cal_pm >= 950 && v1->v_cal_pm <= 1080)
                     ? v1->v_cal_pm
                     : DEFAULT_VCAL_PM;
      app_mode = (v1->app_mode == MODE_MONITOR) ? MODE_MONITOR : MODE_CAPACITY;
      mon_page = (v1->mon_page <= 1) ? v1->mon_page : 0;
      cap_page = (v1->cap_page <= CP_IR && v1->cap_page != CP_MENU)
                     ? (CapPage_t)v1->cap_page
                     : CP_LIVE;
      chem_type = (v1->chem_type == CHEM_LIPO) ? CHEM_LIPO : CHEM_LION;
      cell_cfg =
          (v1->cell_cfg <= CELL_MAN_3S) ? (CellCfg_t)v1->cell_cfg : CELL_AUTO;
      bal_test_en = v1->bal_test_en ? 1 : 0;
      buzzer_vol = norm_buzzer_pct(v1->buzzer_vol);
      set_low_v_mv = (v1->set_low_v_mv >= 2500 && v1->set_low_v_mv <= 3600)
                         ? v1->set_low_v_mv
                         : 3200;
      set_high_v_mv = (v1->set_high_v_mv >= 4100 && v1->set_high_v_mv <= 4350)
                          ? v1->set_high_v_mv
                          : 4250;
      set_delta_v_mv = (v1->set_delta_v_mv >= 20 && v1->set_delta_v_mv <= 200)
                           ? v1->set_delta_v_mv
                           : 60;
      done_alarm_en = 1;
    } else {
      done_alarm_en = 1;
    }
    mark_cfg_dirty();
  }
  apply_theme(light_mode);
  uint8_t ch = (chem_type == CHEM_LIPO) ? 1U : 0U;
  uint8_t ci = (cell_cfg == CELL_MAN_1S)   ? 0U
               : (cell_cfg == CELL_MAN_2S) ? 1U
                                           : 2U;
  v_cut_mv = profiles[ch][ci].v_cut_mv;
  cell_min_cut_mv = profiles[ch][ci].cell_min_cut_mv;
  i_set_ma = profiles[ch][ci].i_set_ma;
}

static void cfg_save_now(void) {
  PersistCfg_t c;
  memset(&c, 0, sizeof(c));
  c.magic = FLASH_CFG_MAGIC;
  c.version = 4U;
  c.v_cal_pm = v_cal_pm;
  c.app_mode = (uint8_t)app_mode;
  c.mon_page = mon_page;
  c.cap_page = (cap_page == CP_MENU) ? (uint8_t)CP_LIVE : (uint8_t)cap_page;
  c.chem_type = (uint8_t)chem_type;
  c.cell_cfg = (uint8_t)cell_cfg;
  c.bal_test_en = bal_test_en;
  c.buzzer_vol = (uint8_t)buzzer_vol;
  c.done_alarm_en = done_alarm_en;
  c.set_low_v_mv = set_low_v_mv;
  c.set_high_v_mv = set_high_v_mv;
  c.set_delta_v_mv = set_delta_v_mv;
  c.beep_dur_ms = beep_dur_ms;
  c.led_en = led_en;
  c.light_mode = light_mode;
  memcpy(c.profiles, profiles, sizeof(profiles));
  c.checksum = fnv1a_words(&c, sizeof(c));
  if (memcmp((const void *)FLASH_CFG_ADDR, &c, sizeof(c)) != 0) {
    flash_write_sector(6, FLASH_CFG_ADDR, &c, sizeof(c));
  }
  cfg_dirty = 0;
}

static void hist_load(void) {
  const HistoryStore_t *f = (const HistoryStore_t *)FLASH_HIST_ADDR;
  if (f->magic == FLASH_HIST_MAGIC && f->count <= MAX_RESULTS &&
      f->checksum == fnv1a_words(f, sizeof(HistoryStore_t))) {
    memcpy(&hist, f, sizeof(hist));
  } else {
    memset(&hist, 0, sizeof(hist));
    hist.magic = FLASH_HIST_MAGIC;
  }
}

static void hist_push_and_save(const TestResult_t *r) {
  for (int i = MAX_RESULTS - 1; i > 0; i--)
    hist.items[i] = hist.items[i - 1];
  hist.items[0] = *r;
  if (hist.count < MAX_RESULTS)
    hist.count++;
  hist.magic = FLASH_HIST_MAGIC;
  hist.checksum = fnv1a_words(&hist, sizeof(hist));
  flash_write_sector(7, FLASH_HIST_ADDR, &hist, sizeof(hist));
}

/* ========================================================================= */
/*  PERIPHERALS                                                              */
/* ========================================================================= */
static void clock_init(void) {
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  PWR->CR |= PWR_CR_VOS;
  RCC->CR |= RCC_CR_HSEON;
  uint32_t to = 500000;
  while (!(RCC->CR & RCC_CR_HSERDY) && --to) {
  }
  FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN |
               FLASH_ACR_LATENCY_3WS;
  if (RCC->CR & RCC_CR_HSERDY)
    RCC->PLLCFGR = (25U << 0) | (192U << 6) | (0U << 16) |
                   RCC_PLLCFGR_PLLSRC_HSE | (4U << 24);
  else
    RCC->PLLCFGR = (16U << 0) | (192U << 6) | (0U << 16) | (4U << 24);
  RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {
  }
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
  }
  SystemCoreClock = 96000000UL;
  SysTick_Config(SystemCoreClock / 1000UL);
}

static void gpio_init(void) {
  RCC->AHB1ENR |=
      RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
  GPIOA->MODER |= (3U << 0) | (3U << 2) | (3U << 4) | (3U << 8) | (3U << 10);
  GPIOA->PUPDR &= ~((3U << 0) | (3U << 2) | (3U << 4) | (3U << 8) | (3U << 10));
  GPIOA->MODER = (GPIOA->MODER & ~(3U << 16)) | (2U << 16);
  GPIOA->OSPEEDR |= (2U << 16);
  GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFU << 0)) | (1U << 0);
  GPIOA->MODER = (GPIOA->MODER & ~(3U << 30)) | (2U << 30);
  GPIOA->OSPEEDR |= (2U << 30);
  GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFU << 28)) | (1U << 28);
  GPIOB->MODER =
      (GPIOB->MODER & ~((3U << 6) | (3U << 10))) | (2U << 6) | (2U << 10);
  GPIOB->OSPEEDR |= (3U << 6) | (3U << 10);
  GPIOB->AFR[0] = (GPIOB->AFR[0] & ~((0xFU << 12) | (0xFU << 20))) |
                  (5U << 12) | (5U << 20);
  GPIOB->BSRR =
      (1U << 4) | (1U << 7) | (1U << 9) | (1U << (6 + 16)) | (1U << (12 + 16));
  GPIOB->MODER = (GPIOB->MODER & ~((3U << 8) | (3U << 12) | (3U << 14) |
                                   (3U << 18) | (3U << 24))) |
                 (1U << 8) | (1U << 12) | (1U << 14) | (1U << 18) | (1U << 24);
  GPIOB->OSPEEDR |= (3U << 8) | (3U << 12) | (3U << 14) | (3U << 18);
  GPIOB->MODER &= ~((3U << 26) | (3U << 28) | (3U << 30));
  GPIOB->PUPDR = (GPIOB->PUPDR & ~((3U << 26) | (3U << 28) | (3U << 30))) |
                 (1U << 26) | (1U << 28) | (1U << 30);
  GPIOC->MODER = (GPIOC->MODER & ~(3U << 26)) | (1U << 26);
  GPIOC->BSRR = (1U << 13);
}

static void pwm_init(void) {
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
  TIM2->PSC = 0;
  TIM2->ARR = 999;
  TIM2->CCR1 = 0;
  TIM2->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
  TIM2->CCER = TIM_CCER_CC1E;
  TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
  TIM2->EGR = TIM_EGR_UG;

  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
  TIM1->PSC = 959;
  TIM1->ARR = 999;
  TIM1->CCR1 = 0;
  TIM1->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
  TIM1->CCER = TIM_CCER_CC1E;
  TIM1->BDTR = TIM_BDTR_MOE;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
  TIM1->EGR = TIM_EGR_UG;
}

static void set_load_pwm_ma(uint32_t ma) {
  uint32_t ccr = (ma * 1000UL) / VREF_MV;
  TIM2->CCR1 = (ccr > 999UL) ? 999UL : ccr;
}

static void set_fan_pwm_pct(uint8_t pct) {
  if (pct > 100)
    pct = 100;
  TIM1->CCR1 = (uint32_t)pct * 10UL;
}

static void adc_init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
  ADC->CCR = ADC_CCR_ADCPRE_1 | ADC_CCR_ADCPRE_0;
  ADC1->SMPR2 = (7U << 0) | (7U << 3) | (7U << 6) | (7U << 12) | (7U << 15);
  ADC1->CR2 = ADC_CR2_ADON;
  delay_ms(5);
}

static uint16_t adc_read_avg(uint8_t ch, uint16_t samples) {
  uint32_t sum = 0;
  ADC1->SQR1 = 0;
  ADC1->SQR3 = ch & 0x1F;
  /* Dummy sample after mux switch with timeout safety */
  uint32_t to = 50000;
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  while (!(ADC1->SR & ADC_SR_EOC) && --to) {
  }
  (void)ADC1->DR;
  for (uint16_t i = 0; i < samples; i++) {
    to = 50000;
    ADC1->SR = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC) && --to) {
    }
    sum += (ADC1->DR & 0x0FFF);
  }
  return (uint16_t)(sum / samples);
}

static uint32_t read_load_v_raw_mv(uint16_t samples) {
  uint16_t raw = adc_read_avg(4, samples);
  uint32_t base_mv = (((uint32_t)raw * VREF_MV) / 4095UL) *
                     (DIV_TOP_K + DIV_BOT_K) / DIV_BOT_K;
  return (base_mv * (uint32_t)v_cal_pm) / 1000UL;
}

static uint32_t read_load_i_raw_ma(uint16_t samples) {
  return ((uint32_t)adc_read_avg(5, samples) * VREF_MV) / 4095UL;
}

/* ========================================================================= */
/*  SPI1 + ST7735 + LINE/GRADIENT GRAPH PRIMITIVES                           */
/* ========================================================================= */
static void spi1_init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
  SPI1->CR1 =
      SPI_CR1_MSTR | SPI_CR1_BR_1 | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE;
  (void)SPI1->SR;
  (void)SPI1->DR;
}

static inline void tft_byte(uint8_t d) {
  while (!(SPI1->SR & SPI_SR_TXE)) {
  }
  *(volatile uint8_t *)&SPI1->DR = d;
  while (!(SPI1->SR & SPI_SR_RXNE)) {
  }
  (void)SPI1->DR;
}

static void tft_cmd(uint8_t c) {
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_DC_LOW();
  TFT_CS_LOW();
  tft_byte(c);
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_CS_HIGH();
}

static void tft_data(uint8_t d) {
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_DC_HIGH();
  TFT_CS_LOW();
  tft_byte(d);
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_CS_HIGH();
}

static void tft_window(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
  tft_cmd(0x2A);
  tft_data(0);
  tft_data(x0);
  tft_data(0);
  tft_data(x1);
  tft_cmd(0x2B);
  tft_data(0);
  tft_data(y0);
  tft_data(0);
  tft_data(y1);
  tft_cmd(0x2C);
}

static void tft_push_buf(uint16_t *buf, uint32_t n) {
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_DC_HIGH();
  TFT_CS_LOW();
  /* Pipelined TXE writes for silky-fast graph/card pushes */
  for (uint32_t i = 0; i < n; i++) {
    uint16_t px = buf[i];
    while (!(SPI1->SR & SPI_SR_TXE)) {
    }
    *(volatile uint8_t *)&SPI1->DR = (uint8_t)(px >> 8);
    while (!(SPI1->SR & SPI_SR_TXE)) {
    }
    *(volatile uint8_t *)&SPI1->DR = (uint8_t)(px & 0xFF);
  }
  while (SPI1->SR & SPI_SR_BSY) {
  }
  (void)SPI1->DR;
  (void)SPI1->SR;
  TFT_CS_HIGH();
}

static void tft_fill(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t col) {
  if (x >= TFT_WIDTH || y >= TFT_HEIGHT || w == 0 || h == 0)
    return;
  if ((x + w) > TFT_WIDTH)
    w = (uint8_t)(TFT_WIDTH - x);
  if ((y + h) > TFT_HEIGHT)
    h = (uint8_t)(TFT_HEIGHT - y);
  tft_window(x, y, (uint8_t)(x + w - 1), (uint8_t)(y + h - 1));
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_DC_HIGH();
  TFT_CS_LOW();
  uint8_t hi = (uint8_t)(col >> 8), lo = (uint8_t)(col & 0xFF);
  uint32_t tot = (uint32_t)w * h;
  for (uint32_t i = 0; i < tot; i++) {
    while (!(SPI1->SR & SPI_SR_TXE)) {
    }
    *(volatile uint8_t *)&SPI1->DR = hi;
    while (!(SPI1->SR & SPI_SR_TXE)) {
    }
    *(volatile uint8_t *)&SPI1->DR = lo;
  }
  while (SPI1->SR & SPI_SR_BSY) {
  }
  (void)SPI1->DR;
  (void)SPI1->SR;
  TFT_CS_HIGH();
}

static void tft_char(uint8_t x, uint8_t y, char c, uint16_t fg, uint16_t bg) {
  if (c >= 'a' && c <= 'z')
    c -= 32;
  if (c < 32 || c > 90)
    c = ' ';
  uint8_t idx = (uint8_t)(c - 32);
  tft_window(x, y, (uint8_t)(x + 5), (uint8_t)(y + 7));
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_DC_HIGH();
  TFT_CS_LOW();
  for (uint8_t r = 0; r < 8; r++) {
    for (uint8_t cl = 0; cl < 6; cl++) {
      uint16_t p =
          (cl < 5 && r < 7 && ((font5x7[idx][cl] >> r) & 1U)) ? fg : bg;
      tft_byte((uint8_t)(p >> 8));
      tft_byte((uint8_t)(p & 0xFF));
    }
  }
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_CS_HIGH();
}

static void tft_str(uint8_t x, uint8_t y, const char *s, uint16_t fg,
                    uint16_t bg) {
  while (*s && x + 6 <= TFT_WIDTH) {
    tft_char(x, y, *s++, fg, bg);
    x = (uint8_t)(x + 6);
  }
}

static void tft_glyph5x7(uint8_t x, uint8_t y, const uint8_t *g, uint16_t fg,
                         uint16_t bg) {
  tft_window(x, y, (uint8_t)(x + 5), (uint8_t)(y + 7));
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_DC_HIGH();
  TFT_CS_LOW();
  for (uint8_t r = 0; r < 8; r++) {
    for (uint8_t cl = 0; cl < 6; cl++) {
      uint16_t p = (cl < 5 && r < 7 && ((g[cl] >> r) & 1U)) ? fg : bg;
      tft_byte((uint8_t)(p >> 8));
      tft_byte((uint8_t)(p & 0xFF));
    }
  }
  while (SPI1->SR & SPI_SR_BSY) {
  }
  TFT_CS_HIGH();
}

/* Draws crisp lowercase 'm' + ohm symbol (mΩ) */
static void tft_mohm(uint8_t x, uint8_t y, uint16_t fg, uint16_t bg) {
  tft_glyph5x7(x, y, glyph_m_lower, fg, bg);
  tft_glyph5x7((uint8_t)(x + 6), y, glyph_ohm, fg, bg);
}

/* Draws crisp 'C' + subscript 1/2/3 + ':' so it never blends into voltage! */
static uint8_t tft_cell_lbl(uint8_t x, uint8_t y, uint8_t idx, uint16_t fg,
                            uint16_t bg) {
  tft_char(x, y, 'C', fg, bg);
  tft_glyph5x7((uint8_t)(x + 6), y, glyph_sub[idx % 3], fg, bg);
  tft_char((uint8_t)(x + 11), y, ':', fg, bg);
  return (uint8_t)(x + 16);
}

static const MonoGlyph_t *mono_find(const MonoGlyph_t *tbl, uint8_t count,
                                    char c) {
  for (uint8_t i = 0; i < count; i++)
    if (tbl[i].ch == (uint8_t)c)
      return &tbl[i];
  return NULL;
}

static uint8_t tft_mono_str(uint8_t x, uint8_t y, const char *s,
                            const MonoGlyph_t *tbl, uint8_t count,
                            const uint8_t *data, uint8_t fh, uint8_t sp_adv,
                            uint16_t fg, uint16_t bg) {
  while (*s) {
    char c = *s++;
    if (c == ' ') {
      if (x + sp_adv <= TFT_WIDTH)
        tft_fill(x, y, sp_adv, fh, bg);
      x = (uint8_t)(x + sp_adv);
      continue;
    }
    const MonoGlyph_t *g = mono_find(tbl, count, c);
    if (!g)
      continue;
    uint8_t bw = g->adv;
    if (x + bw > TFT_WIDTH || y + g->h > TFT_HEIGHT)
      break;
    uint8_t xpad = (bw > g->w) ? (uint8_t)((bw - g->w) / 2) : 0;
    uint8_t rb = (uint8_t)((g->w + 7) / 8);
    tft_window(x, y, (uint8_t)(x + bw - 1), (uint8_t)(y + g->h - 1));
    while (SPI1->SR & SPI_SR_BSY) {
    }
    TFT_DC_HIGH();
    TFT_CS_LOW();
    for (uint8_t ry = 0; ry < g->h; ry++) {
      const uint8_t *rp = data + g->offset + (ry * rb);
      for (uint8_t bx = 0; bx < bw; bx++) {
        uint16_t p = bg;
        if (bx >= xpad && (bx - xpad) < g->w) {
          uint8_t gx = (uint8_t)(bx - xpad);
          if (rp[gx >> 3] & (0x80U >> (gx & 7)))
            p = fg;
        }
        tft_byte((uint8_t)(p >> 8));
        tft_byte((uint8_t)(p & 0xFF));
      }
    }
    while (SPI1->SR & SPI_SR_BSY) {
    }
    TFT_CS_HIGH();
    x = (uint8_t)(x + bw);
  }
  return x;
}

static void tft_hero(uint8_t x, uint8_t y, const char *s, uint16_t fg,
                     uint16_t bg) {
  tft_mono_str(x, y, s, mono_hero_glyphs, mono_hero_COUNT, mono_hero_data,
               mono_hero_HEIGHT, mono_hero_DADV, fg, bg);
}

static uint8_t tft_med(uint8_t x, uint8_t y, const char *s, uint16_t fg,
                       uint16_t bg) {
  return tft_mono_str(x, y, s, mono_med_glyphs, mono_med_COUNT, mono_med_data,
                      mono_med_HEIGHT, mono_med_DADV, fg, bg);
}

static void tft_tile(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t fill,
                     uint16_t border, uint16_t accent, uint8_t left_bar) {
  tft_fill((uint8_t)(x + 1), y, (uint8_t)(w - 2), 1, border);
  tft_fill((uint8_t)(x + 1), (uint8_t)(y + h - 1), (uint8_t)(w - 2), 1, border);
  tft_fill(x, (uint8_t)(y + 1), 1, (uint8_t)(h - 2), border);
  tft_fill((uint8_t)(x + w - 1), (uint8_t)(y + 1), 1, (uint8_t)(h - 2), border);
  tft_fill((uint8_t)(x + 1), (uint8_t)(y + 1), (uint8_t)(w - 2),
           (uint8_t)(h - 2), fill);
  if (accent != border) {
    if (left_bar)
      tft_fill((uint8_t)(x + 1), (uint8_t)(y + 2), 3, (uint8_t)(h - 4), accent);
    else
      tft_fill((uint8_t)(x + 2), (uint8_t)(y + 1), (uint8_t)(w - 4), 2, accent);
  }
}

static void tft_pill(uint8_t x, uint8_t y, const char *txt, uint16_t fg,
                     uint16_t bg) {
  uint8_t w = (uint8_t)(strlen(txt) * 6 + 4);
  tft_fill(x, y, w, 10, bg);
  tft_str((uint8_t)(x + 2), (uint8_t)(y + 1), txt, fg, bg);
}

static void tft_page_dots(uint8_t x, uint8_t y, uint8_t total, uint8_t active) {
  for (uint8_t i = 0; i < total; i++)
    tft_fill((uint8_t)(x + i * 7), y, (i == active) ? 5 : 4, 4,
             (i == active) ? C_CYAN : C_BORDER);
}

static inline uint16_t dim565(uint16_t col) {
  if (!light_mode)
    return (uint16_t)(((col >> 2) & 0x1CE7) + 0x0841);
  /* Crisp soft pastel tint under graph curve on White theme */
  uint16_t r = (uint16_t)(((col >> 11) & 0x1F) + 3U * 0x1FU) >> 2;
  uint16_t g = (uint16_t)(((col >> 5) & 0x3F) + 3U * 0x3FU) >> 2;
  uint16_t b = (uint16_t)((col & 0x1F) + 3U * 0x1FU) >> 2;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

static void buf_plot(uint16_t *buf, uint16_t w, uint16_t h, int x, int y,
                     uint16_t col) {
  if (x >= 0 && x < (int)w && y >= 0 && y < (int)h)
    buf[y * w + x] = col;
}

static void buf_line(uint16_t *buf, uint16_t w, uint16_t h, int x0, int y0,
                     int x1, int y1, uint16_t col, uint8_t thick) {
  int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
  int sx = (x0 < x1) ? 1 : -1;
  int dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    buf_plot(buf, w, h, x0, y0, col);
    if (thick) {
      buf_plot(buf, w, h, x0, y0 + 1, col);
    }
    if (x0 == x1 && y0 == y1)
      break;
    int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

static uint16_t ir_color_ramp(uint16_t mohm) {
  if (mohm < 100)
    return C_LIME;
  if (mohm < 180)
    return C_CYAN;
  if (mohm < 280)
    return C_ORANGE;
  return C_RED;
}

static void tft_init(void) {
  TFT_BL_HIGH();
  TFT_RST_HIGH();
  delay_ms(20);
  TFT_RST_LOW();
  delay_ms(50);
  TFT_RST_HIGH();
  delay_ms(150);
  tft_cmd(0x01);
  delay_ms(120);
  tft_cmd(0x11);
  delay_ms(150);
  tft_cmd(0xB1);
  tft_data(0x01);
  tft_data(0x2C);
  tft_data(0x2D);
  tft_cmd(0xB4);
  tft_data(0x07);
  tft_cmd(0xC0);
  tft_data(0xA2);
  tft_data(0x02);
  tft_data(0x84);
  tft_cmd(0xC1);
  tft_data(0xC5);
  tft_cmd(0xC5);
  tft_data(0x0E);
  tft_cmd(0x3A);
  tft_data(0x05);
  tft_cmd(0x36);
  tft_data(0xA0);
  tft_cmd(0x29);
  delay_ms(50);
  tft_fill(0, 0, TFT_WIDTH, TFT_HEIGHT, C_BG);
}

static void tft_tile_border(uint8_t x, uint8_t y, uint8_t w, uint8_t h,
                            uint16_t border, uint16_t accent,
                            uint8_t left_bar) {
  tft_fill((uint8_t)(x + 1), y, (uint8_t)(w - 2), 1, border);
  tft_fill((uint8_t)(x + 1), (uint8_t)(y + h - 1), (uint8_t)(w - 2), 1, border);
  tft_fill(x, (uint8_t)(y + 1), 1, (uint8_t)(h - 2), border);
  tft_fill((uint8_t)(x + w - 1), (uint8_t)(y + 1), 1, (uint8_t)(h - 2), border);
  if (accent != border) {
    if (left_bar)
      tft_fill((uint8_t)(x + 1), (uint8_t)(y + 2), 3, (uint8_t)(h - 4), accent);
    else
      tft_fill((uint8_t)(x + 2), (uint8_t)(y + 1), (uint8_t)(w - 4), 2, accent);
  }
}

/* Draws one 5x7 ASCII string directly into a RAM framebuffer (zero flicker!) */
static void buf_str5x7(uint16_t *buf, uint16_t bw, uint16_t bh, uint8_t x,
                       uint8_t y, const char *s, uint16_t fg) {
  while (*s) {
    char c = *s++;
    if (c >= 'a' && c <= 'z')
      c -= 32;
    if (c < 32 || c > 90)
      c = ' ';
    uint8_t idx = (uint8_t)(c - 32);
    for (uint8_t cl = 0; cl < 5; cl++) {
      uint8_t bits = font5x7[idx][cl];
      for (uint8_t r = 0; r < 7; r++) {
        if ((bits >> r) & 1U)
          buf_plot(buf, bw, bh, x + cl, y + r, fg);
      }
    }
    x = (uint8_t)(x + 6);
  }
}

/* Atomic menu row renderer using shared gfx_buf (152x14 = 2128 px) */
static void draw_menu_row_atomic(uint8_t y, const char *lbl, const char *val,
                                 uint16_t fill, uint16_t border, uint16_t acc,
                                 uint16_t lcol, uint16_t vcol, uint8_t sel) {
  const uint16_t w = 152, h = 14;
  for (uint32_t i = 0; i < (uint32_t)w * h; i++)
    gfx_buf[i] = fill;
  for (uint16_t x = 1; x < w - 1; x++) {
    gfx_buf[x] = border;
    gfx_buf[(h - 1) * w + x] = border;
  }
  for (uint16_t ry = 1; ry < h - 1; ry++) {
    gfx_buf[ry * w] = border;
    gfx_buf[ry * w + (w - 1)] = border;
  }
  /* Round 4 corners cleanly with C_BG */
  gfx_buf[0] = gfx_buf[w - 1] = C_BG;
  gfx_buf[(h - 1) * w] = gfx_buf[(h - 1) * w + (w - 1)] = C_BG;

  if (sel) {
    for (uint16_t ry = 2; ry < h - 2; ry++) {
      gfx_buf[ry * w + 1] = acc;
      gfx_buf[ry * w + 2] = acc;
      gfx_buf[ry * w + 3] = acc;
    }
  }
  buf_str5x7(gfx_buf, w, h, 7, 3, lbl, lcol);
  uint8_t vw = (uint8_t)(strlen(val) * 6);
  uint8_t vx = (vw < 72) ? (uint8_t)(w - 6 - vw) : 76;
  buf_str5x7(gfx_buf, w, h, vx, 3, val, vcol);

  tft_window(2, y, (uint8_t)(2 + w - 1), (uint8_t)(y + h - 1));
  tft_push_buf(gfx_buf, (uint32_t)w * h);
}

/* Invisible background ST7735 wake & orientation refresh every 3s:
 * Sends ONLY non-destructive wake/format/orientation/ON commands (NO SWRESET,
 * NO VCOM/power-booster reset, NO screen clear!) so there is ZERO blink when
 * connected, yet a freshly reconnected TFT wakes immediately! */
static void tft_silent_refresh(void) {
  tft_cmd(0x11);
  tft_cmd(0x3A);
  tft_data(0x05);
  tft_cmd(0x36);
  tft_data(0xA0);
  tft_cmd(0x29);
  TFT_BL_HIGH();
  inplace_refresh = 1;
  need_redraw = 1;
}

/* ========================================================================= */
/*  CORE LOGIC: CELLS, LIMITS, SOC %, FAN, CAPACITY, DC-IR SWEEP             */
/* ========================================================================= */
static uint8_t prof_cell_idx(uint8_t s_count) {
  if (s_count <= 1)
    return 0;
  if (s_count == 2)
    return 1;
  return 2;
}

static void store_active_profile(uint8_t s_count) {
  if (s_count == 0)
    return;
  uint8_t ch = (chem_type == CHEM_LIPO) ? 1U : 0U;
  uint8_t ci = prof_cell_idx(s_count);
  profiles[ch][ci].v_cut_mv = (uint16_t)v_cut_mv;
  profiles[ch][ci].cell_min_cut_mv = (uint16_t)cell_min_cut_mv;
  profiles[ch][ci].i_set_ma = (uint16_t)i_set_ma;
  sanitize_profiles();
}

static void apply_auto_cutoffs(uint8_t s_count) {
  if (s_count == 0)
    return;
  uint8_t ch = (chem_type == CHEM_LIPO) ? 1U : 0U;
  uint8_t ci = prof_cell_idx(s_count);
  v_cut_mv = profiles[ch][ci].v_cut_mv;
  cell_min_cut_mv = profiles[ch][ci].cell_min_cut_mv;
  mark_cfg_dirty();
}

static void apply_default_current(uint8_t s_count) {
  if (s_count == 0)
    return;
  uint8_t ch = (chem_type == CHEM_LIPO) ? 1U : 0U;
  uint8_t ci = prof_cell_idx(s_count);
  i_set_ma = profiles[ch][ci].i_set_ma;
  if (cap_state == CAP_RUNNING)
    set_load_pwm_ma(i_set_ma);
}

static uint8_t infer_cells_from_mv(uint32_t mv) {
  if (mv > 8650UL)
    return 3;
  if (mv > 4500UL)
    return 2;
  if (mv >= 1500UL)
    return 1;
  return 0;
}

static uint8_t get_dut_cells(void) {
  if (cell_cfg == CELL_MAN_1S)
    return 1;
  if (cell_cfg == CELL_MAN_2S)
    return 2;
  if (cell_cfg == CELL_MAN_3S)
    return 3;
  if (main_cells > 0 && (dual_batt || auto_cells == 0))
    return main_cells;
  return auto_cells;
}

static uint32_t get_jst_total_mv(void) {
  uint32_t s = 0;
  for (uint8_t c = 0; c < auto_cells; c++)
    s += smooth_mv[c];
  return s;
}

static void update_cell_count(void) {
  if (smooth_mv[0] >= CELL_DETECT_MV && smooth_mv[1] >= CELL_DETECT_MV &&
      smooth_mv[2] >= CELL_DETECT_MV)
    auto_cells = 3;
  else if (smooth_mv[0] >= CELL_DETECT_MV && smooth_mv[1] >= CELL_DETECT_MV)
    auto_cells = 2;
  else if (smooth_mv[0] >= CELL_DETECT_MV)
    auto_cells = 1;
  else
    auto_cells = 0;

  if (cell_cfg == CELL_AUTO)
    active_cells = auto_cells;
  else if (cell_cfg == CELL_MAN_1S)
    active_cells = 1;
  else if (cell_cfg == CELL_MAN_2S)
    active_cells = 2;
  else
    active_cells = 3;
  battery_connected = (active_cells > 0);
}

static void update_dual_batt(void) {
  uint32_t jst_mv = get_jst_total_mv();
  main_cells = infer_cells_from_mv(load_v_filt_mv);

  uint8_t want_dual = dual_batt;
  if (auto_cells == 0 || load_v_filt_mv < 1500UL) {
    want_dual = 0;
  } else {
    uint32_t diff = (jst_mv > load_v_filt_mv) ? (jst_mv - load_v_filt_mv)
                                              : (load_v_filt_mv - jst_mv);
    uint32_t ref = (jst_mv > load_v_filt_mv) ? jst_mv : load_v_filt_mv;
    /* 10% tolerance (~1.0-1.26V on 3S), 350mV floor for 1S */
    uint32_t tol_enter = (ref * 10UL) / 100UL;
    if (tol_enter < 350UL)
      tol_enter = 350UL;
    uint32_t tol_exit = (tol_enter * 75UL) / 100UL;

    if (!dual_batt && diff > tol_enter)
      want_dual = 1;
    else if (dual_batt && diff < tol_exit)
      want_dual = 0;
  }

  /* Lock dual mode while discharging or paused */
  if ((cap_state == CAP_RUNNING || cap_state == CAP_PAUSED) && dual_batt)
    want_dual = 1;

  if (want_dual != dual_batt) {
    if (++dual_cnt >= 3) { /* ~300 ms debounce */
      dual_cnt = 0;
      dual_batt = want_dual;
      if (dual_batt)
        ir_cell_cnt = 0;
      reset_ui_cache();
      if (app_mode == MODE_CAPACITY && cap_page == CP_LIVE)
        need_redraw = 1;
    }
  } else {
    dual_cnt = 0;
  }

  /* Auto-manage BAL & DUT cutoffs/current when CELL_AUTO */
  if (cell_cfg == CELL_AUTO) {
    uint8_t bal_ok = (auto_cells > 0 && !dual_batt) ? 1 : 0;
    if (bal_ok != last_bal_conn) {
      last_bal_conn = bal_ok;
      bal_test_en = bal_ok;
      mark_cfg_dirty();
    }
    uint8_t dut = get_dut_cells();
    if (dut > 0 &&
        (dut != last_dut_cells ||
         (load_v_filt_mv >= 1500UL && v_cut_mv > (uint32_t)dut * 4250UL))) {
      last_dut_cells = dut;
      if (cap_state != CAP_RUNNING && cap_state != CAP_PAUSED) {
        apply_auto_cutoffs(dut);
        apply_default_current(dut);
      }
    }
  }

  /* Short low-volume connect chirp: 1 beep=1S, 2=2S, 3=3S */
  {
    uint8_t dut_now = get_dut_cells();
    if (!conn_boot_done) {
      if (uwTick >= 800UL) {
        conn_boot_done = 1;
        conn_beep_last = dut_now;
        conn_beep_cand = dut_now;
      }
    } else if (cap_state != CAP_RUNNING && cap_state != CAP_PAUSED &&
               !ir_running) {
      if (dut_now != conn_beep_cand) {
        conn_beep_cand = dut_now;
        conn_beep_cnt = 0;
      } else if (dut_now != conn_beep_last) {
        if (++conn_beep_cnt >= 4) {
          conn_beep_cnt = 0;
          conn_beep_last = dut_now;
          if (dut_now >= 1 && dut_now <= 3 && tone_seq == NULL) {
            play_sound((dut_now == 1)   ? SND_CONN_1S
                       : (dut_now == 2) ? SND_CONN_2S
                                        : SND_CONN_3S);
          }
        }
      }
    }
  }
}

static uint32_t get_max_i(void) {
  uint8_t s = get_dut_cells();
  if (s == 0)
    s = infer_cells_from_mv(load_v_filt_mv);
  if (s == 0)
    s = 1;
  return (s == 1) ? I_LIMIT_1S_MA : (s == 2) ? I_LIMIT_2S_MA : I_LIMIT_3S_MA;
}

static void clamp_iset(void) {
  uint32_t mx = get_max_i();
  if (i_set_ma > mx) {
    i_set_ma = mx;
    if (cap_state == CAP_RUNNING)
      set_load_pwm_ma(i_set_ma);
  }
  if (i_set_ma < I_SET_MIN_MA)
    i_set_ma = I_SET_MIN_MA;
}

typedef struct {
  uint16_t mv;
  uint8_t pct;
} SocPt_t;

/* Li-ion uniform 10% scale: 4.20V=100%, 3.60V=50%, 2.80V=0%
 * (120 mV per 10% above 3.60V; 160 mV per 10% below 3.60V) */
static const SocPt_t SOC_LION[] = {
    {4200, 100}, {4080, 90}, {3960, 80}, {3840, 70}, {3720, 60}, {3600, 50},
    {3440, 40},  {3280, 30}, {3120, 20}, {2960, 10}, {2800, 0}};

static const SocPt_t SOC_LIPO[] = {
    {4200, 100}, {4150, 95}, {4110, 90}, {4080, 85}, {4020, 78}, {3980, 72},
    {3950, 67},  {3910, 60}, {3870, 53}, {3840, 46}, {3800, 39}, {3770, 32},
    {3730, 22},  {3680, 12}, {3600, 5},  {3500, 2},  {3400, 0}};

static uint8_t ocv_to_pct(uint32_t vc_mv, const SocPt_t *tbl, uint8_t n) {
  if (vc_mv >= tbl[0].mv)
    return 100;
  if (vc_mv <= tbl[n - 1].mv)
    return 0;
  for (uint8_t i = 0; i < (uint8_t)(n - 1); i++) {
    if (vc_mv >= tbl[i + 1].mv) {
      uint32_t dv = (uint32_t)(tbl[i].mv - tbl[i + 1].mv);
      uint32_t dp = (uint32_t)(tbl[i].pct - tbl[i + 1].pct);
      return (uint8_t)(tbl[i + 1].pct + (((vc_mv - tbl[i + 1].mv) * dp) / dv));
    }
  }
  return 0;
}

/* Sag-compensated realistic SOC % (OCV curve lookup for LI-ION & LIPO) */
static uint8_t calc_batt_pct(void) {
  uint32_t vc = 0;
  uint32_t n_cells = 0;

  /* In Capacity mode with 2 separate batteries (or no JST), use main terminal!
   */
  if (app_mode == MODE_CAPACITY && (dual_batt || active_cells == 0)) {
    n_cells = get_dut_cells();
    if (n_cells == 0)
      n_cells = infer_cells_from_mv(load_v_disp_mv);
    if (n_cells == 0 || load_v_disp_mv < 1500UL)
      return 0;
    vc = load_v_disp_mv / n_cells;
  } else if (active_cells > 0) {
    uint32_t s = 0;
    n_cells = active_cells;
    for (uint8_t i = 0; i < active_cells; i++)
      s += smooth_mv[i];
    vc = s / active_cells;
  } else if (load_v_disp_mv >= 1500UL) {
    n_cells = infer_cells_from_mv(load_v_disp_mv);
    vc = load_v_disp_mv / n_cells;
  } else
    return 0;

  /* Compensate terminal voltage sag while discharging */
  if (cap_state == CAP_RUNNING && load_i_filt_ma >= 100 && n_cells > 0) {
    uint32_t r_est = (live_ir_mohm > 0)
                         ? live_ir_mohm
                         : (ir_avg_mohm > 0 ? ir_avg_mohm : 80UL);
    uint32_t sag_per_cell = (load_i_filt_ma * r_est) / (1000UL * n_cells);
    if (sag_per_cell > 300UL)
      sag_per_cell = 300UL;
    vc += sag_per_cell;
  }

  if (chem_type == CHEM_LIPO)
    return ocv_to_pct(vc, SOC_LIPO,
                      (uint8_t)(sizeof(SOC_LIPO) / sizeof(SOC_LIPO[0])));
  return ocv_to_pct(vc, SOC_LION,
                    (uint8_t)(sizeof(SOC_LION) / sizeof(SOC_LION[0])));
}

static void update_fan(void) {
  uint32_t now = uwTick;
  /* Force 100% FULL speed during IR sweep and 3s post-IR cool-down */
  if (ir_running || (fan_boost_end && (int32_t)(now - fan_boost_end) < 0)) {
    fan_out_pct = 100;
    set_fan_pwm_pct(100);
    return;
  }
  fan_boost_end = 0;

  uint8_t tgt = 0;
  if (fan_mode == FAN_MANUAL) {
    tgt = fan_man_pct;
    fan_auto_on = (tgt > 0);
    fan_kick_end = 0;
  } else {
    if (!fan_auto_on) {
      if (load_p_mw >= FAN_ON_MW) {
        fan_auto_on = 1;
        fan_kick_end = now + FAN_KICK_MS;
      }
    } else if (load_p_mw < FAN_OFF_MW) {
      fan_auto_on = 0;
      fan_kick_end = 0;
    }
    if (!fan_auto_on)
      tgt = 0;
    else if (load_p_mw >= FAN_FULL_MW)
      tgt = 100;
    else if (load_p_mw <= FAN_ON_MW)
      tgt = FAN_MIN_RUN_PCT;
    else {
      uint32_t p = FAN_MIN_RUN_PCT +
                   (((load_p_mw - FAN_ON_MW) * (100U - FAN_MIN_RUN_PCT)) /
                    (FAN_FULL_MW - FAN_ON_MW));
      tgt = (p > 100U) ? 100U : (uint8_t)p;
    }
    if (fan_kick_end && (int32_t)(now - fan_kick_end) < 0) {
      fan_out_pct = tgt;
      set_fan_pwm_pct(100);
      return;
    }
    fan_kick_end = 0;
  }
  fan_out_pct = tgt;
  set_fan_pwm_pct(tgt);
}

static void finalize_and_save_result(StopReason_t rsn) {
  uint32_t mah = (uint32_t)(cap_ma_ms / 3600000ULL);
  if (elapsed_ms < 4000 && mah == 0)
    return; /* Ignore accidental instant taps */
  TestResult_t r;
  memset(&r, 0, sizeof(r));
  r.mah = mah;
  r.wh_x100 = (uint32_t)(eng_mw_ms / 36000000ULL);
  r.elapsed_sec = elapsed_ms / 1000UL;
  r.v_start_mv = rec_v_start_mv;
  r.v_end_mv = (uint16_t)load_v_disp_mv;
  r.i_set_ma = (uint16_t)i_set_ma;
  r.ir_mohm = (uint16_t)((live_ir_mohm > 0) ? live_ir_mohm : ir_avg_mohm);
  uint8_t dc = get_dut_cells();
  r.cells = dc ? dc : infer_cells_from_mv(load_v_disp_mv);
  if (r.cells == 0)
    r.cells = 1;
  r.chem = (uint8_t)chem_type;
  r.stop_reason = (uint8_t)rsn;
  r.trip_cell = trip_cell_idx;
  r.num_pts = rec_pts;
  memcpy(r.v_curve, rec_curve, sizeof(rec_curve));
  memcpy(r.i_curve, rec_icurve, sizeof(rec_icurve));
  hist_push_and_save(&r);
}

static uint16_t median3_u16(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) {
    uint16_t t = a;
    a = b;
    b = t;
  }
  if (b > c) {
    uint16_t t = b;
    b = c;
    c = t;
  }
  if (a > b) {
    uint16_t t = a;
    a = b;
    b = t;
  }
  return b;
}

static void show_warn_popup(const char *msg) {
  tft_tile(14, 42, 132, 44, C_CARD_HI, C_RED, C_RED, 0);
  tft_str(47, 52, "! WARNING !", C_RED, C_CARD_HI);
  uint8_t w = (uint8_t)(strlen(msg) * 6);
  uint8_t tx = (w < 124) ? (uint8_t)((160 - w) / 2) : 18;
  tft_str(tx, 66, msg, C_WHITE, C_CARD_HI);
  popup_until_ms = uwTick + 1400UL;
  clear_nav_events();
  play_sound(SND_NO_BATT);
}

static void show_no_batt_popup(void) {
  set_load_pwm_ma(0);
  show_warn_popup("NO BATT CONNECTED");
}

static void cap_start(void) {
  uint32_t voc_final = read_load_v_raw_mv(64);
  if (voc_final < 1500UL) {
    show_no_batt_popup();
    return;
  }
  if (cell_cfg == CELL_AUTO) {
    uint8_t s_pre = infer_cells_from_mv(voc_final);
    if (s_pre > 0 && (auto_cells == 0 || dual_batt) &&
        v_cut_mv > (uint32_t)s_pre * 4250UL) {
      last_dut_cells = s_pre;
      apply_auto_cutoffs(s_pre);
      apply_default_current(s_pre);
    }
  }
  clamp_iset();

  /* Measure short-pulse DC-IR (median-of-3, 125ms pulse) to match dedicated
   * IR sweep and avoid polarization/SOC-sag inflation during discharge. */
  uint32_t vl_last = 0, ia_last = 0;
  uint16_t ir_samp[3] = {0, 0, 0};
  uint8_t n_ok = 0;

  if (i_set_ma >= 250) {
    for (uint8_t rep = 0; rep < 3; rep++) {
      set_load_pwm_ma(0);
      delay_ms(65);
      uint32_t voc = read_load_v_raw_mv(64);
      set_load_pwm_ma(i_set_ma);
      delay_ms(125);
      uint32_t vl = read_load_v_raw_mv(80);
      uint32_t ia = read_load_i_raw_ma(80);
      vl_last = vl;
      ia_last = ia;
      if (vl < 2000 || ia > I_IR_TRIP_MA)
        break;
      if (ia >= 250 && voc > vl) {
        uint32_t r = (((voc - vl) * 1000UL) / ia) * IR_CAL_PCT / 100UL;
        if (r > 9999UL)
          r = 9999UL;
        ir_samp[n_ok++] = (uint16_t)r;
      }
      voc_final = voc;
    }
  }

  v_oc_live_mv = voc_final;
  rec_v_start_mv = (uint16_t)v_oc_live_mv;
  if (n_ok == 3)
    live_ir_mohm = median3_u16(ir_samp[0], ir_samp[1], ir_samp[2]);
  else if (n_ok == 2)
    live_ir_mohm = ((uint32_t)ir_samp[0] + ir_samp[1]) / 2UL;
  else if (n_ok == 1)
    live_ir_mohm = ir_samp[0];
  else
    live_ir_mohm = 0;

  if (vl_last >= 2000) {
    load_v_filt_mv = vl_last;
    load_v_disp_mv = vl_last;
    load_i_filt_ma = ia_last;
    load_i_disp_ma = ia_last;
    load_primed = 1;
  }

  cap_ma_ms = 0;
  eng_mw_ms = 0;
  elapsed_ms = 0;
  next_ir_refresh_ms = 60000UL;
  low_pack_cnt = 0;
  low_cell_cnt = 0;
  trip_cell_idx = 0;
  stop_reason = STOP_NONE;
  rec_pts = 0;
  rec_int_ms = 2000UL;
  rec_next_ms = uwTick + 500UL;
  memset(rec_curve, 0, sizeof(rec_curve));
  memset(rec_icurve, 0, sizeof(rec_icurve));
  last_int_ms = uwTick;
  cap_state = CAP_RUNNING;
  set_load_pwm_ma(i_set_ma);
  play_sound(SND_START);
}

static void cap_pause(void) {
  if (cap_state != CAP_RUNNING)
    return;
  set_load_pwm_ma(0);
  cap_state = CAP_PAUSED;
  low_pack_cnt = 0;
  low_cell_cnt = 0;
  play_sound(SND_STOP);
}

static void cap_resume(void) {
  if (cap_state != CAP_PAUSED)
    return;
  if (read_load_v_raw_mv(64) < 1500UL) {
    show_no_batt_popup();
    return;
  }
  clamp_iset();
  last_int_ms = uwTick;
  rec_next_ms = uwTick + rec_int_ms;
  low_pack_cnt = 0;
  low_cell_cnt = 0;
  cap_state = CAP_RUNNING;
  set_load_pwm_ma(i_set_ma);
  play_sound(SND_START);
}

static void cap_stop(CapState_t st, StopReason_t rsn, uint8_t save_hist) {
  set_load_pwm_ma(0);
  cap_state = st;
  stop_reason = rsn;
  low_pack_cnt = 0;
  low_cell_cnt = 0;
  if (save_hist)
    finalize_and_save_result(rsn);
}

static uint16_t nice_ir_scale(uint16_t max_r) {
  uint32_t target = ((uint32_t)max_r * 130UL) / 100UL;
  const uint16_t steps[] = {150, 200,  250,  300,  400,  500,
                            750, 1000, 1500, 2000, 3000, 5000};
  for (uint8_t i = 0; i < 12; i++) {
    if (target <= steps[i])
      return steps[i];
  }
  return 9999;
}

static void run_dc_ir_sweep(void) {
  if (cap_state == CAP_RUNNING || cap_state == CAP_PAUSED) {
    show_warn_popup("STOP CAP TEST 1ST");
    return;
  }
  if (read_load_v_raw_mv(64) < 1500UL) {
    show_no_batt_popup();
    return;
  }
  ir_running = 1;
  ir_has_data = 0;
  ir_avg_mohm = 0;
  ir_cell_cnt = 0;
  memset(ir_mohm, 0, sizeof(ir_mohm));
  memset(ir_valid, 0, sizeof(ir_valid));
  memset(ir_cell_mohm, 0, sizeof(ir_cell_mohm));

  /* Spin cooling fan FULL speed during IR sweep */
  set_fan_pwm_pct(100);
  fan_out_pct = 100;

  tft_tile(14, 48, 132, 34, C_CARD_HI, C_CYAN, C_CYAN, 0);
  tft_str(28, 56, "TESTING DC-IR...", C_WHITE, C_CARD_HI);
  tft_fill(24, 70, 112, 6, C_BG);

  set_load_pwm_ma(0);
  delay_ms(160);
  ir_voc_mv = read_load_v_raw_mv(96);

  const uint32_t cal_divs[MAX_CELLS] = {CAL_DIV_C1, CAL_DIV_C2, CAL_DIV_C3};
  uint8_t n_bal = dual_batt ? 0 : active_cells;
  uint32_t cell_sum_r[MAX_CELLS] = {0, 0, 0};
  uint8_t cell_cnt_r[MAX_CELLS] = {0, 0, 0};
  uint32_t sum_r = 0;
  uint8_t cnt_r = 0;

  /* 6 load steps x 3 repeated pulses (median-of-3 rejects noise/glitches!) */
  for (uint8_t i = 0; i < 6; i++) {
    uint16_t samples[3] = {0, 0, 0};
    uint8_t n_ok = 0;
    uint8_t abort_low = 0;

    for (uint8_t rep = 0; rep < 3; rep++) {
      set_load_pwm_ma(0);
      delay_ms(65);
      uint32_t voc = read_load_v_raw_mv(64);
      uint32_t cvoc[MAX_CELLS] = {0, 0, 0};
      if (n_bal > 0) {
        for (uint8_t c = 0; c < n_bal; c++) {
          uint32_t mv =
              ((uint32_t)adc_read_avg(c, 48) * 100000UL) / cal_divs[c];
          cvoc[c] = (mv > VOLTAGE_OFFSET_MV) ? (mv - VOLTAGE_OFFSET_MV) : 0;
        }
      }

      set_load_pwm_ma(ir_targets[i]);
      delay_ms(125);
      uint32_t vl = read_load_v_raw_mv(80);
      uint32_t ia = read_load_i_raw_ma(80);
      uint32_t cvl[MAX_CELLS] = {0, 0, 0};
      if (n_bal > 0) {
        for (uint8_t c = 0; c < n_bal; c++) {
          uint32_t mv =
              ((uint32_t)adc_read_avg(c, 48) * 100000UL) / cal_divs[c];
          cvl[c] = (mv > VOLTAGE_OFFSET_MV) ? (mv - VOLTAGE_OFFSET_MV) : 0;
        }
      }
      set_load_pwm_ma(0);

      if (vl < 2000 || ia > I_IR_TRIP_MA) {
        abort_low = 1;
        break;
      }
      if (ia >= 180 && voc > vl) {
        uint32_t r = (((voc - vl) * 1000UL) / ia) * IR_CAL_PCT / 100UL;
        if (r > 9999UL)
          r = 9999UL;
        samples[n_ok++] = (uint16_t)r;

        if (n_bal > 0 && ia >= 450) {
          for (uint8_t c = 0; c < n_bal; c++) {
            if (cvoc[c] > cvl[c]) {
              uint32_t rc =
                  (((cvoc[c] - cvl[c]) * 1000UL) / ia) * IR_CAL_PCT / 100UL;
              if (rc > 9999UL)
                rc = 9999UL;
              cell_sum_r[c] += rc;
              cell_cnt_r[c]++;
            }
          }
        }
      }
    }

    if (n_ok == 3) {
      ir_mohm[i] = median3_u16(samples[0], samples[1], samples[2]);
      ir_valid[i] = 1;
      sum_r += ir_mohm[i];
      cnt_r++;
    } else if (n_ok == 2) {
      ir_mohm[i] = (uint16_t)(((uint32_t)samples[0] + samples[1]) / 2U);
      ir_valid[i] = 1;
      sum_r += ir_mohm[i];
      cnt_r++;
    } else if (n_ok == 1) {
      ir_mohm[i] = samples[0];
      ir_valid[i] = 1;
      sum_r += ir_mohm[i];
      cnt_r++;
    }

    tft_fill(24, 70, (uint8_t)(((uint32_t)(i + 1) * 112UL) / 6UL), 6, C_CYAN);
    if (abort_low)
      break;
  }

  set_load_pwm_ma(0);
  if (cnt_r > 0) {
    ir_avg_mohm = (uint16_t)(sum_r / cnt_r);
    ir_has_data = 1;
  }
  if (n_bal > 0) {
    uint8_t any_cell = 0;
    for (uint8_t c = 0; c < n_bal; c++) {
      if (cell_cnt_r[c] > 0) {
        ir_cell_mohm[c] = (uint16_t)(cell_sum_r[c] / cell_cnt_r[c]);
        any_cell = 1;
      }
    }
    if (any_cell)
      ir_cell_cnt = n_bal;
  }
  ir_running = 0;
  /* Keep fan FULL speed for 3 seconds after IR sweep finishes */
  fan_boost_end = uwTick + 3000UL;
  play_sound(SND_IR_DONE);
  clear_nav_events();
  reset_ui_cache();
  need_redraw = 1;
}

static void update_load_engine(void) {
  uint32_t now = uwTick;
  uint32_t rv = read_load_v_raw_mv(96);
  uint32_t ri = read_load_i_raw_ma(96);

  if (!load_primed) {
    load_v_filt_mv = rv;
    load_v_disp_mv = rv;
    load_i_filt_ma = ri;
    load_i_disp_ma = ri;
    load_primed = 1;
  } else {
    int32_t dv = (int32_t)rv - (int32_t)load_v_filt_mv;
    if (dv > 180 || dv < -180)
      load_v_filt_mv = rv;
    else
      load_v_filt_mv = (load_v_filt_mv * 82UL + rv * 18UL) / 100UL;

    int32_t di = (int32_t)ri - (int32_t)load_i_filt_ma;
    if (di > 90 || di < -90)
      load_i_filt_ma = ri;
    else
      load_i_filt_ma = (load_i_filt_ma * 80UL + ri * 20UL) / 100UL;

    int32_t ddv = (int32_t)load_v_filt_mv - (int32_t)load_v_disp_mv;
    if (ddv >= 15 || ddv <= -15)
      load_v_disp_mv = load_v_filt_mv;
    int32_t ddi = (int32_t)load_i_filt_ma - (int32_t)load_i_disp_ma;
    if (ddi >= 6 || ddi <= -6)
      load_i_disp_ma = load_i_filt_ma;
  }

  load_p_mw = (load_v_disp_mv * load_i_disp_ma) / 1000UL;

  update_dual_batt();
  clamp_iset();

  /* Keep live_ir_mohm locked to the short-pulse capture from cap_start();
   * only track live OCV while idle so polarization/SOC drop never inflates IR.
   */
  if (cap_state != CAP_RUNNING) {
    v_oc_live_mv = load_v_filt_mv;
  }

  if (cap_state == CAP_RUNNING &&
      (load_i_filt_ma > I_CONT_TRIP_MA || load_p_mw > P_CONT_TRIP_MW)) {
    cap_stop(CAP_TRIP, STOP_OVP, 1);
    play_sound(done_alarm_en ? SND_FINISH_5 : SND_FAULT);
    app_mode = MODE_CAPACITY;
    cap_page = CP_RESULTS;
    res_detail = 1;
    res_cursor = 0;
    need_redraw = 1;
  }

  if (cap_state == CAP_RUNNING) {
    uint32_t dt = now - last_int_ms;
    if (dt >= 100) {
      last_int_ms = now;
      elapsed_ms += dt;
      cap_ma_ms += (uint64_t)load_i_filt_ma * dt;
      eng_mw_ms += (uint64_t)load_p_mw * dt;

      /* Adaptive V + I vs Time Curve Recording (40 points for ANY duration!) */
      if ((int32_t)(now - rec_next_ms) >= 0) {
        if (rec_pts >= CURVE_PTS) {
          for (uint8_t k = 0; k < (CURVE_PTS / 2); k++) {
            rec_curve[k] =
                (uint16_t)(((uint32_t)rec_curve[2 * k] + rec_curve[2 * k + 1]) /
                           2U);
            rec_icurve[k] = (uint16_t)(((uint32_t)rec_icurve[2 * k] +
                                        rec_icurve[2 * k + 1]) /
                                       2U);
          }
          rec_pts = CURVE_PTS / 2;
          rec_int_ms *= 2UL;
        }
        rec_curve[rec_pts] = (uint16_t)load_v_disp_mv;
        rec_icurve[rec_pts] = (uint16_t)load_i_disp_ma;
        rec_pts++;
        rec_next_ms = now + rec_int_ms;
      }

      if (bal_test_en && !dual_batt && active_cells > 0) {
        uint8_t min_i = 0;
        uint32_t min_v = smooth_mv[0];
        for (uint8_t c = 1; c < active_cells; c++)
          if (smooth_mv[c] < min_v) {
            min_v = smooth_mv[c];
            min_i = c;
          }
        if (min_v < cell_min_cut_mv) {
          if (++low_cell_cnt >= 10) {
            trip_cell_idx = min_i;
            cap_stop(CAP_LOW_CELL, STOP_LOW_CELL, 1);
            play_sound(done_alarm_en ? SND_FINISH_5 : SND_FAULT);
            app_mode = MODE_CAPACITY;
            cap_page = CP_RESULTS;
            res_detail = 1;
            res_cursor = 0;
            need_redraw = 1;
          }
        } else
          low_cell_cnt = 0;
      } else
        low_cell_cnt = 0;

      if (cap_state == CAP_RUNNING) {
        if (load_v_filt_mv < v_cut_mv) {
          if (++low_pack_cnt >= 10) {
            cap_stop(CAP_DONE, STOP_PACK_CUT, 1);
            play_sound(done_alarm_en ? SND_FINISH_5 : SND_DONE);
            app_mode = MODE_CAPACITY;
            cap_page = CP_RESULTS;
            res_detail = 1;
            res_cursor = 0;
            need_redraw = 1;
          }
        } else
          low_pack_cnt = 0;
      }

      /* Background per-minute DC-IR refresh (125 ms OCV pause excluded from
       * mAh/Wh/time, display filters, and curve so accuracy is untouched!) */
      if (cap_state == CAP_RUNNING && !ir_running &&
          elapsed_ms >= next_ir_refresh_ms) {
        next_ir_refresh_ms = elapsed_ms + 60000UL;
        if (load_i_filt_ma >= 250UL && low_pack_cnt == 0 && low_cell_cnt == 0 &&
            load_v_filt_mv > v_cut_mv + 100UL) {
          uint32_t vl = read_load_v_raw_mv(64);
          uint32_t ia = read_load_i_raw_ma(64);
          set_load_pwm_ma(0);
          delay_ms(125);
          uint32_t voc = read_load_v_raw_mv(64);
          set_load_pwm_ma(i_set_ma);
          if (vl >= 1500UL && ia >= 250UL && voc > vl) {
            uint32_t r = (((voc - vl) * 1000UL) / ia) * IR_CAL_PCT / 100UL;
            if (r > 9999UL)
              r = 9999UL;
            live_ir_mohm = (live_ir_mohm == 0) ? r : ((live_ir_mohm + r) / 2UL);
          }
          /* Exclude the 125 ms no-load pause from elapsed_ms / mAh / Wh */
          last_int_ms = uwTick;
        }
      }
    }
  } else {
    last_int_ms = now;
  }

  update_fan();
}

static void process_audio(void) {
  uint32_t now = uwTick;

  /* 1. Play active one-shot UI / event tone sequence */
  if (tone_seq != NULL) {
    if ((int32_t)(now - tone_end_ms) >= 0) {
      tone_idx++;
      if (tone_idx < tone_len) {
        buzz_active = tone_seq[tone_idx].on;
        buzzer_set_freq(tone_seq[tone_idx].on ? tone_seq[tone_idx].freq_hz : 0);
        tone_end_ms = now + tone_step_dur(tone_id, tone_idx);
      } else {
        tone_seq = NULL;
        tone_id = SND_NONE;
        buzz_active = 0;
        buzzer_set_freq(0);
        buzz_force_full = 0;
        buzz_force_low = 0;
      }
    }
    return;
  }

  /* 2. Monitor Alarms (only active in Monitor Mode) */
  if (!battery_connected) {
    critical_fault = 0;
    imbalance_fault = 0;
    buzz_active = 0;
    fault_beep_on = 0;
    imbalance_phase = 0;
    return;
  }
  critical_fault = 0;
  uint32_t max_c = smooth_mv[0], min_c = smooth_mv[0];
  for (uint8_t i = 0; i < MAX_CELLS; i++) {
    if (i < active_cells) {
      warn_c[i] = (smooth_mv[i] < set_low_v_mv || smooth_mv[i] > set_high_v_mv);
      if (warn_c[i])
        critical_fault = 1;
      if (smooth_mv[i] > max_c)
        max_c = smooth_mv[i];
      if (smooth_mv[i] < min_c)
        min_c = smooth_mv[i];
    } else
      warn_c[i] = 0;
  }
  imbalance_fault = (active_cells >= 2) && ((max_c - min_c) > set_delta_v_mv) &&
                    !critical_fault;
  if (!critical_fault && !imbalance_fault)
    is_muted = 0;

  if (buzzer_vol > 0 && !is_muted && app_mode == MODE_MONITOR) {
    if (critical_fault) {
      imbalance_phase = 0;
      if (now - last_buzzer_toggle >= 120) {
        last_buzzer_toggle = now;
        fault_beep_on = !fault_beep_on;
        buzz_active = fault_beep_on;
      }
    } else if (imbalance_fault) {
      if (imbalance_phase == 0 && (now - last_delta_beep_cycle >= 10000)) {
        last_delta_beep_cycle = now;
        imbalance_phase = 1;
        imbalance_phase_tick = now;
        buzz_active = 1;
      } else if (imbalance_phase == 1 && (now - imbalance_phase_tick >= 60)) {
        imbalance_phase_tick = now;
        imbalance_phase = 2;
        buzz_active = 0;
      } else if (imbalance_phase == 2 && (now - imbalance_phase_tick >= 70)) {
        imbalance_phase_tick = now;
        imbalance_phase = 3;
        buzz_active = 1;
      } else if (imbalance_phase == 3 && (now - imbalance_phase_tick >= 60)) {
        imbalance_phase = 0;
        buzz_active = 0;
      }
    } else {
      buzz_active = 0;
      fault_beep_on = 0;
      imbalance_phase = 0;
    }
  } else {
    buzz_active = 0;
    fault_beep_on = 0;
    imbalance_phase = 0;
  }
}

/* ========================================================================= */
/*  UI 1: ORIGINAL 3S MONITOR + BATTERY %                                    */
/* ========================================================================= */
static uint8_t map_mon_y(uint16_t mv) {
  if (active_max_mv <= active_min_mv)
    return MON_GRAPH_H / 2;
  if (mv <= active_min_mv)
    return MON_GRAPH_H - 1;
  if (mv >= active_max_mv)
    return 0;
  return (uint8_t)((MON_GRAPH_H - 1) -
                   (((uint32_t)(mv - active_min_mv) * (MON_GRAPH_H - 1)) /
                    (active_max_mv - active_min_mv)));
}

static void draw_mon_vline(uint8_t x, uint8_t y1, uint8_t y2, uint16_t col) {
  if (x >= MON_GRAPH_W)
    return;
  uint8_t a = (y1 < y2) ? y1 : y2, b = (y1 < y2) ? y2 : y1;
  for (uint8_t y = a; y <= b && y < MON_GRAPH_H; y++)
    gfx_buf[y * MON_GRAPH_W + x] = col;
}

static void draw_monitor_ui(uint32_t total_mv) {
  if (in_mon_settings) {
    if (need_redraw) {
      uint8_t ip = inplace_refresh;
      inplace_refresh = 0;
      need_redraw = 0;
      reset_ui_cache();
      if (!ip) {
        tft_fill(0, 0, TFT_WIDTH, TFT_HEIGHT, C_BG);
      } else {
        tft_fill(0, 14, 160, 4, C_BG);
        tft_fill(0, 14, 3, 102, C_BG);
        tft_fill(157, 14, 3, 102, C_BG);
        tft_fill(0, 114, 160, 4, C_BG);
      }
      tft_fill(0, 0, 160, 14, C_CARD);
      tft_pill(2, 2, "MENU", C_BG, C_BLUE);
      tft_str(38, 3, "MODE & MONITOR", C_MUTED, C_CARD);
      tft_str(4, 118, "<PRV", C_ORANGE, C_BG);
      tft_str(64, 118, "OK/ED", C_WHITE, C_BG);
      tft_str(132, 118, "NXT>", C_ORANGE, C_BG);
    }
    uint32_t key = ((uint32_t)mon_set_cur << 16) ^
                   ((uint32_t)mon_set_edit << 12) ^
                   ((uint32_t)buzzer_vol << 8) ^ ((uint32_t)chem_type << 6) ^
                   ((uint32_t)cell_cfg << 4) ^ (uint32_t)app_mode ^
                   set_low_v_mv ^ set_high_v_mv ^ set_delta_v_mv;
    if (key == c_hdr_hash)
      return;
    c_hdr_hash = key;

    const uint16_t m_grp[8] = {C_LIME, C_ORANGE, C_RED,    C_ORANGE,
                               C_CYAN, C_CYAN,   C_PURPLE, C_LIME};
    const uint8_t vis = 6;
    int8_t start = (mon_set_cur >= vis) ? (int8_t)(mon_set_cur - vis + 1) : 0;
    for (uint8_t row = 0; row < vis; row++) {
      int8_t i = (int8_t)(start + row);
      uint8_t y = (uint8_t)(18 + row * 16);
      uint8_t sel = (mon_set_cur == i);
      uint16_t fill = sel ? C_CARD_HI : C_CARD;
      uint16_t acc = sel ? (mon_set_edit ? C_ORANGE : C_BLUE) : m_grp[i];
      uint16_t fg = sel ? (mon_set_edit ? C_ORANGE : C_WHITE) : C_MUTED;
      tft_tile(3, y, 154, 14, fill, sel ? acc : C_BORDER, acc, 1);
      const char *k = "";
      if (i == 0) {
        k = "MODE  ";
        snprintf(disp_str, sizeof(disp_str), "%s",
                 (app_mode == MODE_MONITOR) ? "MONITOR " : "CAPACITY");
      } else if (i == 1) {
        k = "CHEM  ";
        snprintf(disp_str, sizeof(disp_str), "%s",
                 (chem_type == CHEM_LIPO) ? "LIPO    " : "LI-ION  ");
      } else if (i == 2) {
        k = "LOW   ";
        snprintf(disp_str, sizeof(disp_str), "%lu.%02luV   ",
                 set_low_v_mv / 1000UL, (set_low_v_mv % 1000UL) / 10UL);
      } else if (i == 3) {
        k = "HIGH  ";
        snprintf(disp_str, sizeof(disp_str), "%lu.%02luV   ",
                 set_high_v_mv / 1000UL, (set_high_v_mv % 1000UL) / 10UL);
      } else if (i == 4) {
        k = "MAX dV";
        snprintf(disp_str, sizeof(disp_str), "%3lumV   ", set_delta_v_mv);
      } else if (i == 5) {
        k = "CELLS ";
        if (cell_cfg == CELL_AUTO)
          snprintf(disp_str, sizeof(disp_str), "AUTO %uS ", auto_cells);
        else
          snprintf(disp_str, sizeof(disp_str), "MAN  %uS ", active_cells);
      } else if (i == 6) {
        k = "SOUND ";
        snprintf(disp_str, sizeof(disp_str), "%3u%%    ", buzzer_vol);
      } else {
        k = "DONE  ";
        snprintf(disp_str, sizeof(disp_str), "EXIT    ");
      }
      tft_str(10, (uint8_t)(y + 3), k, sel ? C_TEXT : C_MUTED, fill);
      tft_str(90, (uint8_t)(y + 3), disp_str, fg, fill);
    }
    return;
  }

  if (need_redraw) {
    uint8_t ip = inplace_refresh;
    inplace_refresh = 0;
    need_redraw = 0;
    reset_ui_cache();
    if (!ip) {
      tft_fill(0, 0, TFT_WIDTH, TFT_HEIGHT, MON_BG);
    }
    if (!ip) {
      tft_fill(0, 0, 160, 15, MON_PANEL);
      tft_fill(0, 114, 160, 14, MON_PANEL);
    }
    if (mon_page == 0) {
      tft_fill(MON_GRAPH_X, MON_GRAPH_Y - 1, MON_GRAPH_W, 1, MON_GRID);
      tft_fill(MON_GRAPH_X, MON_GRAPH_Y + MON_GRAPH_H, MON_GRAPH_W, 1,
               MON_GRID);
      tft_fill(MON_GRAPH_X - 1, MON_GRAPH_Y - 1, 1, MON_GRAPH_H + 2, MON_GRID);
      tft_fill(4, 76, 8, 8, MON_RED);
      tft_str(15, 76, "C1", MON_TEXT, MON_BG);
      tft_fill(84, 76, 8, 8, MON_ORANGE);
      tft_str(95, 76, "C2", MON_TEXT, MON_BG);
      tft_fill(4, 94, 8, 8, MON_LIME);
      tft_str(15, 94, "C3", MON_TEXT, MON_BG);
      tft_str(4, 117, "<BIG", MON_ORANGE, MON_PANEL);
      tft_str(68, 117, "MENU", C_WHITE, MON_PANEL);
      tft_str(132, 117, "BIG>", MON_ORANGE, MON_PANEL);
    } else {
      tft_str(4, 117, "<SCP", MON_ORANGE, MON_PANEL);
      tft_str(68, 117, "MENU", C_WHITE, MON_PANEL);
      tft_str(132, 117, "SCP>", MON_ORANGE, MON_PANEL);
    }
  }

  flash_state = !flash_state;
  if (!battery_connected) {
    tft_str(4, 4, "DISC ", MON_DISC, MON_PANEL);
    tft_str(38, 4, "d:---mV ", MON_GRID, MON_PANEL);
    tft_str(98, 4, "PK:--.--V", MON_DISC, MON_PANEL);
  } else {
    if (critical_fault)
      tft_str(2, 4, "!FLT!", flash_state ? C_WHITE : MON_RED,
              flash_state ? MON_RED : MON_PANEL);
    else if (imbalance_fault)
      tft_str(2, 4, "!BAL!", MON_BG, flash_state ? MON_ORANGE : MON_PANEL);
    else if (is_muted)
      tft_str(4, 4, "MUTE ", MON_BG, MON_ORANGE);
    else
      tft_str(4, 4, "NORM ", MON_LIME, MON_PANEL);
    uint32_t max_c = smooth_mv[0], min_c = smooth_mv[0];
    for (uint8_t i = 1; i < active_cells; i++) {
      if (smooth_mv[i] > max_c)
        max_c = smooth_mv[i];
      if (smooth_mv[i] < min_c)
        min_c = smooth_mv[i];
    }
    uint32_t dv = (active_cells >= 2) ? (max_c - min_c) : 0;
    snprintf(disp_str, sizeof(disp_str), "d:%3lumV ", dv);
    tft_str(38, 4, disp_str, (dv > set_delta_v_mv) ? MON_RED : MON_TEXT,
            MON_PANEL);
    snprintf(disp_str, sizeof(disp_str), "PK:%2lu.%02luV", total_mv / 1000UL,
             (total_mv % 1000UL) / 10UL);
    tft_str(98, 4, disp_str, MON_PACK, MON_PANEL);
  }

  if (mon_page == 0) {
    const uint8_t rx[3] = {32, 112, 32}, ry[3] = {76, 76, 94};
    for (uint8_t i = 0; i < MAX_CELLS; i++) {
      if (i >= active_cells)
        tft_str(rx[i], ry[i], " -.--V", MON_DISC, MON_BG);
      else {
        uint16_t bg = (warn_c[i] && flash_state) ? MON_RED : MON_BG;
        uint16_t fg = (warn_c[i] && flash_state) ? C_WHITE : MON_TEXT;
        snprintf(disp_str, sizeof(disp_str), " %lu.%02luV",
                 smooth_mv[i] / 1000UL, (smooth_mv[i] % 1000UL) / 10UL);
        tft_str(rx[i], ry[i], disp_str, fg, bg);
      }
    }
    uint8_t pct = calc_batt_pct();
    snprintf(disp_str, sizeof(disp_str), "%s%3u%%",
             (chem_type == CHEM_LIPO) ? "LIPO " : "LION ", pct);
    tft_str(84, 94, disp_str, (pct < 20) ? MON_RED : MON_LIME, MON_BG);

    uint32_t cur_max = 0, cur_min = 5000;
    for (uint8_t c = 0; c < (active_cells ? active_cells : 1); c++)
      for (int i = 0; i < MON_GRAPH_W; i++) {
        if (mon_hist[c][i] > cur_max)
          cur_max = mon_hist[c][i];
        if (mon_hist[c][i] < cur_min)
          cur_min = mon_hist[c][i];
      }
    uint32_t pad = (cur_max - cur_min) / 10;
    if (pad < 100)
      pad = 100;
    active_max_mv = cur_max + pad;
    active_min_mv = (cur_min > pad) ? (cur_min - pad) : 0;
    if (active_max_mv > 4400)
      active_max_mv = 4400;
    if (active_min_mv < 2000)
      active_min_mv = 2000;
    if (active_max_mv != c_mah || active_min_mv != c_wh) {
      c_mah = active_max_mv;
      c_wh = active_min_mv;
      uint32_t mid = (active_max_mv + active_min_mv) / 2;
      snprintf(disp_str, sizeof(disp_str), "%lu.%02lu", active_max_mv / 1000UL,
               (active_max_mv % 1000UL) / 10UL);
      tft_str(0, MON_GRAPH_Y, disp_str, MON_TEXT, MON_BG);
      snprintf(disp_str, sizeof(disp_str), "%lu.%02lu", mid / 1000UL,
               (mid % 1000UL) / 10UL);
      tft_str(0, MON_GRAPH_Y + (MON_GRAPH_H / 2) - 4, disp_str, MON_TEXT,
              MON_BG);
      snprintf(disp_str, sizeof(disp_str), "%lu.%02lu", active_min_mv / 1000UL,
               (active_min_mv % 1000UL) / 10UL);
      tft_str(0, MON_GRAPH_Y + MON_GRAPH_H - 8, disp_str, MON_TEXT, MON_BG);
    }
    for (uint32_t i = 0; i < (MON_GRAPH_W * MON_GRAPH_H); i++)
      gfx_buf[i] = MON_BG;
    for (uint8_t x = 0; x < MON_GRAPH_W; x++) {
      gfx_buf[(MON_GRAPH_H / 4) * MON_GRAPH_W + x] = MON_GRID;
      gfx_buf[(MON_GRAPH_H / 2) * MON_GRAPH_W + x] = MON_GRID;
      gfx_buf[(3 * MON_GRAPH_H / 4) * MON_GRAPH_W + x] = MON_GRID;
    }
    grid_offset = (uint8_t)((grid_offset + 1) % 33);
    for (int16_t col = (MON_GRAPH_W - 1 - grid_offset); col >= 0; col -= 33)
      for (uint8_t y = 0; y < MON_GRAPH_H; y++)
        gfx_buf[y * MON_GRAPH_W + col] = MON_GRID;
    const uint16_t tcol[3] = {MON_RED, MON_ORANGE, MON_LIME};
    for (int x = 1; x < MON_GRAPH_W; x++)
      for (uint8_t c = 0; c < active_cells; c++)
        draw_mon_vline((uint8_t)x, map_mon_y(mon_hist[c][x - 1]),
                       map_mon_y(mon_hist[c][x]), tcol[c]);
    tft_window(MON_GRAPH_X, MON_GRAPH_Y, MON_GRAPH_X + MON_GRAPH_W - 1,
               MON_GRAPH_Y + MON_GRAPH_H - 1);
    tft_push_buf(gfx_buf, MON_GRAPH_W * MON_GRAPH_H);
  } else {
    const uint16_t col[3] = {MON_RED, MON_ORANGE, MON_LIME};
    for (uint8_t i = 0; i < MAX_CELLS; i++) {
      if (c_cell[i] == smooth_mv[i] / 10UL && c_cells == active_cells)
        continue;
      c_cell[i] = smooth_mv[i] / 10UL;
      uint8_t y = (uint8_t)(22 + i * 22);
      snprintf(disp_str, sizeof(disp_str), "C%u", i + 1);
      tft_str(18, (uint8_t)(y + 3), disp_str,
              (i < active_cells) ? col[i] : MON_DISC, MON_BG);
      if (i < active_cells) {
        snprintf(disp_str, sizeof(disp_str), "%lu.%02lu", smooth_mv[i] / 1000UL,
                 (smooth_mv[i] % 1000UL) / 10UL);
        tft_med(42, y, disp_str, warn_c[i] ? MON_RED : C_WHITE, MON_BG);
        tft_str(86, (uint8_t)(y + 4), "V", MON_TEXT, MON_BG);
      } else
        tft_str(44, (uint8_t)(y + 3), "---   ", MON_DISC, MON_BG);
    }
    if (c_v != total_mv / 10UL) {
      c_v = total_mv / 10UL;
      tft_str(18, 91, "PK", MON_PACK, MON_BG);
      snprintf(disp_str, sizeof(disp_str), "%2lu.%02lu", total_mv / 1000UL,
               (total_mv % 1000UL) / 10UL);
      tft_med(42, 88, disp_str, battery_connected ? MON_PACK : MON_DISC,
              MON_BG);
      tft_str(96, 92, "V", MON_TEXT, MON_BG);
    }
    c_cells = active_cells;
  }
}

/* ========================================================================= */
/*  UI 2: ZERO-FLICKER CAPACITY ANALYZER OS                                  */
/* ========================================================================= */
static void buf_rect(uint16_t *buf, uint16_t bw, uint16_t bh, int x, int y,
                     int w, int h, uint16_t col) {
  for (int ry = y; ry < y + h; ry++) {
    if (ry < 0 || ry >= (int)bh)
      continue;
    for (int rx = x; rx < x + w; rx++) {
      if (rx >= 0 && rx < (int)bw)
        buf[ry * bw + rx] = col;
    }
  }
}

static void draw_cap_header(void) {
  uint8_t pct = calc_batt_pct();
  uint32_t h = ((uint32_t)cap_state << 24) | ((uint32_t)chem_type << 16) |
               ((uint32_t)pct << 8) | (uint32_t)cap_page;
  if (h == c_hdr_hash)
    return;
  c_hdr_hash = h;

  /* Atomic 160x14 header push via gfx_buf (2240 px -> zero flicker!) */
  const uint16_t hw = 160, hh = 14;
  for (uint32_t i = 0; i < (uint32_t)hw * (hh - 1); i++)
    gfx_buf[i] = C_CARD;
  for (uint32_t i = (uint32_t)hw * (hh - 1); i < (uint32_t)hw * hh; i++)
    gfx_buf[i] = C_BORDER;

  const char *st = "IDLE";
  uint16_t sbg = C_DISC, sfg = C_PURE_WHITE;
  if (cap_state == CAP_RUNNING) {
    st = "RUN ";
    sbg = C_LIME;
    sfg = C_BG;
  } else if (cap_state == CAP_PAUSED) {
    st = "PAUS";
    sbg = C_ORANGE;
    sfg = C_BG;
  } else if (cap_state == CAP_DONE) {
    st = "DONE";
    sbg = C_CYAN;
    sfg = C_BG;
  } else if (cap_state == CAP_LOW_CELL) {
    st = "LBAL";
    sbg = C_RED;
    sfg = C_PURE_WHITE;
  } else if (cap_state == CAP_TRIP) {
    st = "TRIP";
    sbg = C_RED;
    sfg = C_PURE_WHITE;
  }
  buf_rect(gfx_buf, hw, hh, 2, 2, 28, 10, sbg);
  buf_str5x7(gfx_buf, hw, hh, 4, 3, st, sfg);

  snprintf(disp_str, sizeof(disp_str), "%s %3u%%",
           (chem_type == CHEM_LIPO) ? "LIPO" : "LION", pct);
  buf_str5x7(gfx_buf, hw, hh, 36, 3, disp_str, (pct < 20) ? C_RED : C_TEXT);

  buf_rect(gfx_buf, hw, hh, 96, 3, 20, 7, C_BG);
  buf_rect(gfx_buf, hw, hh, 116, 5, 2, 3, C_MUTED);
  uint8_t bw = (uint8_t)((pct * 18U) / 100U);
  if (bw > 0)
    buf_rect(gfx_buf, hw, hh, 97, 4, bw, 5,
             (pct < 20)   ? C_RED
             : (pct < 45) ? C_ORANGE
                          : C_LIME);

  for (uint8_t i = 0; i < 4; i++)
    buf_rect(gfx_buf, hw, hh, 128 + i * 7, 5, (i == (uint8_t)cap_page) ? 5 : 4,
             4, (i == (uint8_t)cap_page) ? C_CYAN : C_BORDER);

  tft_window(0, 0, hw - 1, hh - 1);
  tft_push_buf(gfx_buf, (uint32_t)hw * hh);
}

static void draw_cap_bottom(void) {
  uint32_t fh = ((uint32_t)cap_page << 24) | ((uint32_t)cap_menu_edit << 16) |
                ((uint32_t)cap_state << 8) | ((uint32_t)res_detail << 4) |
                (uint32_t)res_selecting;
  if (fh == c_ftr_hash)
    return;
  c_ftr_hash = fh;

  /* Atomic 160x12 footer push via gfx_buf (1920 px -> zero flicker!) */
  const uint16_t fw = 160, fh_px = 12;
  for (uint32_t i = 0; i < (uint32_t)fw * fh_px; i++)
    gfx_buf[i] = C_BG;

  if (cap_page == CP_MENU) {
    if (cap_menu_edit) {
      buf_str5x7(gfx_buf, fw, fh_px, 4, 2, "< - ", C_ORANGE);
      buf_str5x7(gfx_buf, fw, fh_px, 72, 2, "OK", C_LIME);
      buf_str5x7(gfx_buf, fw, fh_px, 132, 2, " + >", C_ORANGE);
    } else {
      buf_str5x7(gfx_buf, fw, fh_px, 4, 2, "<UP ", C_ORANGE);
      buf_str5x7(gfx_buf, fw, fh_px, 60, 2, "SELECT", C_WHITE);
      buf_str5x7(gfx_buf, fw, fh_px, 132, 2, " DN>", C_ORANGE);
    }
  } else if (cap_page == CP_LIVE) {
    buf_str5x7(gfx_buf, fw, fh_px, 4, 2, "<MNU", C_ORANGE);
    if (cap_state == CAP_RUNNING)
      buf_str5x7(gfx_buf, fw, fh_px, 58, 2, "TAP:PAU", C_ORANGE);
    else if (cap_state == CAP_PAUSED)
      buf_str5x7(gfx_buf, fw, fh_px, 58, 2, "TAP:RES", C_LIME);
    else
      buf_str5x7(gfx_buf, fw, fh_px, 56, 2, "HLD:RUN ", C_LIME);
    buf_str5x7(gfx_buf, fw, fh_px, 132, 2, "RES>", C_ORANGE);
  } else if (cap_page == CP_RESULTS) {
    if (res_detail) {
      buf_str5x7(gfx_buf, fw, fh_px, 2, 2, "<PRV", C_ORANGE);
      buf_str5x7(gfx_buf, fw, fh_px, 46, 2, "BK  HLD:BK", C_CYAN);
      buf_str5x7(gfx_buf, fw, fh_px, 134, 2, "NXT>", C_ORANGE);
    } else if (res_selecting) {
      buf_str5x7(gfx_buf, fw, fh_px, 2, 2, "<UP ", C_ORANGE);
      buf_str5x7(gfx_buf, fw, fh_px, 46, 2, "OPN HLD:EX", C_LIME);
      buf_str5x7(gfx_buf, fw, fh_px, 134, 2, " DN>", C_ORANGE);
    } else {
      buf_str5x7(gfx_buf, fw, fh_px, 2, 2, "<LIV", C_ORANGE);
      buf_str5x7(gfx_buf, fw, fh_px, 46, 2, "SEL HLD:EX", C_WHITE);
      buf_str5x7(gfx_buf, fw, fh_px, 134, 2, "IR >", C_ORANGE);
    }
  } else {
    buf_str5x7(gfx_buf, fw, fh_px, 4, 2, "<RES", C_ORANGE);
    buf_str5x7(gfx_buf, fw, fh_px, 52, 2, "HLD:TEST", C_CYAN);
    buf_str5x7(gfx_buf, fw, fh_px, 132, 2, "LIV>", C_ORANGE);
  }

  tft_window(0, 116, fw - 1, 116 + fh_px - 1);
  tft_push_buf(gfx_buf, (uint32_t)fw * fh_px);
}

/* Renders smooth colorful DC-IR line graph inside RAM framebuffer (ZERO
 * flicker!) */
static void draw_ir_graph_card(void) {
  for (uint32_t i = 0; i < (GFX_BUF_W * GFX_BUF_H); i++)
    gfx_buf[i] = C_CARD;

  /* Subtle dashed grid */
  for (uint8_t x = 22; x < GFX_BUF_W - 2; x += 3) {
    gfx_buf[10 * GFX_BUF_W + x] = C_GRID;
    gfx_buf[28 * GFX_BUF_W + x] = C_GRID;
    gfx_buf[46 * GFX_BUF_W + x] = C_GRID;
  }
  /* Axes */
  for (uint8_t y = 6; y <= 48; y++)
    gfx_buf[y * GFX_BUF_W + 22] = C_BORDER;
  for (uint8_t x = 22; x <= 145; x++)
    gfx_buf[48 * GFX_BUF_W + x] = C_BORDER;

  uint16_t min_r = 65535, max_r = 0;
  for (uint8_t i = 0; i < 6; i++) {
    if (ir_valid[i]) {
      if (ir_mohm[i] < min_r)
        min_r = ir_mohm[i];
      if (ir_mohm[i] > max_r)
        max_r = ir_mohm[i];
    }
  }
  if (ir_has_data) {
    /* Stable rounded vertical scale so every run looks consistent & honest */
    uint16_t lo = 0;
    uint16_t hi = nice_ir_scale(max_r);
    if (min_r >= 200)
      lo = (uint16_t)((min_r / 100U) * 100U - 50U);
    if (hi <= lo)
      hi = (uint16_t)(lo + 100);

    int px[6], py[6];
    for (uint8_t i = 0; i < 6; i++) {
      px[i] = 28 + i * 22;
      if (ir_valid[i]) {
        uint32_t norm = ((uint32_t)(ir_mohm[i] - lo) * 38UL) / (hi - lo);
        if (norm > 38)
          norm = 38;
        py[i] = 46 - (int)norm;
      } else
        py[i] = -1;
    }

    /* Smooth gradient fill + thick colorful line between consecutive valid
     * points */
    int prev = -1;
    for (uint8_t i = 0; i < 6; i++) {
      if (!ir_valid[i])
        continue;
      if (prev >= 0) {
        uint16_t lcol =
            ir_color_ramp((uint16_t)((ir_mohm[prev] + ir_mohm[i]) / 2U));
        uint16_t fcol = dim565(lcol);
        /* Vertical area fill */
        int dx = px[i] - px[prev];
        for (int x = px[prev]; x <= px[i]; x++) {
          int y = py[prev] + ((py[i] - py[prev]) * (x - px[prev])) / dx;
          for (int fy = y + 2; fy < 48; fy++)
            buf_plot(gfx_buf, GFX_BUF_W, GFX_BUF_H, x, fy, fcol);
        }
        buf_line(gfx_buf, GFX_BUF_W, GFX_BUF_H, px[prev], py[prev], px[i],
                 py[i], lcol, 1);
      }
      prev = i;
    }
    /* Glowing point markers */
    for (uint8_t i = 0; i < 6; i++) {
      if (!ir_valid[i])
        continue;
      uint16_t mc = ir_color_ramp(ir_mohm[i]);
      for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++)
          if (dx * dx + dy * dy <= 4)
            buf_plot(gfx_buf, GFX_BUF_W, GFX_BUF_H, px[i] + dx, py[i] + dy,
                     (dx * dx + dy * dy <= 1) ? C_PURE_WHITE : mc);
    }

    tft_window(6, 50, 6 + GFX_BUF_W - 1, 50 + GFX_BUF_H - 1);
    tft_push_buf(gfx_buf, GFX_BUF_W * GFX_BUF_H);

    /* Crisp Y-axis (IR mOhm) labels */
    snprintf(disp_str, sizeof(disp_str), "%3u", hi);
    tft_str(6, 53, disp_str, C_MUTED, C_CARD);
    snprintf(disp_str, sizeof(disp_str), "%3u", (uint16_t)((hi + lo) / 2U));
    tft_str(6, 72, disp_str, C_MUTED, C_CARD);
    snprintf(disp_str, sizeof(disp_str), "%3u", lo);
    tft_str(6, 90, disp_str, C_MUTED, C_CARD);
    /* Crisp X-axis (Load A) labels */
    for (uint8_t i = 0; i < 6; i++)
      tft_str((uint8_t)(26 + i * 22), 101, ir_labels[i], C_MUTED, C_CARD);
  } else {
    tft_window(6, 50, 6 + GFX_BUF_W - 1, 50 + GFX_BUF_H - 1);
    tft_push_buf(gfx_buf, GFX_BUF_W * GFX_BUF_H);
    tft_str(26, 74, "HOLD MID FOR IR", C_ORANGE, C_CARD);
    for (uint8_t i = 0; i < 6; i++)
      tft_str((uint8_t)(26 + i * 22), 101, ir_labels[i], C_DISC, C_CARD);
  }
}

/* Renders saved test DUAL V (Cyan, left axis) + I (Red, right axis) vs Time
 * curve */
static void draw_result_curve(const TestResult_t *r) {
  for (uint32_t i = 0; i < (GFX_BUF_W * GFX_BUF_H); i++)
    gfx_buf[i] = C_CARD;
  const int gx0 = 24,
            gx1 = 122; /* 99 px plot width -> room for V left & I right! */
  const int gy0 = 4, gy1 = 44;
  for (int x = gx0; x <= gx1; x += 3) {
    gfx_buf[8 * GFX_BUF_W + x] = C_GRID;
    gfx_buf[24 * GFX_BUF_W + x] = C_GRID;
    gfx_buf[40 * GFX_BUF_W + x] = C_GRID;
  }
  for (int y = gy0; y <= gy1; y++) {
    gfx_buf[y * GFX_BUF_W + gx0] = C_CYAN;
    gfx_buf[y * GFX_BUF_W + gx1] = C_RED;
  }
  for (int x = gx0; x <= gx1; x++)
    gfx_buf[gy1 * GFX_BUF_W + x] = C_BORDER;

  if (r->num_pts >= 2) {
    uint16_t vlo = r->v_curve[0], vhi = r->v_curve[0];
    uint16_t ihi = 500;
    for (uint8_t i = 0; i < r->num_pts; i++) {
      if (r->v_curve[i] < vlo)
        vlo = r->v_curve[i];
      if (r->v_curve[i] > vhi)
        vhi = r->v_curve[i];
      if (r->i_curve[i] > ihi)
        ihi = r->i_curve[i];
    }
    if (vhi <= vlo + 50)
      vhi = (uint16_t)(vlo + 100);
    if (vlo > 100)
      vlo -= 100;
    vhi += 100;
    ihi = (uint16_t)(((ihi + 499U) / 500U) *
                     500U); /* Round up to clean 0.5A step */

    int px = gx0 + 1;
    int pvy = (gy1 - 1) -
              (int)(((uint32_t)(r->v_curve[0] - vlo) * 38UL) / (vhi - vlo));
    int piy = (gy1 - 1) - (int)(((uint32_t)r->i_curve[0] * 38UL) / ihi);
    for (uint8_t i = 1; i < r->num_pts; i++) {
      int x = gx0 + 1 + ((int)i * (gx1 - gx0 - 2)) / (int)(r->num_pts - 1);
      int vy = (gy1 - 1) -
               (int)(((uint32_t)(r->v_curve[i] - vlo) * 38UL) / (vhi - vlo));
      int iy = (gy1 - 1) - (int)(((uint32_t)r->i_curve[i] * 38UL) / ihi);
      if (vy < gy0)
        vy = gy0;
      if (vy > gy1 - 1)
        vy = gy1 - 1;
      if (iy < gy0)
        iy = gy0;
      if (iy > gy1 - 1)
        iy = gy1 - 1;
      buf_line(gfx_buf, GFX_BUF_W, GFX_BUF_H, px, pvy, x, vy, C_CYAN, 1);
      buf_line(gfx_buf, GFX_BUF_W, GFX_BUF_H, px, piy, x, iy, C_RED, 0);
      px = x;
      pvy = vy;
      piy = iy;
    }

    tft_window(6, 54, 6 + GFX_BUF_W - 1, 54 + 54 - 1);
    tft_push_buf(gfx_buf, GFX_BUF_W * 54);
    /* Left Y-Axis: Voltage (Cyan) */
    snprintf(disp_str, sizeof(disp_str), "%2u.%1u", vhi / 1000U,
             (vhi % 1000U) / 100U);
    tft_str(4, 56, disp_str, C_CYAN, C_CARD);
    snprintf(disp_str, sizeof(disp_str), "%2u.%1u", vlo / 1000U,
             (vlo % 1000U) / 100U);
    tft_str(4, 90, disp_str, C_CYAN, C_CARD);
    /* Right Y-Axis: Current (Red) */
    snprintf(disp_str, sizeof(disp_str), "%u.%1uA", ihi / 1000U,
             (ihi % 1000U) / 100U);
    tft_str(131, 56, disp_str, C_RED, C_CARD);
    tft_str(131, 90, "0.0A", C_RED, C_CARD);
    /* Bottom X-Axis: Time */
    uint32_t min = r->elapsed_sec / 60UL;
    tft_str(30, 100, "0M", C_MUTED, C_CARD);
    snprintf(disp_str, sizeof(disp_str), "%luM", min);
    tft_str(110, 100, disp_str, C_MUTED, C_CARD);
  } else {
    tft_window(6, 54, 6 + GFX_BUF_W - 1, 54 + 54 - 1);
    tft_push_buf(gfx_buf, GFX_BUF_W * 54);
    tft_str(38, 76, "SHORT TEST", C_MUTED, C_CARD);
  }
}

static void draw_capacity_ui(void) {
  if (need_redraw) {
    uint8_t ip = inplace_refresh;
    inplace_refresh = 0;
    need_redraw = 0;
    reset_ui_cache();
    /* Clear ONLY thin outer & inter-tile BG strips (NEVER blanks full screen
     * -> eliminates page-change black flash!) */
    tft_fill(0, 14, 160, 2, C_BG);
    tft_fill(0, 14, 2, 102, C_BG);
    tft_fill(158, 14, 2, 102, C_BG);
    tft_fill(0, 114, 160, 2, C_BG);
    if (cap_page == CP_LIVE) {
      tft_fill(2, 55, 156, 2, C_BG);
      tft_fill(78, 57, 4, 32, C_BG);
      tft_fill(2, 89, 156, 2, C_BG);
      tft_fill(2, 51, 156, 1, C_BG);
      tft_fill(78, 52, 4, 30, C_BG);
      tft_fill(2, 82, 156, 1, C_BG);
    } else if (cap_page == CP_MENU) {
      tft_fill(0, 16, 160, 1, C_BG);
      for (uint8_t r = 0; r < 6; r++)
        tft_fill(2, (uint8_t)(31 + r * 16), 152, 2, C_BG);
      tft_fill(154, 16, 2, 98, C_BG);
      tft_fill(156, 111, 2, 3, C_BG);
    } else if (!ip) {
      tft_fill(2, 16, 156, 98, C_BG);
    }
    draw_cap_header();
    draw_cap_bottom();

    if (cap_page == CP_LIVE) {
      if (!ip) {
        tft_tile(2, 15, 156, 40, C_CARD, C_BORDER, C_LIME, 1);
        tft_tile(2, 57, 76, 32, C_CARD, C_BORDER, C_BLUE, 0);
        tft_tile(82, 57, 76, 32, C_CARD, C_BORDER, C_CYAN, 0);
        tft_tile(2, 91, 156, 23, C_CARD, C_BORDER, C_PURPLE, 1);
        tft_tile(2, 15, 156, 36, C_CARD, C_BORDER, C_LIME, 1);
        tft_tile(2, 52, 76, 30, C_CARD, C_BORDER, C_BLUE, 0);
        tft_tile(82, 52, 76, 30, C_CARD, C_BORDER, C_CYAN, 0);
        tft_tile(2, 83, 156, 31, C_CARD, C_BORDER, C_PURPLE, 1);
      } else {
        tft_tile_border(2, 15, 156, 40, C_BORDER, C_LIME, 1);
        tft_tile_border(2, 57, 76, 32, C_BORDER, C_BLUE, 0);
        tft_tile_border(82, 57, 76, 32, C_BORDER, C_CYAN, 0);
        tft_tile_border(2, 91, 156, 23, C_BORDER, C_PURPLE, 1);
        tft_tile_border(2, 15, 156, 36, C_BORDER, C_LIME, 1);
        tft_tile_border(2, 52, 76, 30, C_BORDER, C_BLUE, 0);
        tft_tile_border(82, 52, 76, 30, C_BORDER, C_CYAN, 0);
        tft_tile_border(2, 83, 156, 31, C_BORDER, C_PURPLE, 1);
      }
      tft_str(7, 61, "V", C_BLUE, C_CARD);
      tft_str(87, 61, "AMP", C_CYAN, C_CARD);
      tft_fill(8, 95, 146, 1, C_GRID);
      tft_str(7, 55, "V", C_BLUE, C_CARD);
      tft_str(87, 55, "AMP", C_CYAN, C_CARD);
    } else if (cap_page == CP_IR) {
      if (ir_cell_cnt > 0) {
        tft_tile(2, 16, 156, 33, C_CARD, C_BORDER, C_CYAN, 1);
        tft_tile(2, 50, 156, 63, C_CARD, C_BORDER, C_BORDER, 0);
      } else {
        tft_tile(2, 16, 156, 29, C_CARD, C_BORDER, C_CYAN, 1);
        tft_tile(2, 48, 156, 65, C_CARD, C_BORDER, C_BORDER, 0);
      }
      tft_str(9, 22, "AVG:", C_MUTED, C_CARD);
      if (ir_has_data) {
        snprintf(disp_str, sizeof(disp_str), "%u", ir_avg_mohm);
        uint8_t ex =
            tft_med(36, 19, disp_str, ir_color_ramp(ir_avg_mohm), C_CARD);
        tft_mohm((uint8_t)(ex + 4), 22, C_TEXT, C_CARD);
        snprintf(disp_str, sizeof(disp_str), "OC:%2lu.%1luV",
                 ir_voc_mv / 1000UL, (ir_voc_mv % 1000UL) / 100UL);
        tft_str(108, 22, disp_str, C_MUTED, C_CARD);
      } else {
        tft_str(40, 22, "---", C_DISC, C_CARD);
        tft_mohm(62, 22, C_DISC, C_CARD);
      }
      /* Per-cell IR strip (only shown when balance tap connected!) */
      if (ir_cell_cnt > 0) {
        const uint16_t cc[3] = {C_RED, C_ORANGE, C_LIME};
        const uint8_t cx[3] = {6, 56, 106};
        for (uint8_t c = 0; c < ir_cell_cnt && c < MAX_CELLS; c++) {
          uint8_t vx = tft_cell_lbl(cx[c], 37, c, cc[c], C_CARD);
          snprintf(disp_str, sizeof(disp_str), "%u", ir_cell_mohm[c]);
          tft_str(vx, 37, disp_str, cc[c], C_CARD);
          uint8_t mx = (uint8_t)(vx + strlen(disp_str) * 6 + 2);
          tft_mohm(mx, 37, cc[c], C_CARD);
        }
      }
      draw_ir_graph_card();
    } else if (cap_page == CP_RESULTS) {
      if (hist.count == 0) {
        tft_tile(6, 38, 148, 44, C_CARD, C_BORDER, C_DISC, 0);
        tft_str(28, 56, "NO SAVED TESTS", C_MUTED, C_CARD);
      } else if (res_detail) {
        const TestResult_t *r = &hist.items[res_cursor];
        tft_tile(2, 16, 156, 34, C_CARD, C_BORDER, C_LIME, 1);
        snprintf(disp_str, sizeof(disp_str), "%5lu", r->mah);
        tft_med(10, 19, disp_str, C_LIME, C_CARD);
        tft_str(64, 23, "mAh", C_MUTED, C_CARD);
        snprintf(disp_str, sizeof(disp_str), "%2lu.%02luWh", r->wh_x100 / 100UL,
                 r->wh_x100 % 100UL);
        tft_str(96, 23, disp_str, C_WHITE, C_CARD);

        const char *rsn = "MANUAL";
        uint16_t rc = C_ORANGE;
        if (r->stop_reason == STOP_LOW_CELL) {
          snprintf(disp_str, sizeof(disp_str), "LOW C%u", r->trip_cell + 1);
          rsn = disp_str;
          rc = C_RED;
        } else if (r->stop_reason == STOP_PACK_CUT) {
          rsn = "CUTOFF";
          rc = C_CYAN;
        } else if (r->stop_reason == STOP_OVP) {
          rsn = "OVP";
          rc = C_RED;
        }
        tft_str(10, 36, rsn, rc, C_CARD);
        snprintf(disp_str, sizeof(disp_str), "%uS %3u", r->cells, r->ir_mohm);
        tft_str(54, 36, disp_str, C_MUTED, C_CARD);
        tft_mohm(93, 36, C_CYAN, C_CARD);
        uint32_t m = r->elapsed_sec / 60UL, s = r->elapsed_sec % 60UL;
        snprintf(disp_str, sizeof(disp_str), "%2lu:%02lu", m, s);
        tft_str(122, 36, disp_str, C_TEXT, C_CARD);

        tft_tile(2, 52, 156, 61, C_CARD, C_BORDER, C_BORDER, 0);
        draw_result_curve(r);
      } else {
        /* Latest result BIG + previous 4 small underneath! */
        const TestResult_t *r0 = &hist.items[0];
        uint8_t s0 = (res_selecting && res_cursor == 0);
        tft_tile(2, 16, 156, 36, s0 ? C_CARD_HI : C_CARD,
                 s0 ? C_CYAN : C_BORDER, s0 ? C_CYAN : C_LIME, 1);
        snprintf(disp_str, sizeof(disp_str), "%5lu", r0->mah);
        tft_hero(8, 20, disp_str, C_LIME, s0 ? C_CARD_HI : C_CARD);
        snprintf(disp_str, sizeof(disp_str), "%2lu.%02luWh",
                 r0->wh_x100 / 100UL, r0->wh_x100 % 100UL);
        tft_str(84, 20, disp_str, C_WHITE, s0 ? C_CARD_HI : C_CARD);
        snprintf(disp_str, sizeof(disp_str), "%uS %3u", r0->cells, r0->ir_mohm);
        tft_str(84, 31, disp_str, C_CYAN, s0 ? C_CARD_HI : C_CARD);
        tft_mohm(123, 31, C_CYAN, s0 ? C_CARD_HI : C_CARD);

        for (uint8_t i = 1; i < hist.count && i < MAX_RESULTS; i++) {
          const TestResult_t *ri = &hist.items[i];
          uint8_t y = (uint8_t)(55 + (i - 1) * 15);
          uint8_t si = (res_selecting && res_cursor == i);
          uint16_t fill = si ? C_CARD_HI : C_CARD;
          tft_tile(2, y, 156, 13, fill, si ? C_CYAN : C_BORDER,
                   si ? C_CYAN : C_BORDER, 1);
          snprintf(disp_str, sizeof(disp_str), "#%u %4lumAh %2lu.%02luWh %3u",
                   i + 1, ri->mah, ri->wh_x100 / 100UL, ri->wh_x100 % 100UL,
                   ri->ir_mohm);
          tft_str(6, (uint8_t)(y + 3), disp_str, si ? C_WHITE : C_MUTED, fill);
          tft_mohm(142, (uint8_t)(y + 3), si ? C_CYAN : C_MUTED, fill);
        }
      }
    }
  }

  draw_cap_header();

  if (cap_page == CP_MENU) {
    uint8_t dut_c = get_dut_cells();
    uint8_t led_th = (uint8_t)((led_en << 1) | light_mode);
    uint32_t cal_beep_key = ((uint32_t)v_cal_pm << 16) | beep_dur_ms;
    uint8_t key_changed =
        (c_cur != cap_menu_cur) || (c_ed != cap_menu_edit) ||
        (c_st != (uint8_t)cap_state) || (c_bal != bal_test_en) ||
        (c_cells != dut_c) || (c_dual != dual_batt) ||
        (c_done != done_alarm_en) || (c_led_th != led_th) ||
        (c_mah != i_set_ma) || (c_wh != v_cut_mv) ||
        (c_sec != cell_min_cut_mv) || (c_ir != cal_beep_key) ||
        (c_v != (uint32_t)buzzer_vol) || (c_i != (uint32_t)chem_type) ||
        (c_p != ((uint32_t)fan_mode << 8 | fan_out_pct));
    if (!key_changed)
      return;
    c_cur = cap_menu_cur;
    c_ed = cap_menu_edit;
    c_st = (uint8_t)cap_state;
    c_bal = bal_test_en;
    c_cells = dut_c;
    c_dual = dual_batt;
    c_done = done_alarm_en;
    c_led_th = led_th;
    c_mah = i_set_ma;
    c_wh = v_cut_mv;
    c_sec = cell_min_cut_mv;
    c_ir = cal_beep_key;
    c_v = (uint32_t)buzzer_vol;
    c_i = (uint32_t)chem_type;
    c_p = ((uint32_t)fan_mode << 8 | fan_out_pct);
    draw_cap_bottom();

    /* Clean minimal 2-tone Settings UI: atomic rows + slim scrollbar */
    const uint8_t vis = 6;
    const uint8_t total_items = 16;
    int8_t start = (cap_menu_cur >= vis) ? (int8_t)(cap_menu_cur - vis + 1) : 0;
    for (uint8_t row = 0; row < vis; row++) {
      int8_t i = (int8_t)(start + row);
      uint8_t y = (uint8_t)(17 + row * 16);
      uint8_t sel = (cap_menu_cur == i);
      uint16_t fill = sel ? C_CARD_HI : C_CARD;
      uint16_t acc = sel ? (cap_menu_edit ? C_ORANGE : C_CYAN) : C_BORDER;
      uint16_t border = sel ? acc : C_BORDER;
      uint16_t lcol = sel ? C_WHITE : C_TEXT;
      uint16_t vcol = sel ? (cap_menu_edit ? C_ORANGE : C_WHITE) : C_CYAN;

      const char *k = "";
      if (i == 0) {
        k = "Load Test";
        snprintf(disp_str, sizeof(disp_str), "%s",
                 (cap_state == CAP_RUNNING)  ? "STOP"
                 : (cap_state == CAP_PAUSED) ? "RESUME"
                                             : "START");
        if (!sel)
          vcol = (cap_state == CAP_RUNNING)  ? C_RED
                 : (cap_state == CAP_PAUSED) ? C_ORANGE
                                             : C_LIME;
      } else if (i == 1) {
        k = "Current";
        snprintf(disp_str, sizeof(disp_str), "%lumA", i_set_ma);
      } else if (i == 2) {
        k = "Pack Cut";
        snprintf(disp_str, sizeof(disp_str), "%lu.%02luV", v_cut_mv / 1000UL,
                 (v_cut_mv % 1000UL) / 10UL);
      } else if (i == 3) {
        k = "Bal Check";
        snprintf(disp_str, sizeof(disp_str), "%s", bal_test_en ? "ON" : "OFF");
        if (!sel)
          vcol = bal_test_en ? C_LIME : C_DISC;
      } else if (i == 4) {
        k = "Cell Min";
        snprintf(disp_str, sizeof(disp_str), "%lu.%02luV",
                 cell_min_cut_mv / 1000UL, (cell_min_cut_mv % 1000UL) / 10UL);
      } else if (i == 5) {
        k = "Battery";
        snprintf(disp_str, sizeof(disp_str), "%s",
                 (chem_type == CHEM_LIPO) ? "LIPO" : "LI-ION");
      } else if (i == 6) {
        k = "Cells";
        if (cell_cfg == CELL_AUTO) {
          if (dual_batt)
            snprintf(disp_str, sizeof(disp_str), "SEP %uS", dut_c);
          else
            snprintf(disp_str, sizeof(disp_str), "AUTO %uS", dut_c);
        } else
          snprintf(disp_str, sizeof(disp_str), "MAN %uS", dut_c);
      } else if (i == 7) {
        k = "Fan";
        if (fan_mode == FAN_AUTO)
          snprintf(disp_str, sizeof(disp_str), "AUTO %u%%", fan_out_pct);
        else
          snprintf(disp_str, sizeof(disp_str), "MAN %u%%", fan_man_pct);
      } else if (i == 8) {
        k = "Volume";
        snprintf(disp_str, sizeof(disp_str), "%u%%", buzzer_vol);
        if (!sel && buzzer_vol == 0)
          vcol = C_DISC;
      } else if (i == 9) {
        k = "Beep Time";
        snprintf(disp_str, sizeof(disp_str), "%ums", beep_dur_ms);
      } else if (i == 10) {
        k = "End Alarm";
        snprintf(disp_str, sizeof(disp_str), "%s",
                 done_alarm_en ? "ON" : "OFF");
        if (!sel)
          vcol = done_alarm_en ? C_LIME : C_DISC;
      } else if (i == 11) {
        k = "StatusLED";
        snprintf(disp_str, sizeof(disp_str), "%s", led_en ? "ON" : "OFF");
        if (!sel)
          vcol = led_en ? C_LIME : C_DISC;
      } else if (i == 12) {
        k = "Theme";
        snprintf(disp_str, sizeof(disp_str), "%s",
                 light_mode ? "WHITE" : "DARK");
      } else if (i == 13) {
        k = "Volt Cal";
        snprintf(disp_str, sizeof(disp_str), "%u", v_cal_pm);
      } else if (i == 14) {
        k = "Monitor";
        snprintf(disp_str, sizeof(disp_str), "OPEN>");
        if (!sel)
          vcol = C_MUTED;
      } else {
        k = "Back";
        snprintf(disp_str, sizeof(disp_str), "LIVE>");
        if (!sel)
          vcol = C_MUTED;
      }

      /* Per-row dirty check: only push rows that actually changed! */
      uint32_t rh = 0x811C9DC5UL;
      rh = (rh ^ (uint32_t)i) * 0x01000193UL;
      rh = (rh ^ (uint32_t)sel) * 0x01000193UL;
      rh = (rh ^ (uint32_t)cap_menu_edit) * 0x01000193UL;
      rh = (rh ^ (uint32_t)vcol) * 0x01000193UL;
      for (const char *p = disp_str; *p; p++)
        rh = (rh ^ (uint8_t)*p) * 0x01000193UL;
      if (rh != c_row_hash[row]) {
        c_row_hash[row] = rh;
        draw_menu_row_atomic(y, k, disp_str, fill, border, acc, lcol, vcol,
                             sel);
      }
    }

    /* Atomic 2x94 scrollbar push (only when scroll offset changes!) */
    if (start != c_sb_start) {
      c_sb_start = start;
      const uint8_t sb_y = 17, sb_h = 94;
      uint8_t thumb_h = (uint8_t)((sb_h * vis) / total_items);
      if (thumb_h < 12)
        thumb_h = 12;
      uint8_t thumb_y =
          (uint8_t)(((uint32_t)start * (sb_h - thumb_h)) / (total_items - vis));
      for (uint8_t ry = 0; ry < sb_h; ry++) {
        uint16_t sc = (ry >= thumb_y && ry < (uint8_t)(thumb_y + thumb_h))
                          ? C_CYAN
                          : C_BORDER;
        gfx_buf[ry * 2] = sc;
        gfx_buf[ry * 2 + 1] = sc;
      }
      tft_window(156, sb_y, 157, (uint8_t)(sb_y + sb_h - 1));
      tft_push_buf(gfx_buf, (uint32_t)2 * sb_h);
    }
    return;
  }

  /* ---- CP_LIVE: ZERO-FLICKER DIRTY-CHECKED WIDGETS ---- */
  if (cap_page == CP_LIVE) {
    if (c_st != (uint8_t)cap_state) {
      c_st = (uint8_t)cap_state;
      draw_cap_bottom();
    }

    uint32_t mah = (uint32_t)(cap_ma_ms / 3600000ULL);
    uint32_t wh = (uint32_t)(eng_mw_ms / 36000000ULL);
    uint32_t sec = elapsed_ms / 1000UL;
    uint32_t ir = ((cap_state == CAP_RUNNING || cap_state == CAP_PAUSED) &&
                   live_ir_mohm > 0)
                      ? live_ir_mohm
                      : ir_avg_mohm;

    if (mah != c_mah) {
      c_mah = mah;
      snprintf(disp_str, sizeof(disp_str), "%5lu", mah);
      tft_hero(8, 19, disp_str, C_LIME, C_CARD);
      tft_hero(8, 18, disp_str, C_LIME, C_CARD);
    }
    if (wh != c_wh) {
      c_wh = wh;
      snprintf(disp_str, sizeof(disp_str), "%2lu.%02luWH", wh / 100UL,
               wh % 100UL);
      tft_str(86, 19, disp_str, C_WHITE, C_CARD);
      tft_str(86, 18, disp_str, C_WHITE, C_CARD);
    }
    if (ir != c_ir) {
      c_ir = ir;
      tft_fill(86, 31, 66, 8, C_CARD);
      tft_fill(86, 29, 66, 8, C_CARD);
      if (ir > 0)
        snprintf(disp_str, sizeof(disp_str), "IR:%lu", ir);
      else
        snprintf(disp_str, sizeof(disp_str), "IR:---");
      tft_str(86, 31, disp_str, C_CYAN, C_CARD);
      tft_str(86, 29, disp_str, C_CYAN, C_CARD);
      uint8_t mx = (uint8_t)(86 + strlen(disp_str) * 6 + 3);
      tft_mohm(mx, 31, C_CYAN, C_CARD);
      tft_mohm(mx, 29, C_CYAN, C_CARD);
    }
    uint32_t fan_key = ((uint32_t)fan_mode << 8) | fan_out_pct;
    if (fan_key != c_fan) {
      c_fan = fan_key;
      char sep = (fan_mode == FAN_AUTO) ? ':' : '*';
      if (fan_out_pct == 0)
        snprintf(disp_str, sizeof(disp_str), "FAN%cOFF ", sep);
      else
        snprintf(disp_str, sizeof(disp_str), "FAN%c%3u%%", sep, fan_out_pct);
      uint16_t fc = (fan_out_pct == 0)
                        ? ((fan_mode == FAN_MANUAL) ? C_CYAN : C_MUTED)
                        : ((fan_mode == FAN_MANUAL) ? C_CYAN : C_ORANGE);
      tft_str(25, 61, disp_str, fc, C_CARD);
      tft_str(25, 55, disp_str, fc, C_CARD);
    }
    if (sec != c_sec) {
      c_sec = sec;
      snprintf(disp_str, sizeof(disp_str), "%02lu:%02lu:%02lu", sec / 3600UL,
               (sec % 3600UL) / 60UL, sec % 60UL);
      tft_str(86, 43, disp_str, C_MUTED, C_CARD);
      tft_str(86, 40, disp_str, C_MUTED, C_CARD);
    }

    uint8_t dut_c = get_dut_cells();
    uint32_t v_top = (dut_c > 0) ? ((uint32_t)dut_c * 4200UL) : 12600UL;
    uint8_t pw = 0;
    if (load_v_disp_mv > v_cut_mv && v_top > v_cut_mv) {
      pw = (uint8_t)(((load_v_disp_mv - v_cut_mv) * 72UL) / (v_top - v_cut_mv));
      if (pw > 72)
        pw = 72;
    }
    if (pw != c_pw) {
      c_pw = pw;
      tft_fill(8, 45, 72, 4, C_BG);
      tft_fill(8, 43, 72, 3, C_BG);
      if (pw > 0)
        tft_fill(8, 45, pw, 4,
        tft_fill(8, 43, pw, 3,
                 (pw < 20)   ? C_RED
                 : (pw < 45) ? C_ORANGE
                             : C_LIME);
    }
    if (load_v_disp_mv != c_v) {
      c_v = load_v_disp_mv;
      snprintf(disp_str, sizeof(disp_str), "%2lu.%02lu",
               load_v_disp_mv / 1000UL, (load_v_disp_mv % 1000UL) / 10UL);
      tft_med(8, 72, disp_str, C_WHITE, C_CARD);
      tft_str(60, 76, "V", C_BLUE, C_CARD);
      tft_med(8, 65, disp_str, C_WHITE, C_CARD);
      tft_str(60, 69, "V", C_BLUE, C_CARD);
    }
    if (load_i_disp_ma != c_i) {
      c_i = load_i_disp_ma;
      snprintf(disp_str, sizeof(disp_str), "%lu.%02lu", load_i_disp_ma / 1000UL,
               (load_i_disp_ma % 1000UL) / 10UL);
      tft_med(90, 72, disp_str, C_WHITE, C_CARD);
      tft_str(138, 76, "A", C_CYAN, C_CARD);
      tft_med(90, 65, disp_str, C_WHITE, C_CARD);
      tft_str(138, 69, "A", C_CYAN, C_CARD);
    }
    if (load_p_mw != c_p) {
      c_p = load_p_mw;
      snprintf(disp_str, sizeof(disp_str), "%2lu.%luW", load_p_mw / 1000UL,
               (load_p_mw % 1000UL) / 100UL);
      tft_str(118, 61, disp_str, (load_p_mw >= FAN_FULL_MW) ? C_RED : C_ORANGE,
      tft_str(118, 55, disp_str, (load_p_mw >= FAN_FULL_MW) ? C_RED : C_ORANGE,
              C_CARD);
    }

    /* Live Pack Cutoff & Per-Cell Minimum Cutoff Strip */
    uint8_t min_on = (bal_test_en && !dual_batt) ? 1 : 0;
    uint32_t cut_key = ((v_cut_mv & 0xFFFFUL) << 16) |
                       (min_on ? (cell_min_cut_mv & 0xFFFFUL) : 0xFFFFUL);
    if (cut_key != c_cut_key) {
      c_cut_key = cut_key;
      tft_fill(8, 86, 146, 8, C_CARD);
      tft_str(9, 86, "CUT:", C_MUTED, C_CARD);
      snprintf(disp_str, sizeof(disp_str), "%2lu.%02lu", v_cut_mv / 1000UL,
               (v_cut_mv % 1000UL) / 10UL);
      tft_str(33, 86, disp_str, C_ORANGE, C_CARD);
      tft_glyph5x7(63, 86, glyph_v_lower, C_ORANGE, C_CARD);

      tft_str(86, 86, "MIN:", C_MUTED, C_CARD);
      if (min_on) {
        snprintf(disp_str, sizeof(disp_str), "%lu.%02lu",
                 cell_min_cut_mv / 1000UL, (cell_min_cut_mv % 1000UL) / 10UL);
        tft_str(110, 86, disp_str, C_ORANGE, C_CARD);
        tft_glyph5x7(134, 86, glyph_v_lower, C_ORANGE, C_CARD);
      } else {
        tft_str(110, 86, "OFF ", C_DISC, C_CARD);
      }
    }

    if (dual_batt) {
      uint32_t jst_mv = get_jst_total_mv();
      uint32_t jst_d10 = jst_mv / 100UL;
      if (c_dual != 1 || c_pwr_v != jst_d10 || c_cells != dut_c) {
        c_dual = 1;
        c_pwr_v = jst_d10;
        c_cells = dut_c;
        c_bal = bal_test_en;
        tft_fill(9, 93, 145, 19, C_CARD);
        tft_str(9, 94, "2-BATT", C_CYAN, C_CARD);
        tft_fill(8, 97, 146, 15, C_CARD);
        tft_str(9, 97, "2-BATT", C_CYAN, C_CARD);
        uint16_t pc = (jst_mv < (uint32_t)auto_cells * 3300UL)   ? C_RED
                      : (jst_mv < (uint32_t)auto_cells * 3500UL) ? C_ORANGE
                                                                 : C_MUTED;
        snprintf(disp_str, sizeof(disp_str), "PWR %uS:%2lu.%1lu", auto_cells,
                 jst_mv / 1000UL, (jst_mv % 1000UL) / 100UL);
        tft_str(76, 94, disp_str, pc, C_CARD);
        tft_glyph5x7(142, 94, glyph_v_lower, pc, C_CARD);
        tft_str(76, 97, disp_str, pc, C_CARD);
        tft_glyph5x7(142, 97, glyph_v_lower, pc, C_CARD);

        tft_str(9, 103, "DUT:", C_MUTED, C_CARD);
        tft_str(9, 105, "DUT:", C_MUTED, C_CARD);
        snprintf(disp_str, sizeof(disp_str), "%uS", dut_c ? dut_c : 1);
        tft_str(33, 103, disp_str, C_WHITE, C_CARD);
        tft_str(106, 103, "BAL:OFF", C_ORANGE, C_CARD);
        tft_str(33, 105, disp_str, C_WHITE, C_CARD);
        tft_str(106, 105, "BAL:OFF", C_ORANGE, C_CARD);
      }
    } else {
      const uint16_t cc[3] = {C_RED, C_ORANGE, C_LIME};
      const uint8_t cx[3] = {9, 58, 107};
      for (uint8_t i = 0; i < MAX_CELLS; i++) {
        uint32_t v10 = (i < active_cells) ? (smooth_mv[i] / 10UL) : 9999UL;
        if (c_dual == 0 && c_cell[i] == v10 && c_cells == active_cells &&
            c_bal == bal_test_en)
          continue;
        c_cell[i] = v10;
        uint8_t x = cx[i];
        if (i < active_cells) {
          uint8_t low = (bal_test_en && smooth_mv[i] < cell_min_cut_mv);
          uint16_t fg = low ? C_RED : cc[i];
          uint8_t vx = tft_cell_lbl(x, 95, i, fg, C_CARD);
          uint8_t vx = tft_cell_lbl(x, 98, i, fg, C_CARD);
          snprintf(disp_str, sizeof(disp_str), "%lu.%02lu",
                   smooth_mv[i] / 1000UL, (smooth_mv[i] % 1000UL) / 10UL);
          tft_str(vx, 95, disp_str, fg, C_CARD);
          tft_glyph5x7((uint8_t)(vx + 24), 95, glyph_v_lower, fg, C_CARD);
          tft_str(vx, 98, disp_str, fg, C_CARD);
          tft_glyph5x7((uint8_t)(vx + 24), 98, glyph_v_lower, fg, C_CARD);
          uint8_t bw =
              (smooth_mv[i] > 2500)
                  ? (uint8_t)(((smooth_mv[i] - 2500UL) * 44UL) / 1750UL)
                  : 0;
          if (bw > 44)
            bw = 44;
          tft_fill(x, 107, 44, 3, C_BG);
          tft_fill(x, 108, 44, 3, C_BG);
          if (bw > 0)
            tft_fill(x, 107, bw, 3, fg);
          tft_fill(x, 108, bw, 3, fg);
        } else {
          uint8_t vx = tft_cell_lbl(x, 95, i, C_DISC, C_CARD);
          tft_str(vx, 95, "--- ", C_DISC, C_CARD);
          tft_fill(x, 107, 44, 3, C_BG);
          uint8_t vx = tft_cell_lbl(x, 98, i, C_DISC, C_CARD);
          tft_str(vx, 98, "--- ", C_DISC, C_CARD);
          tft_fill(x, 108, 44, 3, C_BG);
        }
      }
      c_dual = 0;
      c_cells = active_cells;
      c_bal = bal_test_en;
    }
  }
}

/* ========================================================================= */
/*  BUTTON CONTROLLER                                                        */
/* ========================================================================= */
static void cycle_cell_cfg(int8_t dir) {
  int8_t v = (int8_t)cell_cfg + dir;
  if (v < 0)
    v = 3;
  if (v > 3)
    v = 0;
  cell_cfg = (CellCfg_t)v;
  update_cell_count();
  clamp_iset();
  uint8_t dc = get_dut_cells();
  if (dc > 0) {
    apply_auto_cutoffs(dc);
    apply_default_current(dc);
  }
  mark_cfg_dirty();
}

static void cycle_fan_cfg(int8_t dir) {
  if (dir > 0) {
    if (fan_mode == FAN_AUTO) {
      fan_mode = FAN_MANUAL;
      fan_step_idx = 0;
      fan_man_pct = fan_steps[0];
    } else if (fan_step_idx < 6) {
      fan_step_idx++;
      fan_man_pct = fan_steps[fan_step_idx];
    } else
      fan_mode = FAN_AUTO;
  } else {
    if (fan_mode == FAN_AUTO) {
      fan_mode = FAN_MANUAL;
      fan_step_idx = 6;
      fan_man_pct = fan_steps[6];
    } else if (fan_step_idx > 0) {
      fan_step_idx--;
      fan_man_pct = fan_steps[fan_step_idx];
    } else
      fan_mode = FAN_AUTO;
  }
  update_fan();
}

static void cycle_sound_vol(int8_t dir) {
  int16_t v = (int16_t)buzzer_vol + (int16_t)dir * 10;
  if (v < 0)
    v = 0;
  if (v > 100)
    v = 100;
  buzzer_vol = (uint8_t)v;
  mark_cfg_dirty();
}

static void process_buttons(void) {
  uint8_t mid_s, mid_l, l_click, r_click, l_rep, r_rep;
  __disable_irq();
  mid_s = ev_mid_short;
  ev_mid_short = 0;
  mid_l = ev_mid_long;
  ev_mid_long = 0;
  l_click = ev_left;
  ev_left = 0;
  r_click = ev_right;
  ev_right = 0;
  l_rep = ev_left_rep;
  ev_left_rep = 0;
  r_rep = ev_right_rep;
  ev_right_rep = 0;
  __enable_irq();

  /* ---- LONG PRESS MIDDLE (>= 550 ms) ---- */
  if (mid_l) {
    if (app_mode == MODE_MONITOR) {
      if (in_mon_settings) {
        in_mon_settings = 0;
        mon_set_edit = 0;
        need_redraw = 1;
        clear_nav_events();
        play_sound(SND_NAV);
      } else if (critical_fault || imbalance_fault) {
        is_muted = !is_muted;
      }
    } else if (cap_page == CP_LIVE) {
      /* HOLD RUN/STOP ONLY ON CAP LIVE! */
      if (cap_state == CAP_RUNNING || cap_state == CAP_PAUSED) {
        cap_stop(CAP_IDLE, STOP_MANUAL, 1);
        play_sound(SND_STOP);
      } else {
        cap_start();
      }
    } else if (cap_page == CP_IR) {
      /* HOLD ON IR PAGE TRIGGERS 2-SECOND DC-IR TEST! */
      run_dc_ir_sweep();
    } else if (cap_page == CP_RESULTS) {
      /* HOLD TO GO BACK: detail -> list -> exit selection -> CAP LIVE */
      if (res_detail) {
        res_detail = 0;
        res_selecting = 1;
      } else if (res_selecting) {
        res_selecting = 0;
      } else {
        cap_page = CP_LIVE;
        mark_cfg_dirty();
      }
      clear_nav_events();
      need_redraw = 1;
      play_sound(SND_NAV);
    } else if (cap_page == CP_MENU) {
      cap_page = CP_LIVE;
      cap_menu_edit = 0;
      need_redraw = 1;
      clear_nav_events();
      play_sound(SND_NAV);
    }
    return;
  }

  /* ---- SHORT PRESS MIDDLE ---- */
  if (mid_s) {
    if (app_mode == MODE_MONITOR) {
      if (!in_mon_settings) {
        in_mon_settings = 1;
        mon_set_cur = 0;
        mon_set_edit = 0;
        need_redraw = 1;
        clear_nav_events();
        play_sound(SND_SELECT);
      } else {
        if (mon_set_cur == 7) {
          in_mon_settings = 0;
          mon_set_edit = 0;
          need_redraw = 1;
          clear_nav_events();
          play_sound(SND_NAV);
        } else if (mon_set_cur == 0) {
          app_mode = MODE_CAPACITY;
          in_mon_settings = 0;
          cap_page = CP_LIVE;
          need_redraw = 1;
          clear_nav_events();
          mark_cfg_dirty();
          play_sound(SND_SELECT);
        } else if (mon_set_cur == 1) {
          chem_type = (chem_type == CHEM_LION) ? CHEM_LIPO : CHEM_LION;
          uint8_t dc = get_dut_cells();
          if (dc > 0) {
            apply_auto_cutoffs(dc);
            apply_default_current(dc);
          }
          mark_cfg_dirty();
          play_sound(SND_CLICK);
        } else if (mon_set_cur == 6) {
          buzzer_vol = (buzzer_vol >= 100) ? 0 : (uint8_t)(buzzer_vol + 10);
          mark_cfg_dirty();
          play_sound(SND_SELECT);
        } else {
          mon_set_edit = !mon_set_edit;
          play_sound(SND_SELECT);
        }
      }
    } else if (cap_page == CP_MENU) {
      if (cap_menu_cur == 0) {
        if (cap_state == CAP_RUNNING) {
          cap_stop(CAP_IDLE, STOP_MANUAL, 1);
          play_sound(SND_STOP);
        } else if (cap_state == CAP_PAUSED) {
          cap_resume();
        } else {
          cap_start();
        }
      } else if (cap_menu_cur == 3) {
        if (dual_batt) {
          bal_test_en = 0;
          play_sound(SND_CLICK);
        } else {
          bal_test_en = !bal_test_en;
          mark_cfg_dirty();
          play_sound(SND_SELECT);
        }
      } else if (cap_menu_cur == 5) {
        chem_type = (chem_type == CHEM_LION) ? CHEM_LIPO : CHEM_LION;
        uint8_t dc = get_dut_cells();
        if (dc > 0) {
          apply_auto_cutoffs(dc);
          apply_default_current(dc);
        }
        mark_cfg_dirty();
        play_sound(SND_SELECT);
      } else if (cap_menu_cur == 10) {
        done_alarm_en = !done_alarm_en;
        mark_cfg_dirty();
        play_sound(done_alarm_en ? SND_SELECT : SND_CLICK);
      } else if (cap_menu_cur == 11) {
        led_en = !led_en;
        mark_cfg_dirty();
        play_sound(led_en ? SND_SELECT : SND_CLICK);
      } else if (cap_menu_cur == 12) {
        apply_theme(!light_mode);
        need_redraw = 1;
        mark_cfg_dirty();
        play_sound(SND_SELECT);
      } else if (cap_menu_cur == 14) {
        app_mode = MODE_MONITOR;
        in_mon_settings = 0;
        need_redraw = 1;
        clear_nav_events();
        mark_cfg_dirty();
        play_sound(SND_SELECT);
      } else if (cap_menu_cur == 15) {
        cap_page = CP_LIVE;
        cap_menu_edit = 0;
        need_redraw = 1;
        clear_nav_events();
        mark_cfg_dirty();
        play_sound(SND_NAV);
      } else {
        cap_menu_edit = !cap_menu_edit;
        play_sound(SND_SELECT);
      }
    } else if (cap_page == CP_RESULTS) {
      if (hist.count == 0) {
        cap_page = CP_LIVE;
        res_selecting = 0;
        res_detail = 0;
        need_redraw = 1;
        mark_cfg_dirty();
        play_sound(SND_NAV);
      } else if (res_detail) {
        res_detail = 0;
        res_selecting = 1;
        need_redraw = 1;
        play_sound(SND_NAV);
      } else if (!res_selecting) {
        res_selecting = 1;
        res_cursor = 0;
        need_redraw = 1;
        play_sound(SND_SELECT);
      } else {
        res_detail = 1;
        need_redraw = 1;
        play_sound(SND_SELECT);
      }
    } else if (cap_page == CP_LIVE &&
               (cap_state == CAP_RUNNING || cap_state == CAP_PAUSED)) {
      /* Single tap middle button pauses/resumes while a test is active! */
      if (cap_state == CAP_RUNNING)
        cap_pause();
      else
        cap_resume();
    } else {
      cap_page = CP_MENU;
      cap_menu_edit = 0;
      need_redraw = 1;
      clear_nav_events();
      play_sound(SND_SELECT);
    }
    return;
  }

  /* ---- LEFT / RIGHT ---- */
  uint8_t allow_rep = (in_mon_settings && mon_set_edit) ||
                      (app_mode == MODE_CAPACITY && cap_page == CP_MENU);
  uint8_t l = l_click || (allow_rep && l_rep);
  uint8_t r = r_click || (allow_rep && r_rep);
  if (l == r)
    return;
  int8_t dir = r ? 1 : -1;

  if (app_mode == MODE_MONITOR) {
    if (!in_mon_settings) {
      mon_page ^= 1;
      need_redraw = 1;
      mark_cfg_dirty();
      play_sound(SND_NAV);
    } else if (!mon_set_edit) {
      mon_set_cur = (int8_t)((mon_set_cur + dir + 8) % 8);
      play_sound(SND_CLICK);
    } else {
      if (mon_set_cur == 2) {
        if (r && set_low_v_mv < 3600)
          set_low_v_mv += 50;
        if (l && set_low_v_mv > 2500)
          set_low_v_mv -= 50;
        mark_cfg_dirty();
      } else if (mon_set_cur == 3) {
        if (r && set_high_v_mv < 4350)
          set_high_v_mv += 20;
        if (l && set_high_v_mv > 4100)
          set_high_v_mv -= 20;
        mark_cfg_dirty();
      } else if (mon_set_cur == 4) {
        if (r && set_delta_v_mv < 200)
          set_delta_v_mv += 10;
        if (l && set_delta_v_mv > 20)
          set_delta_v_mv -= 10;
        mark_cfg_dirty();
      } else if (mon_set_cur == 5 && (l_click || r_click))
        cycle_cell_cfg(dir);
      play_sound(SND_CLICK);
    }
    return;
  }

  if (cap_page == CP_MENU) {
    if (!cap_menu_edit) {
      cap_menu_cur = (int8_t)((cap_menu_cur + dir + 16) % 16);
      play_sound(SND_CLICK);
    } else {
      if (cap_menu_cur == 1) {
        uint32_t mx = get_max_i();
        if (r && i_set_ma + I_SET_STEP_MA <= mx)
          i_set_ma += I_SET_STEP_MA;
        if (l && i_set_ma >= I_SET_MIN_MA + I_SET_STEP_MA)
          i_set_ma -= I_SET_STEP_MA;
        if (cap_state == CAP_RUNNING)
          set_load_pwm_ma(i_set_ma);
        store_active_profile(get_dut_cells());
        mark_cfg_dirty();
      } else if (cap_menu_cur == 2) {
        uint32_t vmax = get_dut_cells() ? ((uint32_t)get_dut_cells() * 4250UL)
                                        : V_CUT_MAX_MV;
        if (r && v_cut_mv < vmax)
          v_cut_mv += V_CUT_STEP_MV;
        if (l && v_cut_mv > V_CUT_MIN_MV)
          v_cut_mv -= V_CUT_STEP_MV;
        store_active_profile(get_dut_cells());
        mark_cfg_dirty();
      } else if (cap_menu_cur == 4) {
        if (r && cell_min_cut_mv < C_MIN_MAX_MV)
          cell_min_cut_mv += C_MIN_STEP_MV;
        if (l && cell_min_cut_mv > C_MIN_MIN_MV)
          cell_min_cut_mv -= C_MIN_STEP_MV;
        store_active_profile(get_dut_cells());
        mark_cfg_dirty();
      } else if (cap_menu_cur == 6 && (l_click || r_click))
        cycle_cell_cfg(dir);
      else if (cap_menu_cur == 7 && (l_click || r_click))
        cycle_fan_cfg(dir);
      else if (cap_menu_cur == 8)
        cycle_sound_vol(dir);
      else if (cap_menu_cur == 9) {
        if (r && beep_dur_ms < 250U)
          beep_dur_ms += 5U;
        if (l && beep_dur_ms > 5U)
          beep_dur_ms -= 5U;
        mark_cfg_dirty();
      } else if (cap_menu_cur == 13) {
        if (r && v_cal_pm < 1080)
          v_cal_pm++;
        if (l && v_cal_pm > 950)
          v_cal_pm--;
        mark_cfg_dirty();
      }
      play_sound(SND_CLICK);
    }
  } else if (cap_page == CP_RESULTS && (res_selecting || res_detail) &&
             hist.count > 0) {
    res_cursor = (uint8_t)((res_cursor + dir + hist.count) % hist.count);
    need_redraw = 1;
    play_sound(SND_CLICK);
  } else if (cap_page == CP_LIVE) {
    cap_page = r ? CP_RESULTS : CP_MENU;
    res_selecting = 0;
    res_detail = 0;
    need_redraw = 1;
    mark_cfg_dirty();
    play_sound(SND_NAV);
  } else if (cap_page == CP_RESULTS) {
    cap_page = r ? CP_IR : CP_LIVE;
    res_selecting = 0;
    res_detail = 0;
    need_redraw = 1;
    mark_cfg_dirty();
    play_sound(SND_NAV);
  } else if (cap_page == CP_IR) {
    cap_page = r ? CP_LIVE : CP_RESULTS;
    res_selecting = 0;
    res_detail = 0;
    need_redraw = 1;
    mark_cfg_dirty();
    play_sound(SND_NAV);
  }
}

/* ========================================================================= */
/*  MAIN                                                                     */
/* ========================================================================= */
int main(void) {
  clock_init();
  gpio_init();
  pwm_init();
  buzzer_timer_init();
  led_timer_init();
  adc_init();
  spi1_init();

  cfg_load();
  hist_load();

  /* Safety boot overrides: Load OFF, Fan AUTO */
  fan_mode = FAN_AUTO;
  cap_state = CAP_IDLE;
  set_load_pwm_ma(0);
  set_fan_pwm_pct(0);

  tft_init();
  reset_ui_cache();
  last_tft_refresh_ms = uwTick;
  play_sound(SND_SELECT);

  const uint32_t cal_divs[MAX_CELLS] = {CAL_DIV_C1, CAL_DIV_C2, CAL_DIV_C3};
  uint32_t last_loop = 0;

  while (1) {
    process_buttons();
    process_audio();

    if (cfg_dirty && !ir_running && cap_state != CAP_RUNNING &&
        cap_state != CAP_PAUSED && tone_seq == NULL &&
        (int32_t)(uwTick - cfg_save_tick) >= 0) {
      cfg_save_now();
    }

    /* Invisible background display recovery every 3 seconds */
    if (!ir_running && !popup_until_ms &&
        (uwTick - last_tft_refresh_ms >= 3000UL)) {
      last_tft_refresh_ms = uwTick;
      tft_silent_refresh();
    }

    if (uwTick - last_loop >= LOOP_MS) {
      last_loop = uwTick;

      for (uint8_t c = 0; c < MAX_CELLS; c++) {
        uint16_t raw = adc_read_avg(c, 64);
        uint32_t mv = ((uint32_t)raw * 100000UL) / cal_divs[c];
        mv = (mv > VOLTAGE_OFFSET_MV) ? (mv - VOLTAGE_OFFSET_MV) : 0;
        if (smooth_mv[c] == 0)
          smooth_mv[c] = mv;
        else
          smooth_mv[c] = ((mv * 25UL) + (smooth_mv[c] * 75UL)) / 100UL;
      }

      update_cell_count();
      clamp_iset();

      uint32_t total_mv = 0;
      for (uint8_t c = 0; c < active_cells; c++)
        total_mv += smooth_mv[c];

      if (!hist_primed) {
        for (uint8_t c = 0; c < MAX_CELLS; c++)
          for (int i = 0; i < MON_GRAPH_W; i++)
            mon_hist[c][i] = (uint16_t)smooth_mv[c];
        hist_primed = 1;
      }
      for (uint8_t c = 0; c < MAX_CELLS; c++) {
        memmove(mon_hist[c], mon_hist[c] + 1,
                (MON_GRAPH_W - 1) * sizeof(uint16_t));
        mon_hist[c][MON_GRAPH_W - 1] = (uint16_t)smooth_mv[c];
      }

      update_load_engine();

      if (popup_until_ms) {
        if ((int32_t)(uwTick - popup_until_ms) >= 0) {
          popup_until_ms = 0;
          reset_ui_cache();
          need_redraw = 1;
        }
      } else {
        if (app_mode == MODE_MONITOR)
          draw_monitor_ui(total_mv);
        else
          draw_capacity_ui();
      }
    }
  }
}

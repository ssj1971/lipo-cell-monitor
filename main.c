/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : 3S Smart Telemetry - Dynamic 0.5V Min Graph Scale + Labels
 *
 * STM32F411 / STM32F401: Sector 7 (0x08060000) used for non-volatile storage.
 * Wiring:
 *   Display CLK / SCLK -> PB3
 *   Display DIN / MOSI -> PB5
 *   Display CS         -> PB7
 *   Display DC         -> PB6
 *   Display RST        -> PB4
 *   Display BL         -> PB9
 *   Buzzer             -> PB12
 *   Buttons            -> PB13 (Left), PB14 (Mid), PB15 (Right)
 ******************************************************************************
 */
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

#define NUM_CELLS           3
#define OVERSAMPLES         64
#define VOLTAGE_OFFSET_MV   50
#define SMOOTH_FACTOR       40
#define BTN_DEBOUNCE_MS     20

/* ST7735 resolution rotated to 160 x 128 */
#define TFT_WIDTH           160
#define TFT_HEIGHT          128
#define GRAPH_X_START       4
#define GRAPH_Y_TOP         56
#define GRAPH_W             152
#define GRAPH_H             46
#define GRAPH_UPDATE_MS     65

/* Flash Configuration Persistence Definitions (Sector 7) */
#define FLASH_CONFIG_ADDR   0x08060000U
#define FLASH_CONFIG_MAGIC  0x5333424DU /* "S3BM" in ASCII */

/* Fast direct register pin manipulations */
#define TFT_SCLK_HIGH()     GPIOB->BSRR = GPIO_PIN_3
#define TFT_SCLK_LOW()      GPIOB->BSRR = (uint32_t)GPIO_PIN_3 << 16U
#define TFT_MOSI_HIGH()     GPIOB->BSRR = GPIO_PIN_5
#define TFT_MOSI_LOW()      GPIOB->BSRR = (uint32_t)GPIO_PIN_5 << 16U
#define TFT_CS_HIGH()       GPIOB->BSRR = GPIO_PIN_7
#define TFT_CS_LOW()        GPIOB->BSRR = (uint32_t)GPIO_PIN_7 << 16U
#define TFT_DC_HIGH()       GPIOB->BSRR = GPIO_PIN_6
#define TFT_DC_LOW()        GPIOB->BSRR = (uint32_t)GPIO_PIN_6 << 16U
#define TFT_RST_HIGH()      GPIOB->BSRR = GPIO_PIN_4
#define TFT_RST_LOW()       GPIOB->BSRR = (uint32_t)GPIO_PIN_4 << 16U
#define TFT_BL_HIGH()       GPIOB->BSRR = GPIO_PIN_9
#define TFT_BL_LOW()        GPIOB->BSRR = (uint32_t)GPIO_PIN_9 << 16U

#define BUZZER_ON()         GPIOB->BSRR = GPIO_PIN_12
#define BUZZER_OFF()        GPIOB->BSRR = (uint32_t)GPIO_PIN_12 << 16U
#define BTN_LEFT_READ()     (!(GPIOB->IDR & GPIO_PIN_13))
#define BTN_MID_READ()      (!(GPIOB->IDR & GPIO_PIN_14))
#define BTN_RIGHT_READ()    (!(GPIOB->IDR & GPIO_PIN_15))

#define RGB888(r,g,b) ((uint16_t)((((r)&0xF8)<<8)|(((g)&0xFC)<<3)|((b)>>3)))

/* Modern neutral dark palette */
#define COLOR_BG_TOP        RGB888(22, 24, 29)
#define COLOR_BG_BOTTOM     RGB888(14, 16, 20)
#define COLOR_CARD          RGB888(30, 34, 42)
#define COLOR_SELECTED      RGB888(42, 48, 60)
#define COLOR_BORDER        RGB888(52, 60, 75)
#define COLOR_TRACK         RGB888(40, 46, 56)
#define COLOR_GRID          RGB888(36, 41, 50)
#define COLOR_GRAPH_TOP     RGB888(18, 20, 25)
#define COLOR_GRAPH_BOTTOM  RGB888(26, 30, 38)
#define COLOR_TEXT          RGB888(240, 244, 248)
#define COLOR_TEXT_MUTED    RGB888(148, 160, 178)
#define COLOR_TEXT_DIM      RGB888(100, 112, 130)
#define COLOR_ACCENT_A      RGB888(6,  182, 212)
#define COLOR_ACCENT_B      RGB888(139, 92, 246)
#define COLOR_C1            RGB888(244, 63, 94)
#define COLOR_C1_LIGHT      RGB888(251, 113, 133)
#define COLOR_C2            RGB888(245, 158, 11)
#define COLOR_C2_LIGHT      RGB888(251, 191, 36)
#define COLOR_C3            RGB888(16,  185, 129)
#define COLOR_C3_LIGHT      RGB888(52,  211, 153)
#define COLOR_PACK          RGB888(59,  130, 246)
#define COLOR_WARN          RGB888(239, 68, 68)
#define COLOR_WARN_LIGHT    RGB888(248, 113, 113)
#define COLOR_DISC          RGB888(100, 112, 130)

typedef enum { 
    UI_STATE_DASHBOARD = 0, 
    UI_STATE_SETTINGS 
} SystemUIState_t;

typedef struct {
    uint32_t magic;
    uint32_t low_v_mv;
    uint32_t high_v_mv;
    uint32_t delta_v_mv;
    uint32_t buzzer_en;
} SystemConfig_t;

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

uint16_t adc_buffer[NUM_CELLS * OVERSAMPLES];
char usb_msg[160], disp_str[24];
uint32_t smooth_c1_mv, smooth_c2_mv, smooth_c3_mv;
uint16_t hist_c1[GRAPH_W], hist_c2[GRAPH_W], hist_c3[GRAPH_W];
uint16_t graph_buf[GRAPH_W * GRAPH_H];
uint8_t grid_offset, history_primed, flash_state;
uint32_t last_graph_tick, active_max_mv = 4200, active_min_mv = 3700;

/* Active settings loaded from Flash */
uint32_t set_low_v_mv = 3200, set_high_v_mv = 4250, set_delta_v_mv = 60;
uint8_t set_buzzer_en = 1, is_muted;

uint8_t battery_connected, warn_c1, warn_c2, warn_c3, critical_fault, imbalance_fault;
uint8_t imbalance_beep_phase, buzzer_state;
uint32_t imbalance_phase_tick, last_delta_beep_cycle, last_buzzer_toggle;
SystemUIState_t current_ui = UI_STATE_DASHBOARD;
int8_t menu_cursor;
uint8_t menu_editing, mid_long_triggered;
uint32_t last_btn_press_tick, mid_press_start;

/* Non-blocking 20ms tactile beep timer */
uint32_t btn_beep_start_tick = 0;
uint8_t btn_beep_active = 0;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void updateSettingsUI(void);
static void updateDashboardUI(uint32_t c1, uint32_t c2, uint32_t c3, uint32_t total);

static void LoadConfigFromFlash(void) {
    const SystemConfig_t *flash_cfg = (const SystemConfig_t *)FLASH_CONFIG_ADDR;
    if (flash_cfg->magic == FLASH_CONFIG_MAGIC) {
        set_low_v_mv   = flash_cfg->low_v_mv;
        set_high_v_mv  = flash_cfg->high_v_mv;
        set_delta_v_mv = flash_cfg->delta_v_mv;
        set_buzzer_en  = (uint8_t)flash_cfg->buzzer_en;
    }
}

static void SaveConfigToFlash(void) {
    HAL_FLASH_Unlock();
    
    FLASH_EraseInitTypeDef eraseInitStruct;
    uint32_t sectorError = 0;
    eraseInitStruct.TypeErase    = FLASH_TYPEERASE_SECTORS;
    eraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    eraseInitStruct.Sector       = FLASH_SECTOR_7;
    eraseInitStruct.NbSectors    = 1;
    
    if (HAL_FLASHEx_Erase(&eraseInitStruct, &sectorError) == HAL_OK) {
        SystemConfig_t cfg;
        cfg.magic       = FLASH_CONFIG_MAGIC;
        cfg.low_v_mv    = set_low_v_mv;
        cfg.high_v_mv   = set_high_v_mv;
        cfg.delta_v_mv  = set_delta_v_mv;
        cfg.buzzer_en   = (uint32_t)set_buzzer_en;
        
        uint32_t *src = (uint32_t *)&cfg;
        for (uint32_t i = 0; i < sizeof(SystemConfig_t) / 4; i++) {
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_CONFIG_ADDR + (i * 4), src[i]);
        }
    }
    
    HAL_FLASH_Lock();
}

static void TriggerButtonBeep(void) {
    if (!set_buzzer_en) return;
    btn_beep_start_tick = HAL_GetTick();
    btn_beep_active = 1;
    BUZZER_ON();
}

static void ServiceButtonBeep(void) {
    if (btn_beep_active) {
        if (HAL_GetTick() - btn_beep_start_tick >= 20) {
            btn_beep_active = 0;
            BUZZER_OFF();
        }
    }
}

static inline void TFT_Write_Byte(uint8_t d) {
    for (uint8_t i = 0; i < 8; i++) {
        if (d & 0x80) TFT_MOSI_HIGH();
        else TFT_MOSI_LOW();
        TFT_SCLK_LOW();
        TFT_SCLK_HIGH();
        d <<= 1;
    }
}

static void TFT_Send_Cmd(uint8_t d) { 
    TFT_DC_LOW();
    TFT_CS_LOW();
    TFT_Write_Byte(d);
    TFT_CS_HIGH(); 
}

static void TFT_Send_Data(uint8_t d) { 
    TFT_DC_HIGH();
    TFT_CS_LOW();
    TFT_Write_Byte(d);
    TFT_CS_HIGH(); 
}

static void TFT_SetWindow(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) { 
    TFT_Send_Cmd(0x2A);
    TFT_Send_Data(0);
    TFT_Send_Data(x0);
    TFT_Send_Data(0);
    TFT_Send_Data(x1);
    TFT_Send_Cmd(0x2B);
    TFT_Send_Data(0);
    TFT_Send_Data(y0);
    TFT_Send_Data(0);
    TFT_Send_Data(y1);
    TFT_Send_Cmd(0x2C); 
}

static void TFT_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t c) {
    if(x >= TFT_WIDTH || y >= TFT_HEIGHT || !w || !h) return;
    if((uint16_t)x + w > TFT_WIDTH) w = TFT_WIDTH - x;
    if((uint16_t)y + h > TFT_HEIGHT) h = TFT_HEIGHT - y;
    TFT_SetWindow(x, y, x + w - 1, y + h - 1);
    TFT_DC_HIGH();
    TFT_CS_LOW();
    
    uint8_t hi = (uint8_t)(c >> 8), lo = (uint8_t)c;
    uint32_t total = (uint32_t)w * h;
    for(uint32_t i = 0; i < total; i++) {
        TFT_Write_Byte(hi);
        TFT_Write_Byte(lo);
    }
    TFT_CS_HIGH();
}

static void TFT_PushBuffer(uint16_t *b, uint32_t n) { 
    TFT_DC_HIGH();
    TFT_CS_LOW();
    for(uint32_t i = 0; i < n; i++) {
        TFT_Write_Byte((uint8_t)(b[i] >> 8));
        TFT_Write_Byte((uint8_t)b[i]);
    }
    TFT_CS_HIGH(); 
}

static void TFT_FillRoundRectFast(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t c) { 
    TFT_FillRect(x + 2, y, w - 4, h, c);
    TFT_FillRect(x, y + 2, 2, h - 4, c);
    TFT_FillRect(x + w - 2, y + 2, 2, h - 4, c);
    TFT_FillRect(x + 1, y + 1, 1, 1, c);
    TFT_FillRect(x + w - 2, y + 1, 1, 1, c);
    TFT_FillRect(x + 1, y + h - 2, 1, 1, c);
    TFT_FillRect(x + w - 2, y + h - 2, 1, 1, c); 
}

static void TFT_DrawRoundRectFast(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t c) { 
    TFT_FillRect(x + 2, y, w - 4, 1, c);
    TFT_FillRect(x + 2, y + h - 1, w - 4, 1, c);
    TFT_FillRect(x, y + 2, 1, h - 4, c);
    TFT_FillRect(x + w - 1, y + 2, 1, h - 4, c);
    TFT_FillRect(x + 1, y + 1, 1, 1, c);
    TFT_FillRect(x + w - 2, y + 1, 1, 1, c);
    TFT_FillRect(x + 1, y + h - 2, 1, 1, c);
    TFT_FillRect(x + w - 2, y + h - 2, 1, 1, c); 
}

/* Compact 5 x 7 glyph set */
static const uint8_t glyphs[][5] = {
    {0,0,0,0,0},{0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{1,0x71,9,5,3},{0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1E},
    {0,0x36,0x36,0,0},{0x08,0x14,0x22,0x41,0},{0x20,0x10,8,4,2},{0x14,0x14,0x14,0x14,0x14},{0,0x60,0x60,0,0},{0,0x41,0x22,0x14,8},{0x08,0x08,0x3E,0x08,0x08},
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,9,9,9,1},{0x3E,0x41,0x49,0x49,0x7A},{0x7F,8,8,8,0x7F},{0,0x41,0x7F,0x41,0},{0x20,0x40,0x41,0x3F,1},{0x7F,8,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},{0x7F,2,0x0C,2,0x7F},{0x7F,4,8,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},{0x7F,9,9,9,6},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,9,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},{1,1,0x7F,1,1},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x7F,0x20,0x18,0x20,0x7F},{0x63,0x14,8,0x14,0x63},{7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43}
};

static const uint8_t *Glyph(char c) { 
    if(c >= 'a' && c <= 'z') c -= 32; 
    if(c == ' ') return glyphs[0];
    if(c >= '0' && c <= '9') return glyphs[1 + c - '0'];
    if(c == ':') return glyphs[11];
    if(c == '<') return glyphs[12];
    if(c == '/') return glyphs[13];
    if(c == '=') return glyphs[14];
    if(c == '.') return glyphs[15];
    if(c == '>') return glyphs[16];
    if(c == '+') return glyphs[17];
    if(c >= 'A' && c <= 'Z') return glyphs[18 + c - 'A'];
    return glyphs[0]; 
}

static void TFT_DrawChar(uint8_t x, uint8_t y, char c, uint16_t fg, uint16_t bg) {
    const uint8_t *g = Glyph(c);
    TFT_SetWindow(x, y, x + 5, y + 7);
    TFT_DC_HIGH();
    TFT_CS_LOW();
    for(uint8_t r = 0; r < 8; r++) {
        for(uint8_t q = 0; q < 6; q++) {
            uint16_t p = (q < 5 && r < 7 && ((g[q] >> r) & 1)) ? fg : bg;
            TFT_Write_Byte((uint8_t)(p >> 8));
            TFT_Write_Byte((uint8_t)p);
        }
    }
    TFT_CS_HIGH();
}

static void TFT_DrawString(uint8_t x, uint8_t y, const char *s, uint16_t fg, uint16_t bg) {
    while(*s && x <= 154) {
        TFT_DrawChar(x, y, *s++, fg, bg);
        x += 6;
    }
}

/* In-buffer character drawing directly onto graph buffer (no flicker/window thrashing) */
static void DrawCharToBuf(uint8_t x, uint8_t y, char c, uint16_t color) {
    const uint8_t *g = Glyph(c);
    for (uint8_t col = 0; col < 5; col++) {
        if (x + col >= GRAPH_W) break;
        uint8_t line = g[col];
        for (uint8_t row = 0; row < 7; row++) {
            if (y + row >= GRAPH_H) break;
            if (line & (1 << row)) {
                graph_buf[(y + row) * GRAPH_W + (x + col)] = color;
            }
        }
    }
}

static void DrawStringToBuf(uint8_t x, uint8_t y, const char *s, uint16_t color) {
    while (*s && (x + 6 <= GRAPH_W)) {
        DrawCharToBuf(x, y, *s++, color);
        x += 6;
    }
}

static uint16_t ColorLerp565(uint16_t a, uint16_t b, uint8_t t) {
    int r = ((a >> 11) & 31) + ((((b >> 11) & 31) - ((a >> 11) & 31)) * t) / 255;
    int g = ((a >> 5) & 63) + ((((b >> 5) & 63) - ((a >> 5) & 63)) * t) / 255;
    int z = (a & 31) + (((b & 31) - (a & 31)) * t) / 255;
    return (r << 11) | (g << 5) | z;
}

static void TFT_FillGradientV(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t a, uint16_t b) {
    for(uint8_t i = 0; i < h; i++) {
        TFT_FillRect(x, y + i, w, 1, ColorLerp565(a, b, (uint8_t)(i * 255U / ((h > 1) ? h - 1 : 1))));
    }
}

static void TFT_FillGradientH(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t a, uint16_t b) {
    for(uint8_t i = 0; i < w; i++) {
        TFT_FillRect(x + i, y, 1, h, ColorLerp565(a, b, (uint8_t)(i * 255U / ((w > 1) ? w - 1 : 1))));
    }
}

static void DrawBackground(void) {
    TFT_FillGradientV(0, 0, TFT_WIDTH, TFT_HEIGHT, COLOR_BG_TOP, COLOR_BG_BOTTOM);
}

static void DrawFooter(const char *c) {
    TFT_FillRoundRectFast(4, 107, 43, 15, COLOR_CARD);
    TFT_DrawRoundRectFast(4, 107, 43, 15, COLOR_BORDER);
    TFT_DrawString(10, 111, "< DEC", COLOR_TEXT_MUTED, COLOR_CARD);
    TFT_FillGradientH(57, 107, 46, 15, COLOR_ACCENT_A, COLOR_ACCENT_B);
    TFT_FillRoundRectFast(59, 109, 42, 11, COLOR_SELECTED);
    TFT_DrawString(64, 111, c, COLOR_TEXT, COLOR_SELECTED);
    TFT_FillRoundRectFast(113, 107, 43, 15, COLOR_CARD);
    TFT_DrawRoundRectFast(113, 107, 43, 15, COLOR_BORDER);
    TFT_DrawString(119, 111, "INC >", COLOR_TEXT_MUTED, COLOR_CARD);
}

static void DrawVLineBuf(uint8_t x, uint8_t a, uint8_t b, uint16_t c) {
    uint8_t s = a < b ? a : b, e = a < b ? b : a;
    for(uint8_t y = s; y <= e; y++) {
        if(y < GRAPH_H) graph_buf[y * GRAPH_W + x] = c;
    }
}

static uint8_t GraphY(uint32_t m) {
    if(m <= active_min_mv) return GRAPH_H - 1;
    if(m >= active_max_mv) return 0;
    return (GRAPH_H - 1) - ((m - active_min_mv) * (GRAPH_H - 1)) / (active_max_mv - active_min_mv);
}

static void DrawCellStatic(uint8_t index) {
    uint8_t x = 3 + index * 52;
    uint16_t accent = (index == 0) ? COLOR_C1 : ((index == 1) ? COLOR_C2 : COLOR_C3);

    TFT_FillRoundRectFast(x, 24, 50, 29, COLOR_CARD);
    TFT_DrawRoundRectFast(x, 24, 50, 29, COLOR_BORDER);
    TFT_FillRect(x + 4, 27, 3, 10, accent);

    snprintf(disp_str, sizeof(disp_str), "C%u", index + 1);
    TFT_DrawString(x + 9, 28, disp_str, COLOR_TEXT_MUTED, COLOR_CARD);
    
    TFT_FillRect(x + 22, 28, 33, 8, COLOR_CARD);
    TFT_FillRect(x + 8, 43, 34, 4, COLOR_TRACK);
}

static void initDashboardUI(void) {
    DrawBackground();
    TFT_FillRoundRectFast(3, 3, 154, 17, COLOR_CARD);
    TFT_DrawRoundRectFast(3, 3, 154, 17, COLOR_BORDER);
    TFT_FillGradientH(7, 5, 146, 2, COLOR_ACCENT_A, COLOR_ACCENT_B);
    TFT_DrawString(8, 10, "3S BATTERY MONITOR", COLOR_TEXT_MUTED, COLOR_CARD);
    
    DrawCellStatic(0);
    DrawCellStatic(1);
    DrawCellStatic(2);

    TFT_FillRoundRectFast(3, 55, 154, 48, COLOR_CARD);
    TFT_DrawRoundRectFast(3, 55, 154, 48, COLOR_BORDER);
    DrawFooter("MENU");
    history_primed = 0;
}

static void updateDashboardUI(uint32_t c1, uint32_t c2, uint32_t c3, uint32_t total) {
    flash_state = !flash_state;
    
    static uint32_t prev_c1 = 0xFFFFFFFF, prev_c2 = 0xFFFFFFFF, prev_c3 = 0xFFFFFFFF, prev_total = 0xFFFFFFFF;
    static uint8_t prev_conn = 0xFF, prev_crit = 0xFF, prev_imb = 0xFF, prev_muted = 0xFF, prev_flash = 0xFF;

    uint8_t need_text_redraw = (c1 != prev_c1 || c2 != prev_c2 || c3 != prev_c3 || 
                                total != prev_total || battery_connected != prev_conn || 
                                critical_fault != prev_crit || imbalance_fault != prev_imb || 
                                is_muted != prev_muted || ((critical_fault || imbalance_fault) && (flash_state != prev_flash)));

    if (need_text_redraw) {
        prev_c1 = c1; prev_c2 = c2; prev_c3 = c3; prev_total = total;
        prev_conn = battery_connected; prev_crit = critical_fault; 
        prev_imb = imbalance_fault; prev_muted = is_muted; prev_flash = flash_state;

        TFT_FillRect(8, 10, 146, 8, COLOR_CARD);
        
        if(!battery_connected) {
            TFT_DrawString(8, 10, "DISCONNECTED", COLOR_DISC, COLOR_CARD);
        } else {
            uint32_t mx = c1, mn = c1;
            if(c2 > mx) mx = c2;
            if(c3 > mx) mx = c3;
            if(c2 < mn) mn = c2;
            if(c3 < mn) mn = c3;
            
            const char *s = "NORMAL";
            uint16_t sc = COLOR_C3;
            if(critical_fault) {
                s = "CELL FAULT";
                sc = flash_state ? COLOR_WARN : COLOR_TEXT_MUTED;
            } else if(imbalance_fault) {
                s = "IMBALANCE";
                sc = flash_state ? COLOR_C2 : COLOR_TEXT_MUTED;
            } else if(is_muted) {
                s = "MUTED";
                sc = COLOR_C2;
            }
            
            TFT_DrawString(8, 10, s, sc, COLOR_CARD);
            snprintf(disp_str, sizeof(disp_str), "D %3lu", mx - mn);
            TFT_DrawString(75, 10, disp_str, (mx - mn) > set_delta_v_mv ? COLOR_WARN : COLOR_TEXT_MUTED, COLOR_CARD);
            snprintf(disp_str, sizeof(disp_str), "P %2lu.%02luV", total / 1000UL, (total % 1000UL) / 10UL);
            TFT_DrawString(111, 10, disp_str, COLOR_PACK, COLOR_CARD);
        }
        
        for(uint8_t i = 0; i < 3; i++) {
            uint8_t x = 3 + i * 52;
            uint32_t v = i == 0 ? c1 : i == 1 ? c2 : c3;
            uint8_t w = i == 0 ? warn_c1 : i == 1 ? warn_c2 : warn_c3;
            uint16_t a = i == 0 ? COLOR_C1 : i == 1 ? COLOR_C2 : COLOR_C3;
            uint16_t b = i == 0 ? COLOR_C1_LIGHT : i == 1 ? COLOR_C2_LIGHT : COLOR_C3_LIGHT;
            
            TFT_FillRect(x + 22, 28, 33, 8, COLOR_CARD);
            
            if(!battery_connected) {
                TFT_DrawString(x + 23, 28, "-.--V", COLOR_DISC, COLOR_CARD);
                TFT_FillRect(x + 8, 43, 34, 4, COLOR_TRACK);
            } else {
                snprintf(disp_str, sizeof(disp_str), "%lu.%02luV", v / 1000UL, (v % 1000UL) / 10UL);
                TFT_DrawString(x + 23, 28, disp_str, (w && flash_state) ? COLOR_WARN : COLOR_TEXT, COLOR_CARD);
                int32_t f = ((int32_t)v - 3000) * 34 / 1200;
                if(f < 0) f = 0;
                if(f > 34) f = 34;
                TFT_FillRect(x + 8, 43, 34, 4, COLOR_TRACK);
                if(f) TFT_FillGradientH(x + 8, 43, (uint8_t)f, 4, w ? COLOR_WARN : a, w ? COLOR_WARN_LIGHT : b);
            }
        }
    }
    
    if(!history_primed) {
        for(uint16_t i = 0; i < GRAPH_W; i++) {
            hist_c1[i] = c1;
            hist_c2[i] = c2;
            hist_c3[i] = c3;
        }
        history_primed = 1;
    }
    
    memmove(hist_c1, hist_c1 + 1, (GRAPH_W - 1) * 2);
    memmove(hist_c2, hist_c2 + 1, (GRAPH_W - 1) * 2);
    memmove(hist_c3, hist_c3 + 1, (GRAPH_W - 1) * 2);
    hist_c1[GRAPH_W - 1] = c1;
    hist_c2[GRAPH_W - 1] = c2;
    hist_c3[GRAPH_W - 1] = c3;
    
    uint32_t mn = 5000, mx = 0;
    for(uint16_t i = 0; i < GRAPH_W; i++) {
        uint32_t q[3] = {hist_c1[i], hist_c2[i], hist_c3[i]};
        for(uint8_t j = 0; j < 3; j++) {
            if(q[j] < mn) mn = q[j];
            if(q[j] > mx) mx = q[j];
        }
    }
    
    /* Dynamic scaling: Enforce a minimal 0.5V (500mV) vertical range */
    uint32_t span = (mx > mn) ? (mx - mn) : 0;
    if (span < 500) {
        uint32_t mid = (mx + mn) / 2;
        active_min_mv = (mid >= 250) ? (mid - 250) : 0;
        active_max_mv = active_min_mv + 500;
    } else {
        uint32_t pad = span / 10;
        if (pad < 40) pad = 40;
        active_max_mv = mx + pad;
        active_min_mv = (mn >= pad) ? (mn - pad) : 0;
    }
    if (active_max_mv > 4400) active_max_mv = 4400;
    if (active_min_mv < 2000) active_min_mv = 2000;
    if (active_max_mv <= active_min_mv) active_max_mv = active_min_mv + 500;
    
    /* Build entire graph offscreen in RAM: zero flicker update */
    for(uint8_t y = 0; y < GRAPH_H; y++) {
        uint16_t bg = ColorLerp565(COLOR_GRAPH_TOP, COLOR_GRAPH_BOTTOM, y * 255U / (GRAPH_H - 1));
        for(uint16_t x = 0; x < GRAPH_W; x++) {
            graph_buf[y * GRAPH_W + x] = bg;
        }
    }
    
    for(uint16_t x = 0; x < GRAPH_W; x++) {
        graph_buf[(GRAPH_H / 2) * GRAPH_W + x] = COLOR_GRID;
    }
    
    grid_offset = (grid_offset + 1) % 38;
    for(int16_t x = GRAPH_W - 1 - grid_offset; x >= 0; x -= 38) {
        for(uint8_t y = 0; y < GRAPH_H; y++) {
            graph_buf[y * GRAPH_W + x] = COLOR_GRID;
        }
    }
    
    for(uint16_t x = 1; x < GRAPH_W; x++) {
        DrawVLineBuf(x, GraphY(hist_c1[x - 1]), GraphY(hist_c1[x]), COLOR_C1);
        DrawVLineBuf(x, GraphY(hist_c2[x - 1]), GraphY(hist_c2[x]), COLOR_C2);
        DrawVLineBuf(x, GraphY(hist_c3[x - 1]), GraphY(hist_c3[x]), COLOR_C3);
    }
    
    /* Overlay Top & Bottom Dynamic Voltage Range inside buffer */
    snprintf(disp_str, sizeof(disp_str), "%lu.%02luV", active_max_mv / 1000UL, (active_max_mv % 1000UL) / 10UL);
    DrawStringToBuf(3, 2, disp_str, COLOR_TEXT_DIM);

    snprintf(disp_str, sizeof(disp_str), "%lu.%02luV", active_min_mv / 1000UL, (active_min_mv % 1000UL) / 10UL);
    DrawStringToBuf(3, GRAPH_H - 9, disp_str, COLOR_TEXT_DIM);
    
    TFT_SetWindow(GRAPH_X_START, GRAPH_Y_TOP, GRAPH_X_START + GRAPH_W - 1, GRAPH_Y_TOP + GRAPH_H - 1);
    TFT_PushBuffer(graph_buf, GRAPH_W * GRAPH_H);
}

static void updateSettingsUI(void) {
    static const uint8_t X[5] = {4, 82, 4, 82, 4};
    static const uint8_t Y[5] = {27, 27, 55, 55, 83};
    static const uint8_t W[5] = {74, 74, 74, 74, 152};
    const char *L[5] = {"LOW", "HIGH", "DELTA", "BUZZ", "SAVE + EXIT"};
    
    for(uint8_t i = 0; i < 5; i++) {
        uint8_t s = menu_cursor == i;
        uint16_t bg = s ? COLOR_SELECTED : COLOR_CARD;
        TFT_FillRoundRectFast(X[i], Y[i], W[i], 23, bg);
        TFT_DrawRoundRectFast(X[i], Y[i], W[i], 23, s ? COLOR_ACCENT_B : COLOR_BORDER);
        if(s) TFT_FillGradientH(X[i] + 3, Y[i] + 2, W[i] - 6, 1, COLOR_ACCENT_A, COLOR_ACCENT_B);
        TFT_DrawString(X[i] + 5, Y[i] + 5, L[i], s ? COLOR_TEXT : COLOR_TEXT_MUTED, bg);
        
        if(i == 0) snprintf(disp_str, sizeof(disp_str), "%lu.%02luV", set_low_v_mv / 1000UL, (set_low_v_mv % 1000UL) / 10UL);
        else if(i == 1) snprintf(disp_str, sizeof(disp_str), "%lu.%02luV", set_high_v_mv / 1000UL, (set_high_v_mv % 1000UL) / 10UL);
        else if(i == 2) snprintf(disp_str, sizeof(disp_str), "%luMV", set_delta_v_mv);
        else if(i == 3) snprintf(disp_str, sizeof(disp_str), set_buzzer_en ? "ON" : "OFF");
        else snprintf(disp_str, sizeof(disp_str), "SELECT");
        
        TFT_DrawString(i == 4 ? 93 : X[i] + 5, Y[i] + 14, disp_str, (s && menu_editing) ? COLOR_C3 : COLOR_TEXT_DIM, bg);
        if(s) TFT_DrawString(X[i] + W[i] - 11, Y[i] + 5, menu_editing ? "*" : ">", COLOR_ACCENT_A, bg);
    }
}

static void initSettingsUI(void) {
    DrawBackground();
    TFT_FillRoundRectFast(3, 3, 154, 17, COLOR_CARD);
    TFT_DrawRoundRectFast(3, 3, 154, 17, COLOR_BORDER);
    TFT_FillGradientH(7, 5, 146, 2, COLOR_ACCENT_A, COLOR_ACCENT_B);
    TFT_DrawString(8, 10, "CONFIGURATION", COLOR_TEXT, COLOR_CARD);
    DrawFooter("EDIT");
    updateSettingsUI();
}

static void processButtons(void) {
    uint32_t n = HAL_GetTick();
    
    uint8_t raw_l = BTN_LEFT_READ();
    uint8_t raw_m = BTN_MID_READ();
    uint8_t raw_r = BTN_RIGHT_READ();

    static uint8_t stable_l = 0, stable_m = 0, stable_r = 0;
    static uint8_t last_l = 0, last_r = 0;
    static uint32_t last_change_l = 0, last_change_m = 0, last_change_r = 0;

    /* 20ms debounce filter */
    if (raw_l != stable_l) {
        if (n - last_change_l >= BTN_DEBOUNCE_MS) {
            stable_l = raw_l;
        }
    } else {
        last_change_l = n;
    }

    if (raw_m != stable_m) {
        if (n - last_change_m >= BTN_DEBOUNCE_MS) {
            stable_m = raw_m;
        }
    } else {
        last_change_m = n;
    }

    if (raw_r != stable_r) {
        if (n - last_change_r >= BTN_DEBOUNCE_MS) {
            stable_r = raw_r;
        }
    } else {
        last_change_r = n;
    }

    /* Edge detection (Rising edge) */
    uint8_t edge_l = (stable_l && !last_l);
    uint8_t edge_r = (stable_r && !last_r);

    last_l = stable_l;
    last_r = stable_r;

    /* Middle button handling (short press on release / long press) */
    if (stable_m) {
        if (!mid_press_start) {
            mid_press_start = n;
            mid_long_triggered = 0;
        } else if (!mid_long_triggered && (n - mid_press_start >= 500)) {
            mid_long_triggered = 1;
            TriggerButtonBeep();
            if (current_ui == UI_STATE_SETTINGS) {
                SaveConfigToFlash();
                current_ui = UI_STATE_DASHBOARD;
                initDashboardUI();
            } else if (critical_fault || imbalance_fault) {
                is_muted = !is_muted;
            }
        }
        return;
    } else if (mid_press_start) {
        if (!mid_long_triggered && (n - mid_press_start < 500)) {
            TriggerButtonBeep();
            if (current_ui == UI_STATE_DASHBOARD) {
                current_ui = UI_STATE_SETTINGS;
                menu_cursor = 0;
                menu_editing = 0;
                initSettingsUI();
            } else if (menu_cursor == 4) {
                SaveConfigToFlash();
                current_ui = UI_STATE_DASHBOARD;
                initDashboardUI();
            } else {
                menu_editing = !menu_editing;
                updateSettingsUI();
            }
        }
        mid_press_start = 0;
        mid_long_triggered = 0;
        return;
    }

    if (current_ui != UI_STATE_SETTINGS) return;

    /* Single-step edge-triggered navigation and adjustments */
    if (edge_l || edge_r) {
        TriggerButtonBeep();
        if (!menu_editing) {
            if (edge_l) menu_cursor = menu_cursor ? menu_cursor - 1 : 4;
            else if (edge_r) menu_cursor = menu_cursor < 4 ? menu_cursor + 1 : 0;
        } else if (menu_cursor == 0) {
            if (edge_r && set_low_v_mv < 3600) set_low_v_mv += 50;
            if (edge_l && set_low_v_mv > 2800) set_low_v_mv -= 50;
        } else if (menu_cursor == 1) {
            if (edge_r && set_high_v_mv < 4350) set_high_v_mv += 20;
            if (edge_l && set_high_v_mv > 4100) set_high_v_mv -= 20;
        } else if (menu_cursor == 2) {
            if (edge_r && set_delta_v_mv < 200) set_delta_v_mv += 10;
            if (edge_l && set_delta_v_mv > 20) set_delta_v_mv -= 10;
        } else if (menu_cursor == 3) {
            set_buzzer_en = !set_buzzer_en;
        }
        updateSettingsUI();
    }
}

static void processAlerts(uint32_t c1, uint32_t c2, uint32_t c3) {
    if (btn_beep_active) return;

    if(c1 < 500 && c2 < 500 && c3 < 500) {
        battery_connected = critical_fault = imbalance_fault = 0;
        BUZZER_OFF();
        imbalance_beep_phase = 0;
        return;
    }
    battery_connected = 1;
    warn_c1 = c1 < set_low_v_mv || c1 > set_high_v_mv;
    warn_c2 = c2 < set_low_v_mv || c2 > set_high_v_mv;
    warn_c3 = c3 < set_low_v_mv || c3 > set_high_v_mv;
    critical_fault = warn_c1 || warn_c2 || warn_c3;
    
    uint32_t mx = c1, mn = c1;
    if(c2 > mx) mx = c2;
    if(c3 > mx) mx = c3;
    if(c2 < mn) mn = c2;
    if(c3 < mn) mn = c3;
    
    imbalance_fault = (mx - mn) > set_delta_v_mv && !critical_fault;
    if(!critical_fault && !imbalance_fault) is_muted = 0;
    
    uint32_t n = HAL_GetTick();
    if(!set_buzzer_en || is_muted) {
        BUZZER_OFF();
        return;
    }
    
    if(critical_fault) {
        if(n - last_buzzer_toggle >= 120) {
            last_buzzer_toggle = n;
            buzzer_state = !buzzer_state;
            if(buzzer_state) BUZZER_ON();
            else BUZZER_OFF();
        }
    } else if(imbalance_fault) {
        if(!imbalance_beep_phase && n - last_delta_beep_cycle >= 10000) {
            last_delta_beep_cycle = n;
            imbalance_beep_phase = 1;
            imbalance_phase_tick = n;
            BUZZER_ON();
        } else if(imbalance_beep_phase == 1 && n - imbalance_phase_tick >= 70) {
            imbalance_phase_tick = n;
            imbalance_beep_phase = 2;
            BUZZER_OFF();
        } else if(imbalance_beep_phase == 2 && n - imbalance_phase_tick >= 80) {
            imbalance_phase_tick = n;
            imbalance_beep_phase = 3;
            BUZZER_ON();
        } else if(imbalance_beep_phase == 3 && n - imbalance_phase_tick >= 70) {
            imbalance_beep_phase = 0;
            BUZZER_OFF();
        }
    } else {
        BUZZER_OFF();
    }
}

static void TFT_Init(void) {
    TFT_BL_HIGH();
    TFT_RST_HIGH();
    HAL_Delay(20);
    TFT_RST_LOW();
    HAL_Delay(50);
    TFT_RST_HIGH();
    HAL_Delay(150);
    
    TFT_Send_Cmd(0x01);
    HAL_Delay(120);
    
    TFT_Send_Cmd(0x11);
    HAL_Delay(150);
    
    TFT_Send_Cmd(0xB1);
    TFT_Send_Data(1);
    TFT_Send_Data(0x2C);
    TFT_Send_Data(0x2D);
    
    TFT_Send_Cmd(0xB4);
    TFT_Send_Data(7);
    
    TFT_Send_Cmd(0xC0);
    TFT_Send_Data(0xA2);
    TFT_Send_Data(2);
    TFT_Send_Data(0x84);
    
    TFT_Send_Cmd(0xC1);
    TFT_Send_Data(0xC5);
    
    TFT_Send_Cmd(0xC5);
    TFT_Send_Data(0x0E);
    
    TFT_Send_Cmd(0x3A);
    TFT_Send_Data(5);
    
    TFT_Send_Cmd(0x36);
    TFT_Send_Data(0xA0); /* 180-degree rotation */
    
    TFT_Send_Cmd(0x29);
    HAL_Delay(50);
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_USB_DEVICE_Init();
    
    /* Load saved low/high/delta voltage & buzzer state from Flash */
    LoadConfigFromFlash();
    
    TFT_Init();
    initDashboardUI();
    HAL_Delay(300);
    
    if(hadc1.DMA_Handle) {
        ((DMA_Stream_TypeDef*)hadc1.DMA_Handle->Instance)->CR |= DMA_SxCR_CIRC;
    }
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, NUM_CELLS * OVERSAMPLES);
    
    while(1) {
        ServiceButtonBeep();
        processButtons();
        
        if(HAL_GetTick() - last_graph_tick >= GRAPH_UPDATE_MS) {
            last_graph_tick = HAL_GetTick();
            uint32_t a[3] = {0};
            for(uint16_t i = 0; i < NUM_CELLS * OVERSAMPLES; i += 3) {
                a[0] += adc_buffer[i];
                a[1] += adc_buffer[i + 1];
                a[2] += adc_buffer[i + 2];
            }
            uint32_t r1 = (a[0] / OVERSAMPLES) * 100000UL / 69690UL;
            uint32_t r2 = (a[1] / OVERSAMPLES) * 100000UL / 69928UL;
            uint32_t r3 = (a[2] / OVERSAMPLES) * 100000UL / 68643UL;
            
            r1 = r1 > VOLTAGE_OFFSET_MV ? r1 - VOLTAGE_OFFSET_MV : 0;
            r2 = r2 > VOLTAGE_OFFSET_MV ? r2 - VOLTAGE_OFFSET_MV : 0;
            r3 = r3 > VOLTAGE_OFFSET_MV ? r3 - VOLTAGE_OFFSET_MV : 0;
            
            if(!smooth_c1_mv) {
                smooth_c1_mv = r1;
                smooth_c2_mv = r2;
                smooth_c3_mv = r3;
            } else {
                smooth_c1_mv = (r1 * SMOOTH_FACTOR + smooth_c1_mv * (100 - SMOOTH_FACTOR)) / 100;
                smooth_c2_mv = (r2 * SMOOTH_FACTOR + smooth_c2_mv * (100 - SMOOTH_FACTOR)) / 100;
                smooth_c3_mv = (r3 * SMOOTH_FACTOR + smooth_c3_mv * (100 - SMOOTH_FACTOR)) / 100;
            }
            
            uint32_t total = smooth_c1_mv + smooth_c2_mv + smooth_c3_mv;
            processAlerts(smooth_c1_mv, smooth_c2_mv, smooth_c3_mv);
            
            if(current_ui == UI_STATE_DASHBOARD) {
                updateDashboardUI(smooth_c1_mv, smooth_c2_mv, smooth_c3_mv, total);
            }
            
            int len = snprintf(usb_msg, sizeof(usb_msg), "C1:%lu.%03luV|C2:%lu.%03luV|C3:%lu.%03luV|Pack:%lu.%02luV|Conn:%u\r\n", 
                               smooth_c1_mv / 1000UL, smooth_c1_mv % 1000UL, 
                               smooth_c2_mv / 1000UL, smooth_c2_mv % 1000UL, 
                               smooth_c3_mv / 1000UL, smooth_c3_mv % 1000UL, 
                               total / 1000UL, (total % 1000UL) / 10UL, battery_connected);
            CDC_Transmit_FS((uint8_t*)usb_msg, (uint16_t)len);
        }
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef o = {0};
    RCC_ClkInitTypeDef c = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    o.HSEState = RCC_HSE_ON;
    o.PLL.PLLState = RCC_PLL_ON;
    o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    o.PLL.PLLM = 25;
    o.PLL.PLLN = 192;
    o.PLL.PLLP = RCC_PLLP_DIV2;
    o.PLL.PLLQ = 4;
    if(HAL_RCC_OscConfig(&o) != HAL_OK) Error_Handler();
    
    c.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV2;
    c.APB2CLKDivider = RCC_HCLK_DIV1;
    if(HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void) {
    ADC_ChannelConfTypeDef s = {0};
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV8;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = ENABLE;
    hadc1.Init.ContinuousConvMode = ENABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 3;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    if(HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
    
    s.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    s.Channel = ADC_CHANNEL_0;
    s.Rank = 1;
    if(HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();
    
    s.Channel = ADC_CHANNEL_1;
    s.Rank = 2;
    if(HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();
    
    s.Channel = ADC_CHANNEL_2;
    s.Rank = 3;
    if(HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();
}

static void MX_DMA_Init(void) {
    __HAL_RCC_DMA2_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}

static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    /* ADC Pins: PA0, PA1, PA2 */
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);
    
    /* Initial state for active-low lines and outputs */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_7, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_9 | GPIO_PIN_12, GPIO_PIN_RESET);
    
    /* Display outputs: SCLK(PB3), MOSI(PB5), RST(PB4), DC(PB6), CS(PB7), BL(PB9) */
    g.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    
    /* Buzzer output */
    g.Pin = GPIO_PIN_12;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    
    /* Mechanical buttons: PB13, PB14, PB15 with internal Pull-Up */
    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &g);
}

void Error_Handler(void) {
    __disable_irq();
    while(1) {}
}

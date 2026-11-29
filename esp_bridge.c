#include "esp_bridge.h"
#include "driver/uart.h"
#include "driver/st7565.h"
#include "driver/keyboard.h"
#include "driver/bk4819.h"
#include "driver/backlight.h"
#include "driver/gpio.h"
#include "driver/system.h"
#include "bsp/dp32g030/gpio.h"
#include "bsp/dp32g030/dma.h"
#include "misc.h"
#include "radio.h"
#include "audio.h"
#include "helper/battery.h"
#include <string.h>

// Протокол с CRC16: [0xAA] [0x55] [0xCC] [CMD] [LEN_L] [LEN_H] [PAYLOAD...] [CRC16_L] [CRC16_H]
#define SYNC1 0xAA
#define SYNC2 0x55
#define SYNC3 0xCC

enum {
    CMD_PING          = 0x01,
    CMD_SCREEN_FULL   = 0x02, // 1024 байта буфера экрана
    CMD_SCREEN_LINE   = 0x03, // 1 байт строка (0..7) + 128 байт данных
    CMD_SET_FREQ      = 0x04, // uint32_t частота в 10 Гц
    CMD_WRITE_REG     = 0x05, // uint8_t reg + uint16_t val (прямой доступ к BK4819)
    CMD_READ_REG      = 0x06, // uint8_t reg -> ответ 3 байта (reg, val_L, val_H)
    CMD_SET_GPIO      = 0x07, // bit0: Backlight, bit1: Flashlight, bit2: AudioAmp
    CMD_SET_PTT       = 0x08, // 2 байта: [0x01/0x00, 0x5A (ключ безопасности)]
    CMD_GET_TELEMETRY = 0x09, // Ответ: RSSI(2B), Noise(1B), Glitch(1B), Key(1B), PTT(1B), VBat(2B)
    CMD_BEEP          = 0x0A, // uint16_t freqHz + uint16_t durationMs
    EVT_KEY_CHANGE    = 0x81  // Событие нажатия/отпускания кнопки или PTT
};

static uint8_t rx_buf;
static uint16_t rx_pos = 0;
static uint8_t rx_state = 0;
static uint16_t rx_len = 0;
static uint8_t rx_cmd = 0;
static uint16_t rx_crc = 0;
static uint16_t calc_crc = 0;

static bool esp_connected = false;
static uint32_t idle_ticks = 0;

// Компактный встроенный шрифт (5 столбцов на символ) для автономного экрана Quare
static const uint8_t font_glyphs = {
    {0x3E, 0x41, 0x49, 0x51, 0x3E}, // 0: Q
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 1: u
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 2: a
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // 3: r
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 4: e
    {0x00, 0x60, 0x60, 0x00, 0x00}, // 5: .
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 6: I
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 7: N
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 8: A
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 9: C
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 10: T
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 11: V
    {0x7F, 0x49, 0x49, 0x49, 0x41}  // 12: E
};

static void draw_glyph(uint8_t page, uint8_t x, uint8_t glyph_idx, uint8_t scale) {
    for (uint8_t col = 0; col < 5; col++) {
        uint8_t bits = font_glyphs[glyph_idx][col];
        for (uint8_t s = 0; s < scale; s++) {
            uint8_t px = x + col * scale + s;
            if (px >= 128) return;
            if (scale == 1) {
                gFrameBuffer[page][px] = bits;
            } else {
                uint8_t top = 0, bot = 0;
                for (uint8_t b = 0; b < 4; b++) {
                    if (bits & (1 << b)) top |= (0x03 << (b * 2));
                }
                for (uint8_t b = 4; b < 8; b++) {
                    if (bits & (1 << b)) bot |= (0x03 << ((b - 4) * 2));
                }
                if (page < 8) gFrameBuffer[page][px] = top;
                if (page + 1 < 8) gFrameBuffer[page + 1][px] = bot;
            }
        }
    }
}

static void render_boot_screen(uint8_t dots) {
    memset(gFrameBuffer, 0, sizeof(gFrameBuffer));

    // Крупная надпись "Quare" по центру (страницы 3 и 4, масштаб 2)
    const uint8_t word_quare = {0, 1, 2, 3, 4};
    uint8_t start_x = 20;
    for (uint8_t i = 0; i < 5; i++) {
        draw_glyph(3, start_x + i * 12, word_quare[i], 2);
    }
    // Анимация точек: . .. ...
    for (uint8_t d = 0; d < dots; d++) {
        draw_glyph(3, start_x + 62 + d * 8, 5, 2);
    }

    // Надпись "INACTIVE" в правом нижнем углу (страница 7, масштаб 1)
    const uint8_t word_inactive = {6, 7, 8, 9, 10, 6, 11, 12};
    uint8_t inact_x = 128 - (8 * 6) - 2; // 78
    for (uint8_t i = 0; i < 8; i++) {
        draw_glyph(7, inact_x + i * 6, word_inactive[i], 1);
    }

    ST7565_BlitFullScreen();
}

static uint16_t crc16_update(uint16_t crc, uint8_t data) {
    crc ^= (uint16_t)data << 8;
    for (uint8_t i = 0; i < 8; i++) {
        if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
        else crc <<= 1;
    }
    return crc;
}

static void send_packet(uint8_t cmd, const uint8_t *data, uint16_t len) {
    uint8_t hdr = {SYNC1, SYNC2, SYNC3, cmd, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 3; i < 6; i++) crc = crc16_update(crc, hdr[i]);
    for (uint16_t i = 0; i < len; i++) crc = crc16_update(crc, data[i]);
    uint8_t tail = {(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)};

    UART_Send(hdr, 6);
    if (len > 0) UART_Send(data, len);
    UART_Send(tail, 2);
}

static void handle_command(uint8_t cmd, const uint8_t *payload, uint16_t len) {
    // Любой валидный пакет от ESP32 активирует сопряжение и убирает заставку Quare / INACTIVE
    if (!esp_connected) {
        esp_connected = true;
        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
        ST7565_BlitFullScreen();
    }
    idle_ticks = 0;

    switch (cmd) {
        case CMD_PING: {
            uint8_t pong = {0x42, 0x01};
            send_packet(CMD_PING, pong, 2);
            break;
        }
        case CMD_SCREEN_FULL: {
            if (len == 1024) {
                memcpy(gFrameBuffer, payload, 1024);
                ST7565_BlitFullScreen();
            }
            break;
        }
        case CMD_SCREEN_LINE: {
            if (len == 129 && payload < 8) {
                memcpy(gFrameBuffer[payload], payload + 1, 128);
                ST7565_BlitLine(payload);
            }
            break;
        }
        case CMD_SET_FREQ: {
            if (len == 4) {
                uint32_t freq = (uint32_t)payload | ((uint32_t)payload << 8) |
                                ((uint32_t)payload << 16) | ((uint32_t)payload << 24);
                BK4819_SetFrequency(freq);
                BK4819_PickRXFilterPathBasedOnFrequency(freq);
            }
            break;
        }
        case CMD_WRITE_REG: {
            if (len == 3) {
                uint16_t val = (uint16_t)payload | ((uint16_t)payload << 8);
                BK4819_WriteRegister(payload, val);
            }
            break;
        }
        case CMD_READ_REG: {
            if (len == 1) {
                uint16_t val = BK4819_ReadRegister(payload);
                uint8_t resp = {payload, (uint8_t)(val & 0xFF), (uint8_t)(val >> 8)};
                send_packet(CMD_READ_REG, resp, 3);
            }
            break;
        }
        case CMD_SET_GPIO: {
            if (len == 1) {
                uint8_t flags = payload;
                if (flags & 0x01) BACKLIGHT_TurnOn(); else BACKLIGHT_TurnOff();
                if (flags & 0x02) GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
                else              GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
                if (flags & 0x04) AUDIO_AudioPathOn(); else AUDIO_AudioPathOff();
            }
            break;
        }
        case CMD_SET_PTT: {
            if (len == 2 && payload == 0x5A) {
                if (payload == 1) {
                    AUDIO_AudioPathOff();
                    BK4819_TurnsOffTones_TurnsOnRX();
                    BK4819_PrepareTransmit();
                    SYSTEM_DelayMs(10);
                    BK4819_TxOn_Beep();
                } else {
                    BK4819_TurnsOffTones_TurnsOnRX();
                    BK4819_SetupPowerAmplifier(0, 0);
                }
            }
            break;
        }
        case CMD_GET_TELEMETRY: {
            uint16_t rssi = BK4819_GetRSSI();
            uint8_t noise = BK4819_GetExNoiceIndicator();
            uint8_t glitch = BK4819_GetGlitchIndicator();
            uint8_t key = (uint8_t)KEYBOARD_Poll();
            uint8_t ptt = !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT) ? 1 : 0;
            uint16_t vbat = gBatteryVoltageAverage;
            uint8_t resp = {
                (uint8_t)(rssi & 0xFF), (uint8_t)(rssi >> 8),
                noise, glitch, key, ptt,
                (uint8_t)(vbat & 0xFF), (uint8_t)(vbat >> 8)
            };
            send_packet(CMD_GET_TELEMETRY, resp, 8);
            break;
        }
        case CMD_BEEP: {
            if (len == 4) {
                uint16_t freq = (uint16_t)payload | ((uint16_t)payload << 8);
                uint16_t dur  = (uint16_t)payload | ((uint16_t)payload << 8);
                AUDIO_PlayBeep(freq);
                SYSTEM_DelayMs(dur);
                BK4819_TurnsOffTones_TurnsOnRX();
            }
            break;
        }
    }
}

void ESP_Bridge_Run(void) {
    KEY_Code_t last_key = KEY_INVALID;
    bool last_ptt = false;
    uint16_t read_idx = 0;
    uint8_t dot_step = 1;
    uint32_t anim_timer = 0;

    // Безопасный старт: приемник включен, передатчик выключен, подсветка включена
    BK4819_TurnsOffTones_TurnsOnRX();
    BK4819_SetupPowerAmplifier(0, 0);
    BACKLIGHT_TurnOn();

    // Показываем заставку Quare . и статус INACTIVE
    render_boot_screen(dot_step);

    while (1) {
        uint16_t write_idx = DMA_CH0->ST & 0xFFFU;
        while (read_idx != write_idx) {
            uint8_t b = UART_DMA_Buffer[read_idx];
            read_idx = (read_idx + 1) % sizeof(UART_DMA_Buffer);

            switch (rx_state) {
                case 0: if (b == SYNC1) rx_state = 1; break;
                case 1: rx_state = (b == SYNC2) ? 2 : (b == SYNC1 ? 1 : 0); break;
                case 2: rx_state = (b == SYNC3) ? 3 : 0; break;
                case 3:
                    rx_cmd = b;
                    calc_crc = crc16_update(0xFFFF, b);
                    rx_state = 4;
                    break;
                case 4:
                    rx_len = b;
                    calc_crc = crc16_update(calc_crc, b);
                    rx_state = 5;
                    break;
                case 5:
                    rx_len |= ((uint16_t)b << 8);
                    calc_crc = crc16_update(calc_crc, b);
rx_pos = 0;
if (rx_len > 1030) rx_state = 0;
else rx_state = (rx_len == 0) ? 7 : 6;
break;
case 6:
rx_buf[rx_pos++] = b;
calc_crc = crc16_update(calc_crc, b);
if (rx_pos >= rx_len) rx_state = 7;
break;
case 7:
rx_crc = b;
rx_state = 8;
break;
case 8:
rx_crc |= ((uint16_t)b << 8);
if (rx_crc == calc_crc) {
handle_command(rx_cmd, rx_buf, rx_len);
}
rx_state = 0;
break;
}
}
// Если ESP32 подключена — транслируем нажатия кнопок и PTT
if (esp_connected) {
KEY_Code_t key = KEYBOARD_Poll();
bool ptt = !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
if (key != last_key || ptt != last_ptt) {
last_key = key;
last_ptt = ptt;
uint8_t evt = {(uint8_t)key, ptt ? 1 : 0};
send_packet(EVT_KEY_CHANGE, evt, 2);
}
// Таймаут потери связи с ESP32 (~3.5 секунды без пакетов -> возврат на экран INACTIVE)
if (++idle_ticks > 600000) {
esp_connected = false;
BK4819_TurnsOffTones_TurnsOnRX();
BK4819_SetupPowerAmplifier(0, 0);
dot_step = 1;
render_boot_screen(dot_step);
}
} else {
// Анимация точек Quare . .. ... пока ждем ESP32
if (++anim_timer > 90000) {
anim_timer = 0;
dot_step = (dot_step % 3) + 1;
render_boot_screen(dot_step);
}
}
}
}

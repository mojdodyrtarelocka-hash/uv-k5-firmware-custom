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
#include "bsp/dp32g030/uart.h"
#include "misc.h"
#include "board.h"
#include "settings.h"
#include "helper/battery.h"
#include <string.h>
#define SYNC1 0xAA
#define SYNC2 0x55
#define SYNC3 0xCC
#define KEY_DEBOUNCE_THRESHOLD 80
#define PTT_DEBOUNCE_THRESHOLD 80
enum {
CMD_PING          = 0x01,
CMD_SCREEN_FULL   = 0x02,
CMD_SCREEN_LINE   = 0x03,
CMD_SET_FREQ      = 0x04,
CMD_WRITE_REG     = 0x05,
CMD_READ_REG      = 0x06,
CMD_SET_GPIO      = 0x07,
CMD_SET_PTT       = 0x08,
CMD_GET_TELEMETRY = 0x09,
CMD_BEEP          = 0x0A,
CMD_SET_BAUD      = 0x0B,
CMD_SET_TX_POWER  = 0x0C,
CMD_SET_AUDIO_CFG = 0x0D,
CMD_SET_BACKLIGHT = 0x0E,
CMD_SET_CONTRAST  = 0x0F,
CMD_SWEEP         = 0x10,
CMD_CC_START      = 0x11,
CMD_PLAY_SEQ      = 0x12,
CMD_MIC_STREAM    = 0x13,
CMD_TONE_OUT      = 0x14,
EVT_KEY_CHANGE    = 0x81,
EVT_MIC_AUDIO     = 0x82,
EVT_CC_FOUND      = 0x83
};
static uint8_t * const rx_buf = (uint8_t *)gFrameBuffer;
static uint16_t rx_pos = 0;
static uint8_t rx_state = 0;
static uint8_t rx_cmd = 0;
static uint16_t rx_len = 0;
static uint16_t rx_crc = 0;
static uint16_t calc_crc = 0;
static bool esp_connected = false;
static uint32_t idle_ticks = 0;
static uint32_t rng_state = 0x1337C0DE;
static uint32_t current_freq = 43392000;
static uint8_t tx_pa_bias = 0x60;
static bool is_transmitting = false;
static uint32_t tx_tot_ticks = 0;
static bool mic_stream_en = false;
static uint8_t mic_buf[64];
static uint8_t mic_pos = 0;
static bool cc_active = false;
static uint32_t cc_start_f = 43307500;
static uint32_t cc_step_f = 2500;
static uint8_t cc_steps = 40;
static uint8_t cc_idx = 0;
static uint16_t cc_thresh = 110;
static uint8_t stable_key = KEY_INVALID;
static bool stable_ptt = false;
static uint8_t raw_key_prev = KEY_INVALID;
static bool raw_ptt_prev = false;
static uint32_t key_debounce_ticks = 0;
static uint32_t ptt_debounce_ticks = 0;
static void reset_key_state(void) {
stable_key = KEY_INVALID;
stable_ptt = false;
raw_key_prev = KEY_INVALID;
raw_ptt_prev = false;
key_debounce_ticks = 0;
ptt_debounce_ticks = 0;
}
static uint32_t fast_rand(void) {
rng_state ^= rng_state << 13;
rng_state ^= rng_state >> 17;
rng_state ^= rng_state << 5;
return rng_state;
}
static void bridge_audio_on(void) {
GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
}
static void bridge_audio_off(void) {
GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
}
static void bridge_set_contrast(uint8_t c) {
if (c > 63) c = 63;
ST7565_WriteByte(0x81);
ST7565_WriteByte(c);
}
static void bridge_play_beep(uint16_t freq) {
BK4819_EnterTxMute();
BK4819_SetAF(BK4819_AF_BEEP);
BK4819_WriteRegister(0x71, (uint16_t)(freq * 10.3244f));
BK4819_WriteRegister(0x70, 0x8060);
bridge_audio_on();
}
static void start_tx_hw(void) {
uint16_t reg70 = BK4819_ReadRegister(0x70);
uint16_t reg71 = BK4819_ReadRegister(0x71);
uint16_t reg72 = BK4819_ReadRegister(0x72);
bridge_audio_off();
BK4819_WriteRegister(0x70, 0x0000);
BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, false);
BK4819_SetFrequency(current_freq);
BK4819_PrepareTransmit();
SYSTEM_DelayMs(10);
BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
SYSTEM_DelayMs(5);
BK4819_SetupPowerAmplifier(tx_pa_bias, current_freq);
SYSTEM_DelayMs(10);
BK4819_EnableRfTx();
if (reg70 & 0x8000) {
BK4819_WriteRegister(0x71, reg71);
BK4819_WriteRegister(0x72, reg72);
BK4819_WriteRegister(0x70, reg70);
} else {
BK4819_ExitSubAu();
}
is_transmitting = true;
tx_tot_ticks = 0;
}
static void stop_tx_hw(void) {
BK4819_SetupPowerAmplifier(0, 0);
BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
BK4819_TurnsOffTones_TurnsOnRX();
BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
BK4819_RX_TurnOn();
is_transmitting = false;
tx_tot_ticks = 0;
}
static const uint8_t micro_font[78] = {
0x1F, 0x11, 0x1F, // 0: о
0x14, 0x08, 0x14, // 1: ж
0x1F, 0x04, 0x1F, // 2: и
0x1C, 0x17, 0x1C, // 3: д
0x1F, 0x05, 0x1F, // 4: а
0x1F, 0x04, 0x1F, // 5: н
0x1F, 0x04, 0x1F, // 6: и (u)
0x1F, 0x15, 0x11, // 7: е (e)
0x00, 0x00, 0x00, // 8: пробел
0x1F, 0x10, 0x1F, // 9: u
0x1F, 0x05, 0x1F, // 10: a
0x1F, 0x05, 0x02, // 11: r / г
0x01, 0x1F, 0x01, // 12: t / т
0x1F, 0x15, 0x11, // 13: е
0x1F, 0x04, 0x1F, // 14: н
0x1F, 0x08, 0x14, // 15: к
0x1F, 0x15, 0x0A, // 16: в
0x1F, 0x14, 0x1C, // 17: ы / ь
0x00, 0x10, 0x00, // 18: .
0x0E, 0x15, 0x1E, // 19: Q
0x18, 0x06, 0x01, // 20: /
0x04, 0x1F, 0x04, // 21: s
0x1F, 0x05, 0x02, // 22: r
0x10, 0x10, 0x10, // 23: _
0x15, 0x0A, 0x15, // 24: glitch1
0x0A, 0x15, 0x0A  // 25: glitch2
};
static uint8_t read_byte(const uint8_t *ptr, uint16_t offset) {
uint8_t val = 0;
memcpy(&val, ptr + offset, 1);
return val;
}
static void write_byte(uint8_t *ptr, uint16_t offset, uint8_t val) {
memcpy(ptr + offset, &val, 1);
}
static void draw_status_glitchable(uint8_t x, const uint8_t *str, uint8_t len, int8_t shift_y, uint8_t glitch_mode) {
uint8_t *sl = (uint8_t *)gStatusLine;
uint8_t glitch_start = (fast_rand() % (len > 4 ? len - 3 : 1));
uint8_t glitch_end = glitch_start + (fast_rand() % 5);
for (uint8_t i = 0; i < len; i++) {
uint8_t ch = read_byte(str, i);
if (glitch_mode > 0) {
if (glitch_mode == 2 || (i >= glitch_start && i <= glitch_end)) {
ch = (fast_rand() & 1) ? 24 : 25;
}
}
if (ch > 25) ch = 19;
for (uint8_t col = 0; col < 3; col++) {
uint8_t px = x + i * 4 + col;
if (px < 128) {
uint8_t bits = read_byte(micro_font, ch * 3 + col) << shift_y;
write_byte(sl, px, bits);
}
}
}
}
static void draw_micro_glitchable(uint8_t page, uint8_t x, const uint8_t *str, uint8_t len, int8_t shift_y, uint8_t glitch_mode) {
uint8_t *fb = (uint8_t *)gFrameBuffer;
uint8_t glitch_start = (fast_rand() % (len > 3 ? len - 2 : 1));
uint8_t glitch_end = glitch_start + (fast_rand() % 4);
for (uint8_t i = 0; i < len; i++) {
uint8_t ch = read_byte(str, i);
if (ch != 18 && glitch_mode > 0) {
if (glitch_mode == 2 || (i >= glitch_start && i <= glitch_end)) {
ch = (fast_rand() & 1) ? 24 : 25;
}
}
if (ch > 25) ch = 19;
for (uint8_t col = 0; col < 3; col++) {
uint8_t px = x + i * 4 + col;
if (px < 128) {
uint8_t bits = read_byte(micro_font, ch * 3 + col) << shift_y;
write_byte(fb, page * 128 + px, bits);
}
}
}
}
static void play_typing_intro(void) {
const uint8_t cmd_str[12] = {20, 21, 22, 6, 7, 22, 19, 4, 5, 6, 7, 8};
uint8_t cursor = 23;
memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
ST7565_BlitFullScreen();
for (uint8_t len = 1; len <= 12; len++) {
memset(gStatusLine, 0, sizeof(gStatusLine));
draw_status_glitchable(12, cmd_str, len, 1, 0);
uint8_t cursor_x = 12 + len * 4;
draw_status_glitchable(cursor_x, &cursor, 1, 1, 0);
ST7565_BlitStatusLine();
SYSTEM_DelayMs(45);
}
for (uint8_t blink = 0; blink < 2; blink++) {
memset(gStatusLine, 0, sizeof(gStatusLine));
draw_status_glitchable(12, cmd_str, 12, 1, 0);
ST7565_BlitStatusLine();
SYSTEM_DelayMs(55);
draw_status_glitchable(12 + 12 * 4, &cursor, 1, 1, 0);
ST7565_BlitStatusLine();
SYSTEM_DelayMs(55);
}
}
static void render_boot_screen(uint8_t dots, uint8_t glitch_stage) {
memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
memset(gStatusLine, 0, sizeof(gStatusLine));
const uint8_t txt_wait[13] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
uint8_t top_x = (glitch_stage > 0) ? (1 + (fast_rand() & 0x03)) : 1;
draw_status_glitchable(top_x, txt_wait, 13, 1, glitch_stage);
for (uint8_t d = 0; d < dots; d++) {
uint8_t dot_ch = 18;
draw_status_glitchable(top_x + 52 + d * 3, &dot_ch, 1, 1, 0);
}
const uint8_t txt_inact[9] = {14, 15, 13, 16, 3, 11, 17, 14, 1};
uint8_t bot_x = (glitch_stage > 0) ? (91 - (fast_rand() & 0x03)) : 91;
draw_micro_glitchable(6, bot_x, txt_inact, 9, 3, glitch_stage);
ST7565_BlitStatusLine();
ST7565_BlitFullScreen();
}
static uint16_t crc16_update(uint16_t crc, uint8_t data) {
crc ^= ((uint16_t)data << 8);
for (uint8_t i = 0; i < 8; i++) {
if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
else crc <<= 1;
}
return crc;
}
static void send_packet(uint8_t cmd, const uint8_t *data, uint16_t len) {
uint8_t hdr[6] = {SYNC1, SYNC2, SYNC3, cmd, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
uint16_t crc = 0xFFFF;
for (uint8_t i = 3; i < 6; i++) crc = crc16_update(crc, read_byte(hdr, i));
for (uint16_t i = 0; i < len; i++) crc = crc16_update(crc, read_byte(data, i));
uint8_t tail[2] = {(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)};
UART_Send(hdr, 6);
if (len > 0 && data != NULL) UART_Send(data, len);
UART_Send(tail, 2);
}
static void play_dtmf_char(char c) {
static const uint16_t d_low[4]  = {697, 770, 852, 941};
static const uint16_t d_high[4] = {1209, 1336, 1477, 1633};
uint8_t r = 3, col = 1;
if (c >= '1' && c <= '9') { r = (c - '1') / 3; col = (c - '1') % 3; }
else if (c == '*') { r = 3; col = 0; }
else if (c == '0') { r = 3; col = 1; }
else if (c == '#') { r = 3; col = 2; }
else if (c >= 'A' && c <= 'D') { r = c - 'A'; col = 3; }
BK4819_WriteRegister(0x71, (uint16_t)(d_low[r] * 10.3244f));
BK4819_WriteRegister(0x72, (uint16_t)(d_high[col] * 10.3244f));
BK4819_WriteRegister(0x70, 0x8060);
}
static uint16_t read_bk4819_temp_raw(void) {
return BK4819_ReadRegister(0x67) & 0x0FFF;
}
static void handle_command(uint8_t cmd, const uint8_t *payload, uint16_t len) {
esp_connected = true;
idle_ticks = 0;
if (is_transmitting) tx_tot_ticks = 0;
uint8_t b0 = (len > 0) ? read_byte(payload, 0) : 0;
uint8_t b1 = (len > 1) ? read_byte(payload, 1) : 0;
uint8_t b2 = (len > 2) ? read_byte(payload, 2) : 0;
uint8_t b3 = (len > 3) ? read_byte(payload, 3) : 0;
switch (cmd) {
case CMD_PING: {
reset_key_state();
uint8_t pong[2] = {0x42, 0x05};
send_packet(CMD_PING, pong, 2);
break;
}
case CMD_SCREEN_FULL: {
if (len == 1024) {
memcpy(gStatusLine, payload, 128);
memmove(gFrameBuffer, payload + 128, 896);
ST7565_BlitStatusLine();
ST7565_BlitFullScreen();
}
break;
}
case CMD_SCREEN_LINE: {
if (len == 129 && b0 < 8) {
if (b0 == 0) {
memcpy(gStatusLine, payload + 1, 128);
ST7565_BlitStatusLine();
} else {
uint8_t *fb = (uint8_t *)gFrameBuffer;
memmove(fb + (b0 - 1) * 128, payload + 1, 128);
ST7565_BlitLine(b0 - 1);
}
}
break;
}
case CMD_SET_FREQ: {
if (len == 4) {
current_freq = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
BK4819_SetFrequency(current_freq);
BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
if (!is_transmitting) {
BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
BK4819_RX_TurnOn();
}
}
break;
}
case CMD_WRITE_REG: {
if (len == 3) {
uint16_t val = (uint16_t)b1 | ((uint16_t)b2 << 8);
BK4819_WriteRegister(b0, val);
}
break;
}
case CMD_READ_REG: {
if (len == 1) {
uint16_t val = BK4819_ReadRegister(b0);
uint8_t resp[3] = {b0, (uint8_t)(val & 0xFF), (uint8_t)(val >> 8)};
send_packet(CMD_READ_REG, resp, 3);
}
break;
}
case CMD_SET_GPIO: {
if (len == 1) {
if (b0 & 0x01) BACKLIGHT_TurnOn(); else BACKLIGHT_TurnOff();
if (b0 & 0x02) GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
else GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
if (b0 & 0x04) bridge_audio_on(); else bridge_audio_off();
}
break;
}
case CMD_SET_PTT: {
if (len == 2 && b1 == 0x5A) {
if (b0 == 1) start_tx_hw();
else stop_tx_hw();
}
break;
}
case CMD_GET_TELEMETRY: {
uint16_t rssi = BK4819_GetRSSI();
uint8_t noise = BK4819_GetExNoiseIndicator();
uint8_t glitch = BK4819_GetGlitchIndicator();
uint8_t cur_k = (uint8_t)KEYBOARD_Poll();
uint8_t key = (cur_k != KEY_INVALID) ? cur_k : stable_key;
bool cur_p = GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT) ? true : false;
uint8_t ptt = (cur_p || stable_ptt) ? 1 : 0;
uint16_t vbat = gBatteryVoltageAverage;
uint16_t temp = read_bk4819_temp_raw();
uint8_t resp[10] = {
(uint8_t)(rssi & 0xFF), (uint8_t)(rssi >> 8),
noise, glitch, key, ptt,
(uint8_t)(vbat & 0xFF), (uint8_t)(vbat >> 8),
(uint8_t)(temp & 0xFF), (uint8_t)(temp >> 8)
};
send_packet(CMD_GET_TELEMETRY, resp, 10);
break;
}
case CMD_BEEP: {
if (len == 4) {
uint16_t freq = (uint16_t)b0 | ((uint16_t)b1 << 8);
uint16_t dur = (uint16_t)b2 | ((uint16_t)b3 << 8);
bridge_play_beep(freq);
SYSTEM_DelayMs(dur);
bridge_audio_off();
if (!is_transmitting) BK4819_TurnsOffTones_TurnsOnRX();
}
break;
}
case CMD_SET_BAUD: {
if (len >= 1) {
uint8_t ack[2] = {b0, 0x01};
send_packet(CMD_SET_BAUD, ack, 2);
}
break;
}
case CMD_SET_TX_POWER: {
if (len >= 1) {
tx_pa_bias = (b0 == 0) ? 0x20 : (b0 == 1) ? 0x45 : 0x68;
}
break;
}
case CMD_SET_AUDIO_CFG: {
if (len >= 2) {
uint16_t r7d = BK4819_ReadRegister(0x7D) & 0xFFE0;
BK4819_WriteRegister(0x7D, r7d | (b0 & 0x1F));
if (b1) BK4819_SetAF(BK4819_AF_FM);
else BK4819_SetAF(BK4819_AF_MUTE);
}
break;
}
case CMD_SET_BACKLIGHT: {
if (len >= 1) {
uint8_t lvl = (b0 > 10) ? 10 : b0;
if (lvl == 0) {
BACKLIGHT_TurnOff();
} else {
gEeprom.BACKLIGHT_MAX = lvl;
BACKLIGHT_TurnOn();
BACKLIGHT_SetBrightness(lvl);
}
}
break;
}
case CMD_SET_CONTRAST: {
if (len >= 1) bridge_set_contrast(b0);
break;
}
case CMD_SWEEP: {
if (len >= 9) {
uint32_t f_start = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
uint32_t f_step  = (uint32_t)read_byte(payload, 4) | ((uint32_t)read_byte(payload, 5) << 8)
| ((uint32_t)read_byte(payload, 6) << 16) | ((uint32_t)read_byte(payload, 7) << 24);
uint8_t pts = read_byte(payload, 8);
if (pts > 64) pts = 64;
uint8_t out[64];
for (uint8_t i = 0; i < pts; i++) {
BK4819_SetFrequency(f_start + f_step * i);
SYSTEM_DelayMs(2);
uint16_t r = BK4819_GetRSSI();
out[i] = (r > 40) ? (uint8_t)((r - 40) >> 1) : 0;
}
BK4819_SetFrequency(current_freq);
BK4819_RX_TurnOn();
send_packet(CMD_SWEEP, out, pts);
}
break;
}
case CMD_CC_START: {
if (len >= 1) {
cc_active = (b0 != 0);
if (cc_active && len >= 11) {
cc_start_f = (uint32_t)b1 | ((uint32_t)b2 << 8) | ((uint32_t)b3 << 16) | ((uint32_t)read_byte(payload, 4) << 24);
cc_step_f  = (uint32_t)read_byte(payload, 5) | ((uint32_t)read_byte(payload, 6) << 8)
| ((uint32_t)read_byte(payload, 7) << 16) | ((uint32_t)read_byte(payload, 8) << 24);
cc_steps   = read_byte(payload, 9);
cc_thresh  = read_byte(payload, 10);
if (!cc_steps) cc_steps = 40;
cc_idx = 0;
} else if (!cc_active) {
BK4819_SetFrequency(current_freq);
BK4819_RX_TurnOn();
}
}
break;
}
case CMD_PLAY_SEQ: {
if (len >= 4) {
uint8_t mode = b0;
uint16_t unit_ms = (uint16_t)b1 | ((uint16_t)b2 << 8);
if (unit_ms < 20) unit_ms = 20;
start_tx_hw();
for (uint16_t i = 3; i < len; i++) {
char c = (char)read_byte(payload, i);
if (mode == 0) {
play_dtmf_char(c);
SYSTEM_DelayMs(unit_ms);
BK4819_WriteRegister(0x70, 0);
SYSTEM_DelayMs(unit_ms >> 1);
} else {
if (c == '.') {
BK4819_WriteRegister(0x71, (uint16_t)(750 * 10.3244f));
BK4819_WriteRegister(0x70, 0x8060);
SYSTEM_DelayMs(unit_ms);
} else if (c == '-') {
BK4819_WriteRegister(0x71, (uint16_t)(750 * 10.3244f));
BK4819_WriteRegister(0x70, 0x8060);
SYSTEM_DelayMs(unit_ms * 3);
} else {
SYSTEM_DelayMs(unit_ms * 2);
}
BK4819_WriteRegister(0x70, 0);
SYSTEM_DelayMs(unit_ms);
}
}
stop_tx_hw();
}
break;
}
case CMD_MIC_STREAM: {
if (len >= 1) {
mic_stream_en = (b0 != 0);
mic_pos = 0;
if (mic_stream_en) {
uint16_t r7d = BK4819_ReadRegister(0x7D);
BK4819_WriteRegister(0x7D, r7d | 0x0010);
}
}
break;
}
case CMD_TONE_OUT: {
if (len >= 3) {
uint16_t freq = (uint16_t)b0 | ((uint16_t)b1 << 8);
uint8_t to_air = b2;
if (freq == 0) {
BK4819_WriteRegister(0x70, 0);
if (!to_air) {
bridge_audio_off();
if (!is_transmitting) BK4819_TurnsOffTones_TurnsOnRX();
}
} else if (to_air) {
BK4819_WriteRegister(0x71, (uint16_t)(freq * 10.3244f));
BK4819_WriteRegister(0x70, 0x8060);
} else {
bridge_play_beep(freq);
}
}
break;
}
}
}
void ESP_Bridge_Run(void) {
reset_key_state();
uint16_t read_idx = 0;
uint8_t dot_step = 1;
uint32_t anim_timer = 0;
uint32_t bat_timer = 0;
uint32_t mic_timer = 0;
uint32_t cc_timer = 0;
uint8_t glitch_counter = 0;
uint8_t *uart_buf = (uint8_t *)UART_DMA_Buffer;
BK4819_SetFrequency(current_freq);
BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
stop_tx_hw();
bridge_set_contrast(32);
BACKLIGHT_TurnOn();
play_typing_intro();
render_boot_screen(dot_step, 0);
while (1) {
uint16_t write_idx = DMA_CH0->ST & 0x07FFU;
while (read_idx != write_idx) {
uint8_t b = read_byte(uart_buf, read_idx);
read_idx = (read_idx + 1) & 0x07FFU;
switch (rx_state) {
case 0: if (b == SYNC1) rx_state = 1; break;
case 1: rx_state = (b == SYNC2) ? 2 : ((b == SYNC1) ? 1 : 0); break;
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
if (rx_len > 1024) rx_state = 0;
else rx_state = (rx_len == 0) ? 7 : 6;
break;
case 6:
if (rx_pos < 128) {
write_byte((uint8_t *)gStatusLine, rx_pos, b);
} else {
write_byte(rx_buf, rx_pos - 128, b);
}
rx_pos++;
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
if (rx_cmd == CMD_SCREEN_FULL && rx_len == 1024) {
esp_connected = true;
idle_ticks = 0;
ST7565_BlitStatusLine();
ST7565_BlitFullScreen();
} else {
handle_command(rx_cmd, (const uint8_t *)gStatusLine, rx_len);
}
}
rx_state = 0;
break;
}
}
if (is_transmitting && ++tx_tot_ticks > 3000000) {
stop_tx_hw();
}
if (mic_stream_en && esp_connected && ++mic_timer >= 280) {
mic_timer = 0;
uint16_t amp = BK4819_ReadRegister(0x64);
mic_buf[mic_pos++] = (uint8_t)(amp & 0xFF);
if (mic_pos >= sizeof(mic_buf)) {
send_packet(EVT_MIC_AUDIO, mic_buf, sizeof(mic_buf));
mic_pos = 0;
}
}
if (cc_active && esp_connected && ++cc_timer >= 1200) {
cc_timer = 0;
uint32_t f = cc_start_f + cc_step_f * cc_idx;
BK4819_SetFrequency(f);
uint16_t r = BK4819_GetRSSI();
if (r >= cc_thresh) {
uint8_t found[6] = {
(uint8_t)(f & 0xFF), (uint8_t)(f >> 8),
(uint8_t)(f >> 16), (uint8_t)(f >> 24),
(uint8_t)(r & 0xFF), (uint8_t)(r >> 8)
};
send_packet(EVT_CC_FOUND, found, 6);
}
if (++cc_idx >= cc_steps) cc_idx = 0;
}
if (++bat_timer > 400000) {
bat_timer = 0;
BOARD_ADC_GetBatteryInfo(&gBatteryCurrentVoltage, &gBatteryCurrent);
gBatteryVoltageAverage = gBatteryCurrentVoltage;
}
if (esp_connected) {
uint8_t raw_key = (uint8_t)KEYBOARD_Poll();
bool raw_ptt = GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT) ? true : false;
bool state_changed = false;
if (raw_key != raw_key_prev) {
raw_key_prev = raw_key;
key_debounce_ticks = 0;
} else if (raw_key != stable_key) {
if (++key_debounce_ticks >= KEY_DEBOUNCE_THRESHOLD) {
stable_key = raw_key;
state_changed = true;
}
}
if (raw_ptt != raw_ptt_prev) {
raw_ptt_prev = raw_ptt;
ptt_debounce_ticks = 0;
} else if (raw_ptt != stable_ptt) {
if (++ptt_debounce_ticks >= PTT_DEBOUNCE_THRESHOLD) {
stable_ptt = raw_ptt;
state_changed = true;
}
}
if (state_changed) {
uint8_t evt[2] = {stable_key, stable_ptt ? 1 : 0};
send_packet(EVT_KEY_CHANGE, evt, 2);
}
if (++idle_ticks > 2500000) {
esp_connected = false;
mic_stream_en = false;
cc_active = false;
reset_key_state();
if (is_transmitting) stop_tx_hw();
dot_step = 1;
play_typing_intro();
render_boot_screen(dot_step, 0);
}
} else {
if (++anim_timer > 85000) {
anim_timer = 0;
dot_step = (dot_step % 3) + 1;
glitch_counter++;
uint8_t g_stage = 0;
if (glitch_counter % 5 == 0) g_stage = 1;
else if (glitch_counter % 9 == 0) g_stage = 2;
render_boot_screen(dot_step, g_stage);
if (g_stage > 0) {
SYSTEM_DelayMs(65);
render_boot_screen(dot_step, (g_stage == 2) ? 1 : 0);
SYSTEM_DelayMs(55);
render_boot_screen(dot_step, 0);
}
}
}
}
}

#include "esp_bridge.h"
#include "driver/uart.h"
#include "driver/st7565.h"
#include "driver/keyboard.h"
#include "driver/bk4819.h"
#include "driver/backlight.h"
#include "driver/gpio.h"
#include "driver/system.h"
#include "driver/eeprom.h"
#include "bsp/dp32g030/gpio.h"
#include "bsp/dp32g030/dma.h"
#include "bsp/dp32g030/uart.h"
#include "misc.h"
#include "board.h"
#include "settings.h"
#include "helper/battery.h"
#include <string.h>

#define ARR(T, N, S) T N[S]
#define SYNC1 0xAA
#define SYNC2 0x55
#define SYNC3 0xCC
#define KEY_DEBOUNCE_THRESHOLD 80
#define PTT_DEBOUNCE_THRESHOLD 80
#define POLAR_BUF_SIZE 4096
#define RX_FRAME_TIMEOUT_TICKS 120000U
#define TX_BURST_DEFAULT_TOT_TICKS 3000000U
#define CAL_IDX_760 3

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
    CMD_TX_POLAR      = 0x15,
    CMD_ANT_SCAN      = 0x16,
    CMD_TX_BURST      = 0x17,
    EVT_KEY_CHANGE    = 0x81,
    EVT_MIC_AUDIO     = 0x82,
    EVT_CC_FOUND      = 0x83,
    EVT_ANT_REPORT    = 0x84
};

enum {
    TX_BURST_OK           = 0x00,
    TX_BURST_BUSY_SCAN    = 0x01,
    TX_BURST_INVALID_FREQ = 0x02
};

static ARR(uint8_t, cmd_buf, 1024);
static uint16_t rx_pos = 0;
static uint8_t rx_state = 0;
static uint8_t rx_cmd = 0;
static uint16_t rx_len = 0;
static uint16_t rx_crc = 0;
static uint16_t calc_crc = 0;
static uint32_t rx_last_tick = 0;

static uint32_t crc_err_cnt = 0;
static uint32_t rx_timeout_cnt = 0;

static bool esp_connected = false;
static bool gpio_led_override = false;
static bool rescue_blink_hw = false;
static uint32_t rescue_blink_timer = 0;
static bool rescue_blink_phase = false;
static uint32_t idle_ticks = 0;
static uint32_t current_freq = 43392000;
static uint8_t tx_pa_bias = 0x20;
static bool is_transmitting = false;
static uint32_t tx_tot_ticks = 0;
static uint32_t tx_tot_limit = TX_BURST_DEFAULT_TOT_TICKS;
static bool polar_tx_active = false;
static ARR(uint8_t, polar_buf, POLAR_BUF_SIZE);
static volatile uint16_t polar_head = 0;
static volatile uint16_t polar_tail = 0;
static uint16_t last_swr_x10 = 10;
static uint8_t tx_fault_code = 0;
static bool mic_stream_en = false;
static ARR(uint8_t, mic_buf, 64);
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
static uint16_t bat_cal_760 = 1900;
static uint16_t bat_cal_low = 1500;
static uint16_t vbat_mv_filtered = 0;
static uint16_t ibat_filtered = 0;
static uint8_t backlight_level = 10;
static uint8_t bl_pwm_cnt = 0;

static void reset_key_state(void) {
    stable_key = KEY_INVALID;
    stable_ptt = false;
    raw_key_prev = KEY_INVALID;
    raw_ptt_prev = false;
    key_debounce_ticks = 0;
    ptt_debounce_ticks = 0;
}

static uint16_t crc16_update(uint16_t crc, uint8_t b) {
    crc ^= ((uint16_t)b << 8);
    for (uint8_t i = 0; i < 8; i++) {
        if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
        else crc <<= 1;
    }
    return crc;
}

static uint8_t read_byte(const uint8_t *ptr, uint16_t offset) {
    uint8_t val;
    memcpy(&val, ptr + offset, 1);
    return val;
}

static void write_byte(uint8_t *ptr, uint16_t offset, uint8_t val) {
    memcpy(ptr + offset, &val, 1);
}

static void send_packet(uint8_t cmd, const uint8_t *data, uint16_t len) {
    ARR(uint8_t, hdr, 6) = {
        SYNC1, SYNC2, SYNC3,
        cmd,
        (uint8_t)(len & 0xFF),
        (uint8_t)(len >> 8)
    };
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 3; i < 6; i++) crc = crc16_update(crc, read_byte(hdr, i));
    if (len > 0 && data != NULL) {
        for (uint16_t i = 0; i < len; i++) crc = crc16_update(crc, read_byte(data, i));
    }
    ARR(uint8_t, ftr, 2) = { (uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8) };
    UART_Send(hdr, 6);
    if (len > 0 && data != NULL) UART_Send(data, len);
    UART_Send(ftr, 2);
}

static void set_leds(bool rx_on, bool tx_on) {
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, rx_on);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, tx_on);
}

static uint8_t pa_level_to_bias(uint8_t level) {
    if (level == 0) return 0x20;
    if (level == 1) return 0x3C;
    return 0x58;
}

static bool is_valid_radio_freq(uint32_t f) {
    return (f >= 1800000U && f <= 130000000U);
}

static void load_battery_calibration(void) {
    ARR(uint16_t, cal, 6);
    memset(cal, 0, sizeof(cal));
    EEPROM_ReadBuffer(0x1F40, cal, sizeof(cal));
    uint16_t c_low = cal[0];
    uint16_t c_760 = cal[CAL_IDX_760];
    if (c_760 >= 600 && c_760 <= 2500) {
        bat_cal_760 = c_760;
    } else {
        bat_cal_760 = 1900;
    }
    if (c_low >= 400 && c_low < bat_cal_760) {
        bat_cal_low = c_low;
    } else {
        bat_cal_low = (uint16_t)(((uint32_t)bat_cal_760 * 6000UL) / 7600UL);
    }
}

static uint16_t calc_battery_mv_ijv(uint16_t raw_adc) {
    int32_t c_low = (int32_t)bat_cal_low;
    int32_t c_760 = (int32_t)bat_cal_760;
    if (c_760 <= c_low) c_760 = c_low + 400;
    int32_t mv = 6000 + (((int32_t)raw_adc - c_low) * 1600) / (c_760 - c_low);
    if (mv < 0) mv = 0;
    if (mv > 12000) mv = 12000;
    return (uint16_t)mv;
}

static void sample_battery_filtered(void) {
    uint32_t sum_v = 0;
    uint32_t sum_i = 0;
    for (uint8_t k = 0; k < 8; k++) {
        uint16_t v = 0, i = 0;
        BOARD_ADC_GetBatteryInfo(&v, &i);
        sum_v += v;
        sum_i += i;
    }
    uint16_t avg_raw = (uint16_t)(sum_v >> 3);
    uint16_t avg_i = (uint16_t)(sum_i >> 3);
    uint16_t mv = calc_battery_mv_ijv(avg_raw);
    if (vbat_mv_filtered == 0) {
        vbat_mv_filtered = mv;
        ibat_filtered = avg_i;
    } else {
        vbat_mv_filtered = (uint16_t)(((uint32_t)vbat_mv_filtered * 3UL + mv) >> 2);
        ibat_filtered = (uint16_t)(((uint32_t)ibat_filtered * 3UL + avg_i) >> 2);
    }
    gBatteryCurrentVoltage = avg_raw;
    gBatteryCurrent = ibat_filtered;
    gBatteryVoltageAverage = avg_raw;
}

static void on_esp_link_up(void) {
    if (!esp_connected) {
        esp_connected = true;
        gpio_led_override = false;
        rescue_blink_hw = false;
        BACKLIGHT_TurnOn();
        set_leds(true, true);
        SYSTEM_DelayMs(150);
        set_leds(false, false);
    }
    idle_ticks = 0;
}

static void clear_display_idle(void) {
    BACKLIGHT_TurnOff();
    memset(gStatusLine, 0, sizeof(gStatusLine));
    memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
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

static uint16_t measure_antenna_swr(uint32_t freq) {
    uint16_t v_idle = 0, i_idle = 0, v_load = 0, i_load = 0;
    BOARD_ADC_GetBatteryInfo(&v_idle, &i_idle);
    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, false);
    BK4819_SetFrequency(freq);
    BK4819_PrepareTransmit();
    BK4819_PickRXFilterPathBasedOnFrequency(freq);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
    BK4819_ExitSubAu();
    BK4819_SetupPowerAmplifier(0x1C, freq);
    BK4819_WriteRegister(0x30, 0xC1FE);
    SYSTEM_DelayMs(4);
    BOARD_ADC_GetBatteryInfo(&v_load, &i_load);
    uint16_t rssi_ref = BK4819_GetRSSI();
    BK4819_SetupPowerAmplifier(0, 0);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    int16_t di = (int16_t)i_load - (int16_t)i_idle;
    if (di < 0) di = 0;
    if (di < 12) return 99;
    uint16_t swr = 10 + (rssi_ref > 180 ? (rssi_ref - 180) / 4 : 0);
    if (di < 25) swr += (25 - di);
    if (swr > 99) swr = 99;
    return swr;
}

static bool start_tx_hw(void) {
    tx_fault_code = 0;
    uint16_t reg70 = BK4819_ReadRegister(0x70);
    uint16_t reg71 = BK4819_ReadRegister(0x71);
    uint16_t reg72 = BK4819_ReadRegister(0x72);
    bridge_audio_off();
    BK4819_WriteRegister(0x70, 0x0000);
    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, false);
    BK4819_SetFrequency(current_freq);
    BK4819_PrepareTransmit();
    SYSTEM_DelayMs(5);
    BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
    BK4819_ExitSubAu();
    BK4819_SetupPowerAmplifier(tx_pa_bias, current_freq);
    SYSTEM_DelayMs(5);
    BK4819_WriteRegister(0x30, 0xC1FE);
    BK4819_WriteRegister(0x50, 0x3B20);
    if (reg70 & 0x8000) {
        BK4819_WriteRegister(0x71, reg71);
        BK4819_WriteRegister(0x72, reg72);
        BK4819_WriteRegister(0x70, reg70);
    } else {
        BK4819_ExitSubAu();
    }
    is_transmitting = true;
    tx_tot_ticks = 0;
    set_leds(false, true);
    return true;
}

static void stop_tx_hw(void) {
    polar_tx_active = false;
    polar_head = 0;
    polar_tail = 0;
    BK4819_WriteRegister(0x72, 0x0000);
    BK4819_WriteRegister(0x70, 0x0000);
    BK4819_SetupPowerAmplifier(0, 0);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    BK4819_TurnsOffTones_TurnsOnRX();
    BK4819_SetFrequency(current_freq);
    BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
    BK4819_RX_TurnOn();
    is_transmitting = false;
    tx_tot_ticks = 0;
    tx_tot_limit = TX_BURST_DEFAULT_TOT_TICKS;
    set_leds(false, false);
}

static void handle_command(uint8_t cmd, const uint8_t *payload, uint16_t len) {
    on_esp_link_up();
    uint8_t b0 = (len > 0) ? read_byte(payload, 0) : 0;
    uint8_t b1 = (len > 1) ? read_byte(payload, 1) : 0;
    uint8_t b2 = (len > 2) ? read_byte(payload, 2) : 0;
    uint8_t b3 = (len > 3) ? read_byte(payload, 3) : 0;

    switch (cmd) {
        case CMD_PING: {
            ARR(uint8_t, pong, 4) = { 'Q', 'U', 'A', 'R' };
            send_packet(CMD_PING, pong, 4);
            break;
        }
        case CMD_SCREEN_FULL: {
            if (len == 1024) {
                memcpy((uint8_t *)gStatusLine, payload, 128);
                memcpy((uint8_t *)gFrameBuffer, payload + 128, 896);
                ST7565_BlitStatusLine();
                ST7565_BlitFullScreen();
            }
            break;
        }
        case CMD_SCREEN_LINE: {
            if (len == 129 && b0 < 8) {
                if (b0 == 0) {
                    memcpy((uint8_t *)gStatusLine, payload + 1, 128);
                    ST7565_BlitStatusLine();
                } else {
                    memcpy((uint8_t *)gFrameBuffer + (uint16_t)(b0 - 1) * 128, payload + 1, 128);
                    ST7565_BlitLine(b0 - 1);
                }
            }
            break;
        }
        case CMD_SET_FREQ: {
            if (len >= 4) {
                uint32_t f = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
                if (f > 100000000UL) f /= 10;
                current_freq = f;
                BK4819_SetFrequency(current_freq);
                if (!is_transmitting) {
                    BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
                }
            }
            break;
        }
        case CMD_WRITE_REG: {
            if (len >= 3) {
                uint16_t val = (uint16_t)b1 | ((uint16_t)b2 << 8);
                BK4819_WriteRegister(b0, val);
            }
            break;
        }
        case CMD_READ_REG: {
            if (len >= 1) {
                uint16_t val = BK4819_ReadRegister(b0);
                ARR(uint8_t, resp, 3) = { b0, (uint8_t)(val & 0xFF), (uint8_t)(val >> 8) };
                send_packet(CMD_READ_REG, resp, 3);
            }
            break;
        }
        case CMD_SET_GPIO: {
            if (len >= 1) {
                if (b0 & 0x80) {
                    gpio_led_override = false;
                    rescue_blink_hw = false;
                    set_leds(false, false);
                    GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
                } else if (b0 & 0x04) {
                    gpio_led_override = true;
                    rescue_blink_hw = true;
                    rescue_blink_timer = 0;
                    rescue_blink_phase = true;
                    set_leds(true, false);
                } else {
                    gpio_led_override = true;
                    rescue_blink_hw = false;
                    set_leds((b0 & 0x01) != 0, (b0 & 0x02) != 0);
                }
                if (b0 & 0x08) {
                    GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
                } else {
                    GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
                }
            }
            break;
        }
        case CMD_SET_PTT: {
            if (len >= 2 && b1 == 0x5A) {
                if (b0 == 1) {
                    if (!is_transmitting) start_tx_hw();
                } else {
                    if (is_transmitting) stop_tx_hw();
                }
            }
            break;
        }
        case CMD_TX_BURST: {
            if (len >= 6) {
                uint32_t f = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
                if (f > 100000000UL) f /= 10;
                uint8_t pa_lvl = read_byte(payload, 4);
                uint8_t tx_on = read_byte(payload, 5);
                uint8_t tot_sec = (len >= 7) ? read_byte(payload, 6) : 15;
                uint8_t status = TX_BURST_OK;

                if (tx_on != 0) {
                    if (cc_active) {
                        status = TX_BURST_BUSY_SCAN;
                    } else if (!is_valid_radio_freq(f)) {
                        status = TX_BURST_INVALID_FREQ;
                    } else {
                        current_freq = f;
                        tx_pa_bias = pa_level_to_bias(pa_lvl);
                        tx_tot_limit = (tot_sec == 0) ? TX_BURST_DEFAULT_TOT_TICKS : ((uint32_t)tot_sec * 200000UL);
                        mic_stream_en = false;
                        if (!is_transmitting) {
                            start_tx_hw();
                        } else {
                            BK4819_SetFrequency(current_freq);
                            BK4819_SetupPowerAmplifier(tx_pa_bias, current_freq);
                            tx_tot_ticks = 0;
                        }
                    }
                } else {
                    if (is_transmitting) {
                        stop_tx_hw();
                    }
                }

                ARR(uint8_t, ack, 2) = { status, is_transmitting ? 1U : 0U };
                send_packet(CMD_TX_BURST, ack, 2);
            }
            break;
        }
        case CMD_GET_TELEMETRY: {
            if (!is_transmitting) {
                sample_battery_filtered();
            }
            uint16_t vb = vbat_mv_filtered;
            uint16_t ib = ibat_filtered;
            uint16_t temp = BK4819_ReadRegister(0x69) & 0x0FFF;
            uint16_t rssi = BK4819_GetRSSI();
            uint8_t noise = BK4819_GetExNoiceIndicator();
            uint8_t glitch = BK4819_GetGlitchIndicator();
            ARR(uint8_t, tlm, 14) = {
                (uint8_t)(vb & 0xFF), (uint8_t)(vb >> 8),
                (uint8_t)(temp & 0xFF), (uint8_t)(temp >> 8),
                (uint8_t)(rssi & 0xFF), (uint8_t)(rssi >> 8),
                noise,
                glitch,
                (uint8_t)(ib & 0xFF), (uint8_t)(ib >> 8),
                (uint8_t)(last_swr_x10 & 0xFF), (uint8_t)(last_swr_x10 >> 8),
                tx_fault_code,
                is_transmitting ? 1 : 0
            };
            send_packet(CMD_GET_TELEMETRY, tlm, 14);
            break;
        }
        case CMD_BEEP: {
            if (len >= 4) {
                uint16_t freq = (uint16_t)b0 | ((uint16_t)b1 << 8);
                uint16_t dur  = (uint16_t)b2 | ((uint16_t)b3 << 8);
                bridge_play_beep(freq);
                SYSTEM_DelayMs(dur);
                BK4819_WriteRegister(0x70, 0x0000);
                bridge_audio_off();
            }
            break;
        }
        case CMD_SET_BAUD: {
            if (len >= 4) {
                uint32_t baud = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
                if (baud >= 9600 && baud <= 2000000) {
                    SYSTEM_DelayMs(10);
                    UART1->BAUD = 48000000UL / baud;
                }
            }
            break;
        }
        case CMD_SET_TX_POWER: {
            if (len >= 1) {
                tx_pa_bias = pa_level_to_bias(b0);
                if (is_transmitting && !polar_tx_active) {
                    BK4819_SetupPowerAmplifier(tx_pa_bias, current_freq);
                }
            }
            break;
        }
        case CMD_SET_AUDIO_CFG: {
            if (len >= 2) {
                if (b0) bridge_audio_on();
                else bridge_audio_off();
                if (b1 && !is_transmitting) {
                    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
                    BK4819_RX_TurnOn();
                }
            }
            break;
        }
        case CMD_SET_BACKLIGHT: {
            if (len >= 1) {
                backlight_level = (b0 > 10) ? 10 : b0;
                if (backlight_level == 0) {
                    GPIO_ClearBit(&GPIOB->DATA, GPIOB_PIN_BACKLIGHT);
                } else if (backlight_level >= 10) {
                    GPIO_SetBit(&GPIOB->DATA, GPIOB_PIN_BACKLIGHT);
                }
            }
            break;
        }
        case CMD_SWEEP: {
            if (len >= 9 && !is_transmitting) {
                uint32_t f_start = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
                uint32_t f_step = (uint32_t)read_byte(payload, 4) | ((uint32_t)read_byte(payload, 5) << 8) |
                                ((uint32_t)read_byte(payload, 6) << 16) | ((uint32_t)read_byte(payload, 7) << 24);
                uint8_t cnt = read_byte(payload, 8);
                if (f_start > 100000000UL) { f_start /= 10; f_step /= 10; }
                if (cnt > 64) cnt = 64;
                ARR(uint8_t, rssi_arr, 64);
                for (uint8_t i = 0; i < cnt; i++) {
                    BK4819_SetFrequency(f_start + f_step * i);
                    SYSTEM_DelayMs(1);
                    uint16_t r = BK4819_GetRSSI();
                    write_byte(rssi_arr, i, (r > 255) ? 255 : (uint8_t)r);
                }
                BK4819_SetFrequency(current_freq);
                BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
                BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
                BK4819_RX_TurnOn();
                send_packet(CMD_SWEEP, rssi_arr, cnt);
            }
            break;
        }
        case CMD_CC_START: {
            if (len >= 1) {
                cc_active = (b0 != 0);
                if (cc_active && len >= 11) {
                    cc_start_f = (uint32_t)b1 | ((uint32_t)b2 << 8) | ((uint32_t)b3 << 16) | ((uint32_t)read_byte(payload, 4) << 24);
                    cc_step_f = (uint32_t)read_byte(payload, 5) | ((uint32_t)read_byte(payload, 6) << 8) |
                                ((uint32_t)read_byte(payload, 7) << 16) | ((uint32_t)read_byte(payload, 8) << 24);
                    if (cc_start_f > 100000000UL) { cc_start_f /= 10; cc_step_f /= 10; }
                    cc_steps = read_byte(payload, 9);
                    cc_thresh = read_byte(payload, 10);
                    if (!cc_steps) cc_steps = 40;
                    cc_idx = 0;
                } else if (!cc_active) {
                    BK4819_SetFrequency(current_freq);
                    BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
                    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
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
                if (start_tx_hw()) {
                    for (uint16_t i = 3; i < len; i++) {
                        char c = (char)read_byte(payload, i);
                        if (mode == 0) {
                            BK4819_PlayDTMF(c);
                            SYSTEM_DelayMs(unit_ms);
                            BK4819_WriteRegister(0x70, 0x0000);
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
                            BK4819_WriteRegister(0x70, 0x0000);
                            SYSTEM_DelayMs(unit_ms);
                        }
                    }
                    stop_tx_hw();
                }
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
                    BK4819_WriteRegister(0x70, 0x0000);
                    BK4819_WriteRegister(0x72, 0x0000);
                    if (!to_air && !is_transmitting) {
                        bridge_audio_off();
                    }
                } else if (to_air) {
                    BK4819_WriteRegister(0x71, (uint16_t)(freq * 10.3244f));
                    BK4819_WriteRegister(0x72, 0x3FFF);
                    BK4819_WriteRegister(0x3B, 0x26FF);
                    BK4819_WriteRegister(0x70, 0x807F);
                } else {
                    bridge_play_beep(freq);
                }
            }
            break;
        }
        case CMD_TX_POLAR: {
            for (uint16_t i = 0; i + 1 < len; i += 2) {
                uint16_t next = (polar_head + 2) & (POLAR_BUF_SIZE - 1);
                if (next != polar_tail) {
                    write_byte(polar_buf, polar_head, read_byte(payload, i));
                    write_byte(polar_buf, polar_head + 1, read_byte(payload, i + 1));
                    polar_head = next;
                }
            }
            if (polar_head != polar_tail) {
                if (!is_transmitting && !start_tx_hw()) {
                    polar_head = 0;
                    polar_tail = 0;
                    break;
                }
                if (!polar_tx_active) {
                    BK4819_WriteRegister(0x7D, 0x0000);
                    BK4819_WriteRegister(0x40, 0x1800);
                    polar_tx_active = true;
                }
            }
            break;
        }
        case CMD_ANT_SCAN: {
            if (len >= 9 && !is_transmitting) {
                uint32_t f_start = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
                uint32_t f_step = (uint32_t)read_byte(payload, 4) | ((uint32_t)read_byte(payload, 5) << 8) |
                                ((uint32_t)read_byte(payload, 6) << 16) | ((uint32_t)read_byte(payload, 7) << 24);
                uint8_t cnt = read_byte(payload, 8);
                if (f_start > 100000000UL) { f_start /= 10; f_step /= 10; }
                if (cnt > 64) cnt = 64;
                ARR(uint8_t, swr_arr, 64);
                for (uint8_t i = 0; i < cnt; i++) {
                    write_byte(swr_arr, i, (uint8_t)measure_antenna_swr(f_start + f_step * i));
                }
                BK4819_SetFrequency(current_freq);
                BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
                BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
                BK4819_RX_TurnOn();
                send_packet(EVT_ANT_REPORT, swr_arr, cnt);
            }
            break;
        }
        default:
            break;
    }
}

void ESP_Bridge_Run(void) {
    reset_key_state();
    uint16_t read_idx = 0;
    uint32_t led_blink_timer = 0;
    bool led_red_state = false;
    uint32_t bat_timer = 0;
    uint32_t mic_timer = 0;
    uint32_t cc_timer = 0;
    uint32_t polar_timer = 0;
    uint32_t loop_tick = 0;
    uint8_t *uart_buf = (uint8_t *)UART_DMA_Buffer;

    load_battery_calibration();
    sample_battery_filtered();
    BK4819_SetFrequency(current_freq);
    BK4819_PickRXFilterPathBasedOnFrequency(current_freq);
    stop_tx_hw();
    bridge_set_contrast(32);
    clear_display_idle();

    while (1) {
        loop_tick++;
        if (rx_state != 0 && (loop_tick - rx_last_tick) > RX_FRAME_TIMEOUT_TICKS) {
            rx_state = 0;
            rx_pos = 0;
            rx_timeout_cnt++;
        }

        uint16_t write_idx = DMA_CH0->ST & 0x07FFU;
        while (read_idx != write_idx) {
            uint8_t b = read_byte(uart_buf, read_idx);
            read_idx = (read_idx + 1) & 0x07FFU;
            rx_last_tick = loop_tick;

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
                    write_byte(cmd_buf, rx_pos, b);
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
                        handle_command(rx_cmd, cmd_buf, rx_len);
                    } else {
                        crc_err_cnt++;
                    }
                    rx_state = 0;
                    break;
            }
        }

        if (rescue_blink_hw && esp_connected) {
            if (++rescue_blink_timer >= 28000) {
                rescue_blink_timer = 0;
                rescue_blink_phase = !rescue_blink_phase;
                set_leds(rescue_blink_phase, !rescue_blink_phase);
            }
        }

        if (is_transmitting) {
            if (++tx_tot_ticks > tx_tot_limit) {
                stop_tx_hw();
            }
        }

        if (is_transmitting && polar_tx_active && polar_head != polar_tail) {
            if (++polar_timer >= 1) {
                polar_timer = 0;
                uint8_t amp = read_byte(polar_buf, polar_tail);
                int8_t df = (int8_t)read_byte(polar_buf, polar_tail + 1);
                polar_tail = (polar_tail + 2) & (POLAR_BUF_SIZE - 1);
                if (amp > 0x52) amp = 0x52;
                BK4819_WriteRegister(0x36, ((uint16_t)amp << 8) | 0xA2);
                BK4819_SetFrequency((uint32_t)((int32_t)current_freq + (int32_t)df * 3));
            }
        }

        if (mic_stream_en && !is_transmitting && esp_connected && ++mic_timer >= 8) {
            mic_timer = 0;
            uint16_t disc = BK4819_ReadRegister(0x64);
            write_byte(mic_buf, mic_pos, (uint8_t)(disc & 0xFF));
            mic_pos++;
            write_byte(mic_buf, mic_pos, (uint8_t)(disc >> 8));
            mic_pos++;
            if (mic_pos >= 64) {
                send_packet(EVT_MIC_AUDIO, mic_buf, 64);
                mic_pos = 0;
            }
        }

        if (backlight_level > 0 && backlight_level < 10) {
            if (++bl_pwm_cnt >= 10) bl_pwm_cnt = 0;
            if (bl_pwm_cnt < backlight_level) {
                GPIO_SetBit(&GPIOB->DATA, GPIOB_PIN_BACKLIGHT);
            } else {
                GPIO_ClearBit(&GPIOB->DATA, GPIOB_PIN_BACKLIGHT);
            }
        }

        if (cc_active && esp_connected && ++cc_timer >= 1200) {
            cc_timer = 0;
            uint32_t f = cc_start_f + cc_step_f * cc_idx;
            BK4819_SetFrequency(f);
            uint16_t r = BK4819_GetRSSI();
            if (r >= cc_thresh) {
                ARR(uint8_t, found, 6) = {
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
            if (!is_transmitting) {
                sample_battery_filtered();
            }
            if (!is_transmitting && esp_connected && !gpio_led_override) {
                uint16_t rssi_now = BK4819_GetRSSI();
                set_leds(rssi_now > 115, tx_fault_code != 0);
            }
        }

        if (esp_connected) {
            uint8_t raw_key = (uint8_t)KEYBOARD_Poll();
            bool raw_ptt = !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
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
                ARR(uint8_t, evt, 2) = { stable_key, stable_ptt ? 1 : 0 };
                send_packet(EVT_KEY_CHANGE, evt, 2);
            }
            if (++idle_ticks > 2500000 && !is_transmitting && polar_head == polar_tail) {
                esp_connected = false;
                gpio_led_override = false;
                rescue_blink_hw = false;
                mic_stream_en = false;
                cc_active = false;
                reset_key_state();
                clear_display_idle();
                led_blink_timer = 0;
                led_red_state = false;
            }
        } else {
            if (++led_blink_timer > 60000) {
                led_blink_timer = 0;
                led_red_state = !led_red_state;
                set_leds(false, led_red_state);
            }
        }
    }
}

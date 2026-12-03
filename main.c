#include <stdint.h>
#include <string.h>
#include "board.h"
#include "misc.h"
#include "settings.h"
#include "esp_bridge.h"
#include "bsp/dp32g030/gpio.h"
#include "bsp/dp32g030/syscon.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/gpio.h"
#include "driver/system.h"
#include "driver/systick.h"
#include "driver/uart.h"

EEPROM_Config_t gEeprom;
uint16_t gBatteryVoltages[4];
uint16_t gBatteryCurrentVoltage;
uint16_t gBatteryCurrent;
uint16_t gBatteryVoltageAverage;

void _putchar(__attribute__((unused)) char c)
{
	UART_Send((uint8_t *)&c, 1);
}

void Main(void)
{
	SYSCON_DEV_CLK_GATE = 0
		| SYSCON_DEV_CLK_GATE_GPIOA_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_GPIOB_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_GPIOC_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_UART1_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_SPI0_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_SARADC_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_CRC_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_AES_BITS_ENABLE
		| SYSCON_DEV_CLK_GATE_PWM_PLUS0_BITS_ENABLE;

	memset(&gEeprom, 0, sizeof(gEeprom));
	gEeprom.BACKLIGHT_TIME = 7;
	gEeprom.BACKLIGHT_MAX = 10;

	SYSTICK_Init();
	BOARD_Init();
	BACKLIGHT_InitHardware();
	BACKLIGHT_TurnOn();
	UART_Init();
	BK4819_Init();

	BOARD_ADC_GetBatteryInfo(&gBatteryCurrentVoltage, &gBatteryCurrent);
	gBatteryVoltageAverage = gBatteryCurrentVoltage;

	ESP_Bridge_Run();

	while (1) {}
}

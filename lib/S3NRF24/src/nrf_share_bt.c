/* SPDX-License-Identifier: MIT */
/* In a file of its own: only programs with Bluetooth in them ask for this function, see link.py. */
#include "sdkconfig.h"
#if CONFIG_BT_ENABLED
#include "esp_bt.h"

extern esp_err_t __real_esp_bt_controller_init(esp_bt_controller_config_t *cfg);

/* Arduino builds the Bluetooth controller with its modem sleep off: it would never let go of the radio. */
esp_err_t __wrap_esp_bt_controller_init(esp_bt_controller_config_t *cfg)
{
	if (cfg && cfg->sleep_mode == ESP_BT_SLEEP_MODE_NONE) {
		cfg->sleep_mode = ESP_BT_SLEEP_MODE_1;
		cfg->sleep_clock = ESP_BT_SLEEP_CLOCK_MAIN_XTAL;
	}
	return __real_esp_bt_controller_init(cfg);
}
#endif

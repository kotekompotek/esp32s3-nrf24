/* SPDX-License-Identifier: MIT */
#include "nrf_share.h"

#include "esp_phy_init.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "s3_radio.h"

static SemaphoreHandle_t radio, turn;   /* radio: taken by whoever uses it; turn: the drivers' calls one after the other */
static volatile uint32_t modems;        /* the drivers that have it switched on, one bit each */
static volatile bool wanted;
static volatile TaskHandle_t inside;    /* the task in s3r_suspend() or s3r_resume(): its calls are our own */
static void (*yield_fn)(void);
static struct nrf_share_stats st;
static int64_t since;

extern void __real_esp_phy_enable(esp_phy_modem_t modem);
extern void __real_esp_phy_disable(esp_phy_modem_t modem);

static void power(bool on)
{
	inside = xTaskGetCurrentTaskHandle();
	if (on) s3r_resume();
	else s3r_suspend();
	inside = NULL;
}

void __wrap_esp_phy_enable(esp_phy_modem_t modem)
{
	if (inside == xTaskGetCurrentTaskHandle()) { __real_esp_phy_enable(modem); return; }
	if (radio) {
		xSemaphoreTake(turn, portMAX_DELAY);
		if (!modems) {
			const int64_t t = esp_timer_get_time();
			wanted = true;
			if (yield_fn) yield_fn();
			xSemaphoreTake(radio, portMAX_DELAY);
			power(false);
			since = esp_timer_get_time();
			st.handovers++;
			if (since - t > st.longest_us) st.longest_us = (uint32_t)(since - t);
		}
		modems |= modem;
		xSemaphoreGive(turn);
	} else {
		modems |= modem;
	}
	__real_esp_phy_enable(modem);
}

void __wrap_esp_phy_disable(esp_phy_modem_t modem)
{
	__real_esp_phy_disable(modem);
	if (inside == xTaskGetCurrentTaskHandle()) return;
	if (!radio) { modems &= ~modem; return; }
	xSemaphoreTake(turn, portMAX_DELAY);
	if (modems) {
		modems &= ~modem;
		if (!modems) {
			st.away_us += esp_timer_get_time() - since;
			wanted = false;
			xSemaphoreGive(radio);
		}
	}
	xSemaphoreGive(turn);
}

void nrf_share_init(void (*yield)(void))
{
	if (radio) return;
	yield_fn = yield;
	turn = xSemaphoreCreateMutex();
	SemaphoreHandle_t r = xSemaphoreCreateBinary();
	if (modems) { wanted = true; since = esp_timer_get_time(); }   /* a driver was first; it is ours when that one sleeps */
	else xSemaphoreGive(r);
	radio = r;
}

bool nrf_share_wanted(void) { return wanted; }

bool nrf_share_take(uint32_t ms)
{
	if (wanted || !xSemaphoreTake(radio, pdMS_TO_TICKS(ms))) return false;
	if (wanted) { xSemaphoreGive(radio); return false; }
	power(true);
	return true;
}

void nrf_share_give(void) { xSemaphoreGive(radio); }

void nrf_share_stats(struct nrf_share_stats *s)
{
	*s = st;
	if (wanted) s->away_us += esp_timer_get_time() - since;
}

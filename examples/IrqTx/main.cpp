/* SPDX-License-Identifier: MIT */
/* Interrupt-driven transmit over VirtualNRF24: start a send, do other work, and let the IRQ pin report the result instead of
 * blocking. As on a real nRF24, begin() masks every interrupt, so this unmasks the two transmit ones -- TX_DS (sent and
 * acknowledged) and MAX_RT (gave up after the retries). With a receiver on the address you see TX_DS; running alone you see
 * MAX_RT once the retries run out. Reads like an RF24 sketch for a real module.
 *   pio run -e irqtx -t upload
 * Pins are build flags; nothing is connected: -DVNRF24_CE=4 -DVNRF24_CSN=5 -DVNRF24_IRQ=6 */
#include <Arduino.h>
#include <RF24.h>
#include <VirtualNRF24.h>

#ifndef IT_CH
#define IT_CH 76
#endif
#ifndef VNRF24_IRQ
#error "IrqTx waits on the IRQ pin: build with -DVNRF24_IRQ=<pin>."
#endif
static RF24 radio(VNRF24_CE, VNRF24_CSN);
static const uint8_t ADDR[6] = "Pong1";
static volatile bool fired;
static void IRAM_ATTR on_irq() { fired = true; }

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin()) { Serial.println("radio: begin failed"); return; }
	radio.setChannel(IT_CH);
	radio.setDataRate(RF24_1MBPS);
	radio.setRetries(5, 15);
	radio.openWritingPipe(ADDR);
	radio.maskIRQ(false, false, true);        /* unmask TX_DS and MAX_RT, keep RX masked: we only transmit */
	attachInterrupt(VNRF24_IRQ, on_irq, FALLING);
	radio.stopListening();
	Serial.printf("IRQ-driven transmit on ch %d, IRQ on pin %d\n", IT_CH, VNRF24_IRQ);
}

void loop()
{
	static uint32_t n = 0;
	fired = false;
	radio.startWrite(&n, sizeof n, false);    /* want an ack; returns at once */

	const uint32_t t = micros();
	while (!fired && micros() - t < 100000) { /* here a real sketch would get on with other work */ }

	bool tx_ok, tx_fail, rx_ready;
	radio.whatHappened(tx_ok, tx_fail, rx_ready);
	if (tx_fail) radio.flush_tx();
	Serial.printf("packet %lu: %s%s\n", (unsigned long)n,
		fired ? "IRQ -> " : "timeout, ",
		tx_ok ? "TX_DS (acknowledged)" : tx_fail ? "MAX_RT (no receiver answered)" : "no flag");
	n++;
	delay(500);
}

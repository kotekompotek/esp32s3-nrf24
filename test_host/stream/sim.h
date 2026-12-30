/* SPDX-License-Identifier: MIT */
/* The receive engine as s3_radio.c sees it, for the host. Included by s3_radio.c in place of the hardware access.
 * Time only passes in the hw_ functions. A bank that belongs to the engine shows junk to the CPU, whatever the CPU writes there is lost;
 * its real contents are kept aside until it is handed back. The word of sample j is sim_value(j). */
#ifndef SIM_H_
#define SIM_H_
#include <stdio.h>
#include <stdlib.h>

#define SIM_RING 16384u

static struct {
	uint32_t t;                    /* CCOUNT */
	uint32_t compare;
	bool pending;                  /* the interrupt is requested */
	bool run;
	uint32_t start, written;       /* cycle of the start; samples written so far */
	uint32_t owned;                /* mask of the engine's banks */
	int index_error;               /* RXI minus the real count */
	void (*other_core)(void);      /* called now and then in between two accesses, like code on the other core */
} sim;

static uint32_t sim_cpu[2][SIM_RING], sim_engine[SIM_RING];
static uint64_t sim_rng = 88172645463325252ull;

static uint32_t rnd(uint32_t n)
{
	sim_rng ^= sim_rng << 13, sim_rng ^= sim_rng >> 7, sim_rng ^= sim_rng << 17;
	return (uint32_t)((sim_rng >> 16) % n);
}

static uint32_t sim_value(uint32_t j) { return j * 2654435761u & 0x7fffffffu; }

static void sim_fail(const char *what) { printf("FAILED: %s (cycle %u, sample %u)\n", what, sim.t, sim.written); exit(1); }

static void sim_advance(uint32_t cycles)
{
	if (sim.compare - sim.t - 1 < cycles) sim.pending = true;
	sim.t += cycles;
	if (sim.run)
		while ((int32_t)(sim.t - sim.start - (sim.written + 1) * 15) >= 0) {
			if (sim.owned) sim_engine[sim.written % SIM_RING] = sim_value(sim.written);
			sim.written++;
		}
}

/* An access: takes a while, and the other core gets a chance before it. */
static void sim_access(uint32_t cycles)
{
	static bool inside;
	if (sim.other_core && !inside && !rnd(8)) {
		inside = true;
		sim.other_core();
		inside = false;
	}
	sim_advance(cycles);
}

static uint32_t hw_cycle(void) { sim_access(1 + rnd(4)); return sim.t; }
static void hw_compare(uint32_t t) { sim_access(1); sim.compare = t; sim.pending = false; }
static uint32_t hw_mask(void) { return 0; }
static void hw_unmask(uint32_t ps) { (void)ps; }
static uint32_t *hw_bank(uint32_t b) { return sim_cpu[b]; }
static int hw_stream_prepare(void) { return 0; }
static void hw_burst_isr(void) {}

static uint32_t hw_rx_index(void)
{
	sim_access(10 + rnd(20));
	return (sim.written + (uint32_t)sim.index_error) % SIM_RING;
}

static void hw_own(uint32_t banks)
{
	sim_access(10 + rnd(30));
	if (banks == sim.owned) return;
	if (banks > 2) sim_fail("bank mask");
	if (sim.owned) memcpy(sim_cpu[sim.owned >> 1], sim_engine, sizeof sim_engine);
	if (banks) {
		uint32_t *cpu = sim_cpu[banks >> 1], junk = rnd(2) ? 0xa5a0055au : rnd(0x7fffffff);
		memcpy(sim_engine, cpu, sizeof sim_engine);
		for (uint32_t i = 0; i < SIM_RING; i++) cpu[i] = junk;
	}
	sim.owned = banks;
	sim_advance(10 + rnd(10));
}

static uint32_t hw_rx_start(void)
{
	hw_own(1);
	sim.index_error = (int)rnd(7) - 3;
	sim.start = sim.t;
	sim.written = 0;
	sim.run = true;
	sim_advance(3);
	return sim.start;
}

static void hw_rx_halt(void)
{
	sim_access(10);
	if (sim.run && sim.owned)      /* the last words do not arrive */
		for (uint32_t n = rnd(5), i = 1; i <= n && i <= sim.written; i++) sim_engine[(sim.written - i) % SIM_RING] = 0x7fffffff;
	sim.run = false;
	hw_own(0);
}

static void hw_kick(void) { sim_advance(rnd(200)); sim.compare = sim.t + 64; sim.pending = false; }
#endif
static void hw_settled(void) {}

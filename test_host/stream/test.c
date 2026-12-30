/* SPDX-License-Identifier: MIT */
/* The stream logic of s3_radio.c against a simulated engine: every sample once and in order, stops at any phase, overruns noticed. */
#include "../../lib/S3NRF24/src/s3_radio.c"
#include <time.h>

static struct {
	uint32_t expect;               /* next sample */
	uint64_t samples;
	uint32_t calls, slow;
	bool ended;
	bool stop_requested;
	bool in_isr;
	uint32_t earliest, latest;     /* the stream may end there: the n of the stop, or the time of the request if that was later */
	uint32_t fn_stop_at;           /* 0, or ask for a stop from fn when it has seen this many */
	int fn_stop_ahead;
} T;

static void stop_at(uint32_t n)
{
	if (!S.active) return;
	uint32_t latest = before(n, sim.written) ? sim.written : n;
	/* a change of mind that comes in the interrupt may be too late, if that is ending the stream for the request before: both are right */
	bool either = T.in_isr && T.stop_requested && before(T.earliest, sim.written);
	if (!either || before(n, T.earliest)) T.earliest = n;
	if (!either || before(T.latest, latest)) T.latest = latest;
	T.stop_requested = true;
	s3r_stream_stop_at(n);
}

static void check(void *user, uint32_t first, const uint32_t *a, uint32_t na, const uint32_t *b, uint32_t nb, bool last)
{
	if (user != &T) sim_fail("user");
	if (T.ended) sim_fail("call after the end");
	if (first != T.expect) sim_fail("first");
	if (na + nb > 2 * S3R_RUN + SLACK) sim_fail("too long");
	if (!last && !na) sim_fail("empty run");
	for (uint32_t i = 0; i < na; i++) if (a[i] != sim_value(first + i)) sim_fail("wrong word in piece a");
	for (uint32_t i = 0; i < nb; i++) if (b[i] != sim_value(first + na + i)) sim_fail("wrong word in piece b");
	T.expect += na + nb;
	T.samples += na + nb;
	T.calls++;
	T.ended = last;
	if (last) {
		if (sim.run || sim.owned) sim_fail("engine still running at the last call");
		return;
	}
	if (T.fn_stop_at && !before(T.expect, T.fn_stop_at)) {
		stop_at(T.expect + (uint32_t)T.fn_stop_ahead);
		T.fn_stop_at = 0;
	}
	if (T.slow) sim_advance(rnd(T.slow));
}

/* Lets the time pass until the interrupt is requested, and takes it up to `late` cycles after its time. */
static void one_interrupt(uint32_t late)
{
	if (!sim.pending && sim.compare - sim.t > 4 * S3R_RUN * 15) sim_fail("the interrupt will not come");
	while (!sim.pending) sim_access(sim.other_core ? 1 + rnd(300) : sim.compare - sim.t);
	uint32_t want = sim.compare + (late ? rnd(late) : 100 + rnd(100)), limit = cycle_of(S.end) + S3R_LATE * 15 - 8;
	if (sim.other_core) limit -= 250;      /* its kick may take that long right at the interrupt's entry */
	if (before(limit, want)) want = limit; /* an interrupt that was already late when it was armed */
	if (before(sim.t, want)) sim_advance(want - sim.t);
	T.in_isr = true;
	stream_isr(NULL);
	T.in_isr = false;
}

static void start(uint32_t slow)
{
	uint64_t samples = T.samples;
	memset(&T, 0, sizeof T);
	T.samples = samples;
	T.slow = slow;
	if (s3r_stream_start(check, &T)) sim_fail("start");
	if (S.next || !s3r_streaming()) sim_fail("start state");
	if (s3r_stream_cycle(1000) != sim.start + 15000) sim_fail("stream_cycle");
}

static uint32_t lateness(int kind)
{
	const uint32_t most = S3R_LATE * 15 - 8;       /* the interrupt needs a moment to read the clock */
	return kind == 0 ? 0 : kind == 1 ? 600 : kind == 2 ? most : rnd(8) ? 600 : most;
}

static void end_checks(void)
{
	if (!T.ended || S.busy || S.active) sim_fail("not ended");
	if (sim.run || sim.owned) sim_fail("engine left running");
	sim_advance(rnd(100000));
	if (sim.pending) stream_isr(NULL);     /* a belated kick must be harmless */
	/* what a stream leaves behind, but for the rest noted, must be what the next one starts from */
	for (uint32_t k = 0; k < S.marked; k++)
		for (uint32_t at = (k + 1) * S3R_RUN; at < (k + 2) * S3R_RUN; at++) {
			if (S.fix_n && (k & 1) == S.fix_bank && (at - S.fix_at) % RING < S.fix_n) continue;
			if (sim_cpu[k & 1][at % RING] != MARK) sim_fail("marker missing");
		}
}

static struct { uint32_t at; int ahead, times; } O;

static void other_core(void)
{
	if (!O.times || !S.active || sim.written < O.at) return;
	stop_at(sim.written + (uint32_t)O.ahead);
	O.times--;                             /* may change its mind */
	O.at = sim.written + rnd(500);
	O.ahead = (int)rnd(3000) - 200;
}

/* All up to n, and not much more than the lateness, or a request for the past, accounts for. */
static void check_stop(uint32_t spare)
{
	if (!T.stop_requested) sim_fail("no stop was requested");
	if (before(T.expect, T.earliest + 1)) sim_fail("stopped short of n");
	if ((int32_t)(T.expect - T.latest) > (int32_t)spare) sim_fail("stopped too late");
}

int main(void)
{
	clock_t t0 = clock();
	sim.t = 0xffffff00u;                   /* CCOUNT wraps at once and every 280000 runs */
	memset(sim_cpu, 0x55, sizeof sim_cpu);

	/* 1: long streams */
	for (int kind = 0; kind < 4; kind++)
		for (int slow = 0; slow < 2; slow++) {
			start(slow ? 45 * 240 : 0);
			while (T.calls < 20000) {
				one_interrupt(lateness(kind));
				if (S.overruns) sim_fail("overrun without reason");
			}
			stop_at(T.expect + rnd(2000));
			while (!T.ended) one_interrupt(0);
			end_checks();
			check_stop(100);
			printf("long stream, lateness %d, %s fn: %u samples, worst %u cycles\n", kind, slow ? "slow" : "quick", T.expect, s3r_stream_worst_late());
		}

	/* 2: the sample number wraps */
	start(1000);
	for (int i = 0; i < 15; i++) one_interrupt(600);
	uint32_t jump = 0u - 1000 * RING;      /* the time table and the engine jump together, the words in memory are renumbered with them */
	sim.start -= jump * 15;
	S.start = sim.start;
	S.next += jump, S.end += jump, T.expect += jump, sim.written += jump;
	for (uint32_t j = S.next; j != sim.written; j++) sim_engine[j % RING] = sim_value(j);
	for (int i = 0; i < 20000; i++) one_interrupt(lateness(3));
	if (S.overruns || T.expect > 0x7fffffff) sim_fail("no wrap");
	stop_at(T.expect + 700);
	while (!T.ended) one_interrupt(0);
	end_checks();
	check_stop(100);
	printf("wrap of the sample number: ok\n");

	/* 3: stops from fn and from the other core, at every phase, on time or late */
	uint32_t stops = 0;
	for (int i = 0; i < 40000; i++) {
		uint32_t late = lateness(i % 4);
		bool slow = i & 8;
		start(slow ? 45 * 240 : 0);
		if (i & 4) {
			T.fn_stop_at = 1 + rnd(20 * S3R_RUN);
			T.fn_stop_ahead = (int)rnd(3 * S3R_RUN) - 200;
		} else {
			O.at = rnd(20 * S3R_RUN), O.ahead = (int)rnd(3 * S3R_RUN) - 200, O.times = i & 16 ? 3 : 1;
			sim.other_core = other_core;
		}
		while (!T.ended) one_interrupt(late);
		sim.other_core = NULL;
		if (S.overruns) sim_fail("overrun without reason");
		end_checks();
		/* two late interrupts can follow each other: a run end just before the stop */
		check_stop(2 * late / 15 + (slow ? 45 * 16 : 0) + 100);
		stops++;
	}
	printf("%u stops: ok\n", stops);
	uint32_t most = 0;
	for (uint32_t n = 0; n < 3 * S3R_RUN; n++) {
		start(0);
		stop_at(n);
		while (!T.ended) one_interrupt(0);
		if (T.expect <= n) sim_fail("stop at each n");
		if (T.expect - n - 1 > most) most = T.expect - n - 1;
		end_checks();
	}
	printf("stop at each of 0..%u: ok, at most %u samples too many\n", 3 * S3R_RUN - 1, most);
	if (most > 40) sim_fail("too many");

	/* 4: overruns, half of them by a hair, the others by up to 20 turns of the ring */
	for (int i = 0; i < 20000; i++) {
		uint32_t had = S.overruns, given;
		start(0);
		for (uint32_t k = rnd(20); k; k--) one_interrupt(lateness(3));
		while (!sim.pending) sim_advance(sim.compare - sim.t);
		uint32_t want = cycle_of(S.end) + S3R_LATE * 15 + 1 + (i & 1 ? rnd(700) : rnd(20 * RING * 15));
		if (before(sim.t, want)) sim_advance(want - sim.t);
		given = T.expect;
		stream_isr(NULL);
		if (!T.ended || S.overruns != had + 1) sim_fail("overrun not noticed");
		if (T.expect != given) sim_fail("samples with the overrun's last call");
		end_checks();
	}
	printf("%u overruns: all noticed\n", S.overruns);
	printf("%llu samples in all, %.1f s\n", (unsigned long long)T.samples, (double)(clock() - t0) / CLOCKS_PER_SEC);
	return 0;
}

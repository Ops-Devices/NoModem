/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ulwatch: receive-only energy watch for LTE uplink bands (Ops-Devices addition to cell_scan).
 *
 * A phone or 4G router near the board transmits in short bursts (1 ms subframes) on the uplink half of its band.
 * The board cannot decode that (scrambled per device), but it can see the energy: a quiet uplink frequency shows
 * only the noise floor, a nearby transmitter shows bursts well above it.
 *
 *   tune <from MHz> <to MHz> [step MHz]   which frequencies the radio's synthesizer locks to (receive only)
 *   power <MHz> [seconds]                 one line a second: floor, median, peak, bursts over the floor, clipping
 *
 * Nothing here transmits: only esp_sdr_set_freq and receive captures are used (no_tx.cmake still checks the image). */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "sdr_os.h"
#include "ulwatch.h"

#define P sdr_console_printf

extern int32_t esp_sdr_fofs_khz; /* esp_sdr_priv.h: kHz on top of the whole-MHz tune (scan.c sets it) */

enum {
	UW_BURST = 16000,	/* samples per capture, about 1 ms at 16 MS/s: one LTE subframe */
	UW_PER_S = 40,		/* captures a second */
	UW_BURST_DB = 10,	/* a capture this far over the floor counts as a burst */
	UW_FULL = 511,		/* largest raw I or Q magnitude */
};

static int cmp_float(const void *a, const void *b)
{
	const float x = *(const float *)a, y = *(const float *)b;
	return (x > y) - (x < y);
}

void ulwatch_tune(int from_mhz, int to_mhz, int step_mhz)
{
	if (step_mhz <= 0) step_mhz = 5;
	if (to_mhz < from_mhz) {
		const int t = from_mhz;
		from_mhz = to_mhz, to_mhz = t;
	}
	const uint32_t was = esp_sdr_get_freq();
	esp_sdr_fofs_khz = 0;
	int run_from = -1, ok_points = 0, points = 0;
	P("tune: %d - %d MHz, step %d (receive only)\n", from_mhz, to_mhz, step_mhz);
	for (int f = from_mhz; f <= to_mhz + step_mhz; f += step_mhz) {
		const bool last = f > to_mhz;
		const int rc = last ? -ERANGE : esp_sdr_set_freq((uint32_t)f);
		if (!last) points++;
		if (rc == 0) {
			ok_points++;
			if (run_from < 0) run_from = f;
		} else if (run_from >= 0) {
			P("tune: locks %d - %d MHz\n", run_from, f - step_mhz);
			run_from = -1;
		}
	}
	(void)esp_sdr_set_freq(was);
	P("tune: %d of %d points lock\n", ok_points, points);
}

/* Mean power of one capture in dB relative to a full-scale sine (dBFS), and its clipped samples. */
static float burst_db(const struct esp_sdr_rx_burst *b, int *clipped)
{
	double acc = 0.0;
	int clip = 0;
	for (size_t i = 0; i < b->count; i++) {
		const int i_ = esp_sdr_rx_i(b->words[i]), q_ = esp_sdr_rx_q(b->words[i]);
		acc += (double)(i_ * i_ + q_ * q_);
		if (abs(i_) >= UW_FULL || abs(q_) >= UW_FULL) clip++;
	}
	*clipped += clip;
	const double mean = acc / (double)(b->count ? b->count : 1);
	return (float)(10.0 * log10(mean / (2.0 * UW_FULL * UW_FULL) + 1e-12));
}

void ulwatch_power(int mhz, int seconds)
{
	if (seconds <= 0) seconds = 30;
	if (seconds > 3600) seconds = 3600;
	esp_sdr_fofs_khz = 0;
	if (esp_sdr_set_freq((uint32_t)mhz) != 0) {
		P("power: %d MHz does not lock on this board (try `tune`)\n", mhz);
		return;
	}
	sdr_sleep_ms(2);
	P("power: %d MHz, %d captures of 1 ms a second, %d s; any key stops\n", mhz, UW_PER_S, seconds);
	P("power: dBFS = dB below full scale (relative, gain-dependent); burst = capture %d dB over the floor\n",
	  UW_BURST_DB);
	while (sdr_console_getc() >= 0) {
	}
	static float db[UW_PER_S];
	for (int s = 0; s < seconds && sdr_console_getc() < 0; s++) {
		const int64_t t = esp_timer_get_time();
		int n = 0, clipped = 0, fails = 0;
		for (int k = 0; k < UW_PER_S; k++) {
			/* spread the captures over the second, off the 1 ms grid so periodic bursts are not missed */
			const int64_t due = t + (int64_t)k * (1000000 / UW_PER_S) + (k * 137) % 1000;
			const int64_t wait = due - esp_timer_get_time();
			if (wait > 0) sdr_sleep_us((uint32_t)wait);
			struct esp_sdr_rx_burst b;
			const uint64_t at = sdr_cycles64() + 240U * 200U;
			if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, UW_BURST, &b, at, 3000, NULL) != 0) {
				fails++;
				continue;
			}
			db[n++] = burst_db(&b, &clipped);
		}
		if (n == 0) {
			P("power: no capture (%d failed)\n", fails);
			continue;
		}
		qsort(db, (size_t)n, sizeof(db[0]), cmp_float);
		const float floor_db = db[n / 10], median = db[n / 2], peak = db[n - 1];
		int bursts = 0;
		for (int i = 0; i < n; i++)
			if (db[i] > floor_db + UW_BURST_DB) bursts++;
		char bar[21];
		const int k = (int)fmaxf(0.0f, fminf(20.0f, (peak - floor_db) / 2.0f));
		memset(bar, '#', (size_t)k);
		memset(bar + k, '.', (size_t)(20 - k));
		bar[20] = 0;
		P("power: floor %6.1f median %6.1f peak %6.1f dBFS [%s] bursts %2d/%d clipped %d%s\n", floor_db, median,
		  peak, bar, bursts, n, clipped, fails ? " (some captures failed)" : "");
		P("JSON {\"mhz\":%d,\"floor_dbfs\":%.1f,\"median_dbfs\":%.1f,\"peak_dbfs\":%.1f,\"bursts\":%d,\"captures\":%d,"
		  "\"clipped\":%d}\n", mhz, floor_db, median, peak, bursts, n, clipped);
		const int64_t left = 1000000 - (esp_timer_get_time() - t);
		if (left > 0) sdr_sleep_us((uint32_t)left);
	}
	P("power: stopped\n");
}

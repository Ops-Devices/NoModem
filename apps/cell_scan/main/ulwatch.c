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
#include <stdint.h>
#include <stdio.h>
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

/* ---- watch: sweep the uplink halves of bands 1 and 7, show it on the CoreS3 screen ---- */

#include "cores3_lcd.h"

static const struct { uint8_t band; uint16_t mhz; } g_centers[] = {
	{1, 1927}, {1, 1942}, {1, 1957}, {1, 1972},			/* band 1 uplink, 1920-1980 MHz */
	{7, 2507}, {7, 2522}, {7, 2537}, {7, 2552}, {7, 2567},	/* band 7 uplink, 2500-2570 MHz */
};
#define UW_NC ((int)(sizeof(g_centers) / sizeof(g_centers[0])))
enum { UW_WATCH_CAPS = 8, UW_ALERT_DB = 15, UW_BAR_Y = 62, UW_BAR_H = 128 };

static void watch_frame(const char *title)
{
	if (!lcd_ready()) return;
	lcd_fill(0, 0, LCD_W, LCD_H, LCD_BLACK);
	lcd_text(4, 4, "ECOUTE 4G", 3, LCD_CYAN, LCD_BLACK);
	lcd_text(178, 4, "reception", 2, LCD_GREY, LCD_BLACK);
	lcd_text(178, 22, "seule", 2, LCD_GREY, LCD_BLACK);
	lcd_text(4, 40, title ? title : "voie montante: telephone -> antenne", 1, LCD_GREY, LCD_BLACK);
	const int bw = LCD_W / UW_NC;
	for (int i = 0; i < UW_NC; i++) {
		char l[12];
		snprintf(l, sizeof(l), "%u", g_centers[i].mhz);
		lcd_text(i * bw + 4, UW_BAR_Y + UW_BAR_H + 4, l, 1, LCD_GREY, LCD_BLACK);
	}
	lcd_text(4 * bw / 2 - 12, UW_BAR_Y + UW_BAR_H + 14, "B1", 1, LCD_WHITE, LCD_BLACK);
	lcd_text(4 * bw + 5 * bw / 2 - 6, UW_BAR_Y + UW_BAR_H + 14, "B7", 1, LCD_WHITE, LCD_BLACK);
	lcd_fill(4 * bw - 1, UW_BAR_Y, 1, UW_BAR_H, LCD_DARK);
}

/* Cyclic-prefix test: an OFDM signal repeats the end of each symbol at its start, so it correlates with itself one
 * symbol length later. LTE: 66.7 us (1067 samples at 16 MS/s); Wi-Fi: 3.2 us (51 samples). Returns |r(lag)| / r(0),
 * about 1/sqrt(n) for noise; a few hundredths for LTE (prefix 7 % of the symbol), more for Wi-Fi (20 %). */
static float cp_corr(const struct esp_sdr_rx_burst *b, int lag)
{
	int64_t re = 0, im = 0, p = 0;
	const int n = (int)b->count - lag;
	for (int k = 0; k < n; k++) {
		const int ai = esp_sdr_rx_i(b->words[k]), aq = esp_sdr_rx_q(b->words[k]);
		const int bi = esp_sdr_rx_i(b->words[k + lag]), bq = esp_sdr_rx_q(b->words[k + lag]);
		re += ai * bi + aq * bq;	/* a * conj(b) */
		im += aq * bi - ai * bq;
		p += ai * ai + aq * aq;
	}
	if (p <= 0) return 0;
	return (float)(sqrt((double)re * re + (double)im * im) / (double)p);
}

/* UW_LAG_CTL: a lag that matches no symbol length. A narrowband or steady carrier correlates at every lag; only an
 * OFDM signal stands out at its own symbol length and not at this one. */
enum { UW_LAG_LTE = 1067, UW_LAG_WIFI = 51, UW_LAG_CTL = 877 };

static void watch_bar(int i, float excess_db, int bursts, int kind)
{
	if (!lcd_ready()) return;
	const int bw = LCD_W / UW_NC, x = i * bw + 4, w = bw - 8;
	int h = (int)(excess_db * (float)UW_BAR_H / 40.0f);
	if (h < 2) h = 2;
	if (h > UW_BAR_H) h = UW_BAR_H;
	/* kind: 2 = bursts without the LTE signature (blue), 1 = LTE signature, 0 = no burst */
	const uint16_t c = kind == 2 ? LCD_BLUE : excess_db >= UW_ALERT_DB ? LCD_RED : excess_db >= 8 ? LCD_ORANGE : LCD_GREEN;
	lcd_fill(x, UW_BAR_Y, w, UW_BAR_H - h, LCD_BLACK);
	lcd_fill(x, UW_BAR_Y + UW_BAR_H - h, w, h, c);
	char n[12];
	snprintf(n, sizeof(n), "%2d", bursts);
	lcd_text(x + w / 2 - 6, UW_BAR_Y - 10, n, 1, bursts ? LCD_YELLOW : LCD_DARK, LCD_BLACK);
}

/* Distinct 4G emitters over the last UW_SEEN_S seconds. The uplink carries no identity we can read, so this counts
 * sources, not devices: frequencies with bursts of LTE signature, a run of neighbouring frequencies at about the
 * same level (one wide transmission) counting once. Two phones on the same frequency count once; one phone that
 * hops counts again until its old frequency ages out. */
enum { UW_SEEN_S = 120, UW_SAME_DB = 6 };

static int count_emitters(const int64_t *seen_us, const float *level, int64_t now)
{
	int n = 0;
	for (int i = 0; i < UW_NC; i++) {
		const bool on = seen_us[i] && now - seen_us[i] < (int64_t)UW_SEEN_S * 1000000;
		if (!on) continue;
		const bool prev_on = i > 0 && g_centers[i - 1].band == g_centers[i].band && seen_us[i - 1] &&
				     now - seen_us[i - 1] < (int64_t)UW_SEEN_S * 1000000;
		if (!prev_on || fabsf(level[i] - level[i - 1]) > UW_SAME_DB) n++;
	}
	return n;
}

static void watch_status(int alert_band, float worst, int emitters)
{
	if (!lcd_ready()) return;
	char s[40];
	if (alert_band) snprintf(s, sizeof(s), "4G:%d  PROCHE B%d +%.0fdB", emitters, alert_band, worst);
	else if (emitters) snprintf(s, sizeof(s), "4G: %d emetteur%s / 2 min", emitters, emitters > 1 ? "s" : "");
	else snprintf(s, sizeof(s), "CALME: aucun 4G / 2 min");
	lcd_fill(0, LCD_H - 20, LCD_W, 20, alert_band ? LCD_RED : LCD_BLACK);
	lcd_text(4, LCD_H - 18, s, 2, alert_band ? LCD_WHITE : LCD_GREEN, alert_band ? LCD_RED : LCD_BLACK);
}

void ulwatch_watch(int seconds) { ulwatch_watch_stats(seconds, NULL, NULL); }

void ulwatch_watch_stats(int seconds, struct uw_stats *st, const char *title)
{
	static float base[UW_NC], level[UW_NC];
	static int64_t seen_us[UW_NC];
	static bool have[UW_NC];
	esp_sdr_fofs_khz = 0;
	const uint32_t was = esp_sdr_get_freq();
	watch_frame(title);
	if (st) {
		memset(st, 0, sizeof(*st));
		st->nf = UW_NC < UW_MAX_F ? UW_NC : UW_MAX_F;
		for (int i = 0; i < st->nf; i++) st->band[i] = g_centers[i].band, st->mhz[i] = g_centers[i].mhz;
	}
	const int64_t t_start = esp_timer_get_time();
	P("watch: bands 1 and 7 uplink, %d frequencies, %d captures of 1 ms each a round; any key stops\n", UW_NC,
	  UW_WATCH_CAPS);
	while (sdr_console_getc() >= 0) {
	}
	const int64_t t_end = seconds > 0 ? esp_timer_get_time() + (int64_t)seconds * 1000000 : INT64_MAX;
	for (int round = 1; esp_timer_get_time() < t_end && sdr_console_getc() < 0; round++) {
		int alert_band = 0;
		float worst = 0;
		for (int i = 0; i < UW_NC; i++) {
			if (esp_sdr_set_freq(g_centers[i].mhz) != 0) continue;
			sdr_sleep_ms(2);
			float db[UW_WATCH_CAPS], c_lte = 0, c_wifi = 0, c_ctl = 0;
			int n = 0, clipped = 0, lte_caps = 0;
			for (int k = 0; k < UW_WATCH_CAPS; k++) {
				struct esp_sdr_rx_burst b;
				const uint64_t at = sdr_cycles64() + 240U * (200U + (uint32_t)(k * 1370) % 3000U);
				if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, UW_BURST, &b, at, 5000, NULL) != 0) continue;
				db[n] = burst_db(&b, &clipped);
				if (have[i] && db[n] > base[i] + UW_BURST_DB) {	/* a burst: whose signature? */
					const float l = cp_corr(&b, UW_LAG_LTE), w = cp_corr(&b, UW_LAG_WIFI),
						    c = cp_corr(&b, UW_LAG_CTL);
					/* LTE: stands out at its symbol length, not at the control lag nor as Wi-Fi */
					if (l > 0.03f && l > 2.0f * c && l > 0.5f * w) lte_caps++;
					c_lte = fmaxf(c_lte, l), c_wifi = fmaxf(c_wifi, w), c_ctl = fmaxf(c_ctl, c);
				}
				n++;
			}
			if (!n) continue;
			qsort(db, (size_t)n, sizeof(db[0]), cmp_float);
			/* the quiet level of this frequency: follows a falling floor at once, a rising one slowly */
			if (!have[i] || db[0] < base[i]) base[i] = db[0], have[i] = true;
			else base[i] += 0.05f * (db[0] - base[i]);
			const float excess = db[n - 1] - base[i];
			int bursts = 0;
			for (int k = 0; k < n; k++)
				if (db[k] > base[i] + UW_BURST_DB) bursts++;
			/* Bursts without the LTE signature (Wi-Fi and Bluetooth of the 2.4 GHz band, seen through the receiver's
			 * images near 2500 MHz) do not count as 4G: 1 = LTE seen, 2 = bursts but not LTE */
			const int kind = !bursts ? 0 : lte_caps ? 1 : 2;
			watch_bar(i, excess, bursts, kind);
			if (st && i < st->nf) {
				if (kind != 2 && excess > st->excess_max[i]) st->excess_max[i] = excess;
				st->lte[i] += (uint16_t)lte_caps;
				if (kind == 2) st->other[i] += (uint16_t)bursts;
			}
			if (kind == 1) seen_us[i] = esp_timer_get_time(), level[i] = db[n - 1];
			if (kind != 2 && excess >= UW_ALERT_DB && excess > worst) worst = excess, alert_band = g_centers[i].band;
			P("JSON {\"round\":%d,\"band\":%u,\"mhz\":%u,\"base_dbfs\":%.1f,\"peak_dbfs\":%.1f,\"excess_db\":%.1f,"
			  "\"bursts\":%d,\"captures\":%d,\"clipped\":%d,\"cp_lte\":%.3f,\"cp_wifi\":%.3f,\"cp_ctl\":%.3f,\"lte_caps\":%d,\"kind\":%d}\n",
			  round, g_centers[i].band, g_centers[i].mhz, base[i], db[n - 1], excess, bursts, n, clipped, c_lte, c_wifi,
			  c_ctl, lte_caps, kind);
		}
		const int emitters = count_emitters(seen_us, level, esp_timer_get_time());
		watch_status(alert_band, worst, emitters);
		if (st) {
			if (st->rounds < UW_MAX_ROUNDS) st->per_round[st->rounds] = (uint8_t)emitters;
			st->rounds++;
			st->alerts += alert_band != 0;
			st->emitters = emitters;
			if (emitters > st->emitters_max) st->emitters_max = emitters;
			st->elapsed_us = esp_timer_get_time() - t_start;
		}
		if (title && seconds > 0 && lcd_ready()) {
			char c[32];
			const int left = (int)((t_end - esp_timer_get_time()) / 1000000);
			snprintf(c, sizeof(c), "retour dans %2d s", left > 0 ? left : 0);
			lcd_text(LCD_W - 16 * 6 - 4, 40, c, 1, LCD_YELLOW, LCD_BLACK);
		}
		P("JSON {\"round\":%d,\"emitters_2min\":%d}\n", round, emitters);
	}
	(void)esp_sdr_set_freq(was);
	P("watch: stopped\n");
}

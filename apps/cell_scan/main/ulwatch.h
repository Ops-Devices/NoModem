/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ulwatch: receive-only energy watch for LTE uplink bands (Ops-Devices addition, see ulwatch.c). */
#pragma once

#include <stdint.h>

void ulwatch_tune(int from_mhz, int to_mhz, int step_mhz);
void ulwatch_power(int mhz, int seconds);
/* Sweep the uplink halves of bands 1 and 7 round after round (seconds <= 0: until a key), on the console and on
 * the CoreS3 screen when there is one. */
void ulwatch_watch(int seconds);

/* What one watch heard, for a host that lent its radio (cube_relay.c). Per frequency of the sweep: the worst excess
 * over its quiet level, the captures with the LTE signature and the bursts without it; per round: the 4G sources. */
#define UW_MAX_F 12
#define UW_MAX_ROUNDS 60
struct uw_stats {
	int nf;
	uint8_t band[UW_MAX_F];
	uint16_t mhz[UW_MAX_F];
	float excess_max[UW_MAX_F];
	uint16_t lte[UW_MAX_F], other[UW_MAX_F];
	int rounds, alerts, emitters, emitters_max;
	uint8_t per_round[UW_MAX_ROUNDS];
	int64_t elapsed_us;
};
/* The same watch, for a fixed time, filling `st` (seconds > 0); `title` replaces the screen's subtitle when not NULL. */
void ulwatch_watch_stats(int seconds, struct uw_stats *st, const char *title);

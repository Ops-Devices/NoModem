/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ulwatch: receive-only energy watch for LTE uplink bands (Ops-Devices addition, see ulwatch.c). */
#pragma once

void ulwatch_tune(int from_mhz, int to_mhz, int step_mhz);
void ulwatch_power(int mhz, int seconds);
/* Sweep the uplink halves of bands 1 and 7 round after round (seconds <= 0: until a key), on the console and on
 * the CoreS3 screen when there is one. */
void ulwatch_watch(int seconds);

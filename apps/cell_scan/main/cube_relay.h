/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cube_relay: cell_scan as the 4G ear of an Ops-Devices Cube (see cube_relay.c). */
#pragma once
#include <stdbool.h>

/* Lent by a Cube (running from ota_1 next to a "cubexch" partition): serves the request and restarts into the Cube,
 * never returns (`sdr_rc`: the receiver's start, reported to the Cube when it failed). Otherwise returns false and cell_scan goes on as usual. */
bool cube_relay_run(int sdr_rc);

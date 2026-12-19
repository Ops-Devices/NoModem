/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cube_relay: cell_scan as the 4G ear of an Ops-Devices Cube (Ops-Devices addition).
 *
 * The Cube's own firmware and this program share one ESP32-S3 and one radio: the Cube runs from ota_0, this program
 * from ota_1. When the Cube wants to listen to the 4G uplinks it writes a request into the small "cubexch" data
 * partition (cubexch.h), selects ota_1 and restarts. Here, at start:
 *   1. ota_0 is selected again at once: whatever happens next (end, crash, power cut), the next start is the Cube's;
 *   2. the request is read; the uplinks are watched for the requested time (ulwatch.c, receive only);
 *   3. the result is written back into cubexch, and the board restarts into the Cube.
 * The two programs are separate: they only exchange this block of bytes. Without a cubexch partition (any other
 * board), nothing changes: cell_scan starts as before. */
#include <stdio.h>
#include <string.h>

#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr_rx.h>

#include "cores3_lcd.h"
#include "cube_relay.h"
#include "cubexch.h"
#include "sdr_os.h"
#include "ulwatch.h"

#define P sdr_console_printf

static uint32_t cx_crc(const struct cubexch *x)
{
	return esp_rom_crc32_le(0, (const uint8_t *)x, offsetof(struct cubexch, crc));
}

static void back_to_cube(void)
{
	P("cube_relay: back to the Cube\n");
	vTaskDelay(pdMS_TO_TICKS(100));
	esp_restart();
}

bool cube_relay_run(int sdr_rc)
{
	const esp_partition_t *xp =
		esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)CX_SUBTYPE, CX_LABEL);
	const esp_partition_t *cube = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
	const esp_partition_t *self = esp_ota_get_running_partition();
	if (!xp || !cube || !self || self == cube) return false;	/* not lent by a Cube: plain cell_scan */
	if (esp_ota_set_boot_partition(cube) != ESP_OK) P("cube_relay: cannot select the Cube for the next start\n");

	static struct cubexch x;
	if (esp_partition_read(xp, 0, &x, sizeof(x)) != ESP_OK || x.magic != CX_MAGIC || x.version != CX_VERSION ||
	    x.crc != cx_crc(&x) || x.etat != CX_DEMANDE) {
		P("cube_relay: no request from the Cube\n");
		back_to_cube();
	}
	if (sdr_rc != 0) {	/* the receiver did not start: say so, and give the radio back */
		x.etat = CX_ECHEC;
		x.erreur = (int8_t)(sdr_rc < -127 ? -127 : sdr_rc > 127 ? 127 : sdr_rc);
		x.crc = cx_crc(&x);
		if (esp_partition_erase_range(xp, 0, xp->erase_size) == ESP_OK) (void)esp_partition_write(xp, 0, &x, sizeof(x));
		back_to_cube();
	}
	int seconds = x.duree_s;
	if (seconds < 5) seconds = 5;
	if (seconds > 600) seconds = 600;
	P("cube_relay: request %lu, %d s\n", (unsigned long)x.seq, seconds);
	(void)esp_sdr_rx_set_gain(x.gain ? x.gain : 60);

	static struct uw_stats st;
	ulwatch_watch_stats(seconds, &st, "le Cube: Bluetooth et Wi-Fi en pause");

	x.etat = CX_RESULTAT;
	x.duree_ms = (uint32_t)(st.elapsed_us / 1000);
	x.tours = (uint16_t)st.rounds;
	x.nfreq = (uint8_t)(st.nf < CX_NFREQ ? st.nf : CX_NFREQ);
	x.sources = (uint8_t)st.emitters;
	x.sources_max = (uint8_t)st.emitters_max;
	x.alertes = (uint16_t)st.alerts;
	x.erreur = 0;
	for (int i = 0; i < x.nfreq; i++) {
		x.f[i].bande = st.band[i];
		x.f[i].mhz = st.mhz[i];
		x.f[i].exces_max = st.excess_max[i];
		x.f[i].salves_lte = st.lte[i];
		x.f[i].salves_autres = st.other[i];
	}
	/* activity: one value per round, or the rounds sampled down to CX_NACT */
	const int r = st.rounds < UW_MAX_ROUNDS ? st.rounds : UW_MAX_ROUNDS;
	x.nact = (uint8_t)(r < CX_NACT ? r : CX_NACT);
	for (int i = 0; i < x.nact; i++) x.act[i] = st.per_round[i * r / x.nact];
	x.crc = cx_crc(&x);
	if (esp_partition_erase_range(xp, 0, xp->erase_size) != ESP_OK || esp_partition_write(xp, 0, &x, sizeof(x)) != ESP_OK)
		P("cube_relay: could not write the result\n");
	P("JSON {\"cube_relay\":%lu,\"rounds\":%d,\"emitters\":%d,\"emitters_max\":%d,\"alerts\":%d}\n",
	  (unsigned long)x.seq, st.rounds, st.emitters, st.emitters_max, st.alerts);
	if (lcd_ready()) lcd_text(4, LCD_H - 40, "retour au Cube...", 2, LCD_CYAN, LCD_BLACK);
	back_to_cube();
	return true;
}

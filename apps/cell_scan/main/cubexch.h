/* SPDX-License-Identifier: MIT */
/* cubexch: the exchange block between an Ops-Devices Cube firmware (ota_0) and this 4G watch (ota_1), Ops-Devices
 * addition. A data partition labelled "cubexch" (subtype 0x40), one 4 KB sector. The same byte layout exists on both
 * sides; it holds no code: the two programs stay separate.
 *
 * Cube -> cell_scan: etat = CX_DEMANDE (request), duree_s, gain, epoch (time of the request, 0 if unknown); the Cube
 *                    then selects ota_1 for the next start and restarts.
 * cell_scan -> Cube: cell_scan selects ota_0 again at once (any restart gives the board back to the Cube), listens,
 *                    writes etat = CX_RESULTAT and the result, and restarts. Field names are the Cube's (French). */
#pragma once
#include <stdint.h>

#define CX_MAGIC 0x34475843u /* "CXG4" */
#define CX_VERSION 1
#define CX_SUBTYPE 0x40
#define CX_LABEL "cubexch"
#define CX_NFREQ 12
#define CX_NACT 60

enum { CX_VIDE = 0, CX_DEMANDE = 1, CX_RESULTAT = 2, CX_ECHEC = 3 }; /* empty, request, result, failure */

struct cx_freq {
	uint8_t bande;          /* LTE band */
	uint8_t pad;
	uint16_t mhz;
	float exces_max;        /* worst excess over the frequency's quiet level, dB */
	uint16_t salves_lte;    /* captures with the LTE signature */
	uint16_t salves_autres; /* bursts without it (2.4 GHz images) */
};

struct cubexch {
	uint32_t magic;
	uint16_t version;
	uint16_t etat;          /* state */
	uint32_t seq;
	uint16_t duree_s;       /* requested duration */
	uint16_t gain;
	int64_t epoch;          /* time of the request (UTC seconds), 0 if unknown */
	/* result */
	uint32_t duree_ms;      /* actual duration */
	uint16_t tours;         /* rounds */
	uint8_t nfreq;
	uint8_t sources;        /* distinct 4G sources at the end */
	uint8_t sources_max;
	int8_t erreur;          /* error */
	uint16_t alertes;       /* rounds with a near source (> 15 dB) */
	struct cx_freq f[CX_NFREQ];
	uint8_t nact;
	uint8_t act[CX_NACT];   /* sources per round (the first CX_NACT rounds, or sampled) */
	uint32_t crc;           /* CRC-32 (esp_rom_crc32_le, seed 0) of everything before */
};

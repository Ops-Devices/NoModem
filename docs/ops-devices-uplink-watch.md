# Uplink watch (Ops-Devices addition)

Branch `ops-devices/ulwatch` of [Ops-Devices/NoModem](https://github.com/Ops-Devices/NoModem). **Receive only**: it
adds console commands and a screen to `apps/cell_scan`; `no_tx.cmake` still checks that no transmit code is linked.

The scanner listens to the cells (downlink). A phone or 4G router near the board shows itself on the **uplink**, the
other half of its band. The board cannot decode that (and does not try), but it can see its energy and its shape.

## Commands

| Command | What it does |
|---|---|
| `tune <from> <to> [step]` | Which frequencies the synthesizer locks to. On our CoreS3: 1845-2205 and 2215-2790 MHz. |
| `power <MHz> [s]` | Per second: noise floor, median, peak, 1 ms bursts over the floor, clipping (JSON lines too). |
| `watch [s]` | Sweeps the uplinks of band 1 (1920-1980 MHz) and band 7 (2500-2570 MHz), nine 15 MHz steps. |

## Sorting the bursts

Near 2500 MHz the receiver also sees 2.4 GHz Wi-Fi and Bluetooth through its image frequencies (we saw bursts at
2491 MHz, outside any LTE band). Each burst is therefore tested by its cyclic prefix: correlation at the LTE symbol
length (1067 samples at 16 MS/s), at the Wi-Fi one (51) and at a control lag (877) that matches no symbol. Only bursts
that stand out at the LTE lag count as 4G; the others show in blue and raise no alert.

## On an M5Stack CoreS3

`cores3_lcd.c` drives the CoreS3 screen (ILI9342C). On such a board the firmware starts `watch` by itself (gain 60):
one bar per frequency, the number of distinct 4G emitters over the last two minutes, and an alert line. The count is
of **sources, not devices**: the uplink carries no identity we can read; neighbouring frequencies at about the same
level count once. On boards without the screen, nothing changes.

## Measurements (19 December 2026, indoors, CoreS3 internal antenna)

- `selftest`: 30 cells, 0 wrong. Full `scan`: no cell decoded indoors with the internal antenna (an RTL-SDR on the
  same desk heard the 800 and 900 MHz cells 20 dB over the noise): use an external antenna for the scanner.
- Phone in 4G a few tens of centimetres away: about 180 LTE-signature alerts in two minutes over the whole band 7
  uplink, up to 38 dB over the quiet level; band 1 stayed silent. At the same time the RTL-SDR saw the band 28 uplink
  (700 MHz) rise by 18 dB: the phone used two bands, each receiver saw one.

Licence: AGPL-3.0, as the original project.

/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cores3_lcd: the M5Stack CoreS3 screen (ILI9342C, 320x240, SPI), just enough to show what the scanner sees
 * (Ops-Devices addition). Pins from M5GFX: SCLK 36, MOSI 37, D/C 35 (shared with MISO, unused here), CS 3;
 * backlight on the AXP2101's DLDO1 (I2C 0x34 on SDA 12 / SCL 11). The power rails and the LCD reset line
 * (AW9523 P1_1) are left as the board's previous firmware set them; the panel gets a software reset.
 * On a board without this screen, lcd_init fails quietly and every call does nothing. */
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_log.h"

#include "cores3_lcd.h"
#include "font5x7.h"
#include "sdr_os.h"

#define PIN_SCLK 36
#define PIN_MOSI 37
#define PIN_DC   35
#define PIN_CS   3
#define PIN_SDA  12
#define PIN_SCL  11
#define AXP_ADDR 0x34

static spi_device_handle_t g_spi;
static bool g_on;
static uint16_t g_line[LCD_W * 4];	/* one strip of pixels, big-endian RGB565 */

static void send(bool data, const void *p, size_t n)
{
	if (!n) return;
	gpio_set_level(PIN_DC, data);
	spi_transaction_t t = {.length = n * 8, .tx_buffer = p};
	(void)spi_device_polling_transmit(g_spi, &t);
}

static void cmd(uint8_t c, const uint8_t *d, size_t n)
{
	send(false, &c, 1);
	send(true, d, n);
}

#define AW_ADDR 0x58

static i2c_master_dev_handle_t dev(i2c_master_bus_handle_t bus, uint8_t addr)
{
	i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 400000};
	i2c_master_dev_handle_t h = NULL;
	return i2c_master_bus_add_device(bus, &dc, &h) == ESP_OK ? h : NULL;
}

static void wr(i2c_master_dev_handle_t h, uint8_t reg, uint8_t v)
{
	const uint8_t b[2] = {reg, v};
	if (h) (void)i2c_master_transmit(h, b, 2, 100);
}

static uint8_t rd(i2c_master_dev_handle_t h, uint8_t reg)
{
	uint8_t v = 0;
	if (h) (void)i2c_master_transmit_receive(h, &reg, 1, &v, 1, 100);
	return v;
}

/* Power and reset as M5GFX does for the CoreS3 (pmic_ops.hpp, cores3_vbus_off_power_on), then the backlight
 * (DLDO1) and a hardware reset of the panel through the AW9523 (P1_1). */
static void board_power(void)
{
	i2c_master_bus_config_t bc = {.i2c_port = 1, .sda_io_num = PIN_SDA, .scl_io_num = PIN_SCL,
				      .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
				      .flags.enable_internal_pullup = true};
	i2c_master_bus_handle_t bus;
	if (i2c_new_master_bus(&bc, &bus) != ESP_OK) return;
	i2c_master_dev_handle_t axp = dev(bus, AXP_ADDR), aw = dev(bus, AW_ADDR);
	wr(axp, 0x23, rd(axp, 0x23) & (uint8_t)~0x1F);
	wr(aw, 0x02, rd(aw, 0x02) | 0x05);
	wr(aw, 0x03, rd(aw, 0x03) | 0x03);
	wr(aw, 0x04, 0x18);
	wr(aw, 0x05, 0x0C);
	wr(aw, 0x11, 0x10);
	wr(aw, 0x12, 0xFF);
	wr(aw, 0x13, 0xFF);
	wr(axp, 0x94, 28);
	wr(axp, 0x95, 28);
	wr(axp, 0x99, 26);		/* backlight about 80 % */
	wr(axp, 0x90, 0x3F | 0x80);	/* ALDO1-4, BLDO1-2 and DLDO1 (backlight) on */
	wr(aw, 0x03, rd(aw, 0x03) & (uint8_t)~0x02);	/* LCD reset low */
	sdr_sleep_ms(20);
	wr(aw, 0x03, rd(aw, 0x03) | 0x02);		/* and high */
	sdr_sleep_ms(120);
	ESP_LOGI("cores3_lcd", "AXP 0x90=%02x 0x99=%02x, AW9523 out1=%02x cfg1=%02x", rd(axp, 0x90), rd(axp, 0x99),
		 rd(aw, 0x03), rd(aw, 0x05));
	if (axp) (void)i2c_master_bus_rm_device(axp);
	if (aw) (void)i2c_master_bus_rm_device(aw);
	(void)i2c_del_master_bus(bus);
}

int lcd_init(void)
{
	gpio_config_t io = {.pin_bit_mask = (1ULL << PIN_DC) | (1ULL << 4), .mode = GPIO_MODE_OUTPUT};
	if (gpio_config(&io) != ESP_OK) return -1;
	gpio_set_level(4, 1);	/* the SD card's CS (shared bus) stays off */
	spi_bus_config_t bus = {.mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCLK,
				.quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = sizeof(g_line)};
	if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return -1;
	spi_device_interface_config_t dev = {.clock_speed_hz = 40 * 1000 * 1000, .mode = 0, .spics_io_num = PIN_CS,
					     .queue_size = 1, .flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_3WIRE};
	if (spi_bus_add_device(SPI2_HOST, &dev, &g_spi) != ESP_OK) return -1;
	board_power();
	cmd(0x01, NULL, 0);	/* software reset */
	sdr_sleep_ms(120);
	cmd(0x11, NULL, 0);	/* sleep out */
	sdr_sleep_ms(120);
	cmd(0x21, NULL, 0);	/* inversion on: this panel needs it for true colours */
	const uint8_t madctl = 0x08, colmod = 0x55;
	cmd(0x36, &madctl, 1);	/* BGR, landscape as mounted */
	cmd(0x3A, &colmod, 1);	/* 16 bits a pixel */
	cmd(0x29, NULL, 0);	/* display on */
	g_on = true;
	lcd_fill(0, 0, LCD_W, LCD_H, LCD_BLACK);
	return 0;
}

static void window(int x, int y, int w, int h)
{
	const uint8_t cx[4] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)((x + w - 1) >> 8), (uint8_t)(x + w - 1)};
	const uint8_t ry[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)((y + h - 1) >> 8), (uint8_t)(y + h - 1)};
	cmd(0x2A, cx, 4);
	cmd(0x2B, ry, 4);
	cmd(0x2C, NULL, 0);
}

static inline uint16_t be(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }

void lcd_fill(int x, int y, int w, int h, uint16_t color)
{
	if (!g_on) return;
	if (x < 0) w += x, x = 0;
	if (y < 0) h += y, y = 0;
	if (x + w > LCD_W) w = LCD_W - x;
	if (y + h > LCD_H) h = LCD_H - y;
	if (w <= 0 || h <= 0) return;
	window(x, y, w, h);
	const size_t per = sizeof(g_line) / sizeof(g_line[0]);
	for (size_t i = 0; i < per; i++) g_line[i] = be(color);
	size_t left = (size_t)w * (size_t)h;
	while (left) {
		const size_t n = left < per ? left : per;
		send(true, g_line, n * 2);
		left -= n;
	}
}

/* One character cell (6 x 8, times scale), drawn as one block. */
static void glyph(int x, int y, char c, int s, uint16_t fg, uint16_t bg)
{
	const int w = 6 * s, h = 8 * s;
	if (x < 0 || y < 0 || x + w > LCD_W || y + h > LCD_H || w * h > (int)(sizeof(g_line) / 2)) return;
	const unsigned char *g = &font5x7[(unsigned char)c * 5];
	for (int py = 0; py < h; py++)
		for (int px = 0; px < w; px++) {
			const int col = px / s, row = py / s;
			const bool on = col < 5 && (g[col] >> row) & 1;
			g_line[py * w + px] = be(on ? fg : bg);
		}
	window(x, y, w, h);
	send(true, g_line, (size_t)(w * h * 2));
}

void lcd_text(int x, int y, const char *s, int scale, uint16_t fg, uint16_t bg)
{
	if (!g_on || !s) return;
	if (scale < 1) scale = 1;
	for (; *s && x + 6 * scale <= LCD_W; s++, x += 6 * scale) glyph(x, y, *s, scale, fg, bg);
}

bool lcd_ready(void) { return g_on; }

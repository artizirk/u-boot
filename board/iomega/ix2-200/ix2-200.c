// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Arti Zirk <arti.zirk@gmail.com>
 *
 * Board support for the Iomega StorCenter ix2-200 (Marvell 88F6281).
 *
 * The pin muxing and GPIO defaults below come from the vendor U-Boot
 * source (RD-88F6281A reference design) used by the Mapower/Iomega
 * firmware.  They are kept identical to the stock bootloader.
 */

#include <bootstage.h>
#include <dm.h>
#include <init.h>
#include <led.h>
#include <wdt.h>
#include <asm/arch/cpu.h>
#include <asm/arch/mpp.h>
#include <asm/arch/soc.h>
#include <asm/global_data.h>

DECLARE_GLOBAL_DATA_PTR;

#define IX2_200_GPP0_OUT_VAL	0x00033000
#define IX2_200_GPP1_OUT_VAL	0x00010000	/* MPP48: fan power enable */
#define IX2_200_GPP0_OE		0xfffccfff
#define IX2_200_GPP1_OE		0x0000000f

/*
 * The vendor pin mux uses MPP34 function 5, which is not named in the
 * mainline Kirkwood MPP header.  It is the SATA1 activity signal on the
 * RD-88F6281A reference design.
 */
#define MPP34_SATA1_ACTn	MPP(34, 0x5, 0, 1, 0, 1, 1, 1)

int board_early_init_f(void)
{
	/*
	 * Configure the default GPIO directions and output levels.
	 * The values match the stock Mapower U-Boot. The OE registers are
	 * active-low (0 = output, 1 = input).
	 */
	mvebu_config_gpio(IX2_200_GPP0_OUT_VAL,
			  IX2_200_GPP1_OUT_VAL,
			  IX2_200_GPP0_OE,
			  IX2_200_GPP1_OE);

	/* Multi-Purpose Pins functionality */
	static const u32 kwmpp_config[] = {
		MPP0_NF_IO2,
		MPP1_NF_IO3,
		MPP2_NF_IO4,
		MPP3_NF_IO5,
		MPP4_NF_IO6,
		MPP5_NF_IO7,
		MPP6_SYSRST_OUTn,
		MPP7_SPI_SCn,
		MPP8_TW_SDA,		/* I2C (LM63 temperature sensor) */
		MPP9_TW_SCK,		/* I2C */
		MPP10_UART0_TXD,
		MPP11_UART0_RXD,
		MPP12_GPO,		/* Reset button (GPIO function 0) */
		MPP13_GPIO,
		MPP14_GPIO,		/* Power button */
		MPP15_GPIO,		/* Backup LED (blue) */
		MPP16_GPIO,		/* Power LED (white) */
		MPP17_GPIO,		/* Power off */
		MPP18_NF_IO0,
		MPP19_NF_IO1,
		MPP20_GE1_0,
		MPP21_GE1_1,
		MPP22_GE1_2,
		MPP23_GE1_3,
		MPP24_GE1_4,
		MPP25_GE1_5,
		MPP26_GPIO,
		MPP27_GPIO,
		MPP28_GE1_8,
		MPP29_GE1_9,
		MPP30_GE1_10,
		MPP31_GE1_11,
		MPP32_GE1_12,
		MPP33_GE1_13,
		MPP34_SATA1_ACTn,
		MPP35_GPIO,		/* OTB button */
		MPP36_GPIO,		/* Rebuild LED (white) */
		MPP37_GPIO,		/* Health LED (red) */
		MPP38_GPIO,		/* SATA LED brightness 1 */
		MPP39_GPIO,		/* SATA LED brightness 2 */
		MPP40_GPIO,		/* Backup LED brightness 1 */
		MPP41_GPIO,		/* Backup LED brightness 2 */
		MPP42_GPIO,		/* Power LED brightness 1 */
		MPP43_GPIO,		/* Power LED brightness 2 */
		MPP44_GPIO,		/* Health LED brightness 1 */
		MPP45_GPIO,		/* Health LED brightness 2 */
		MPP46_GPIO,		/* Rebuild LED brightness 1 */
		MPP47_GPIO,		/* Rebuild LED brightness 2 */
		MPP48_GPIO,
		MPP49_GPIO,
		0
	};

	kirkwood_mpp_conf(kwmpp_config, NULL);

	return 0;
}

int board_init(void)
{
	/* Address of boot parameters */
	gd->bd->bi_boot_params = mvebu_sdram_bar(0) + 0x100;

	return 0;
}

void board_quiesce_devices(void)
{
	struct udevice *dev;

	/* Give Linux the full watchdog timeout at handoff. */
	if (!uclass_get_device(UCLASS_WDT, 0, &dev))
		wdt_reset(dev);
}

void show_boot_progress(int val)
{
	struct udevice *led;
	enum led_state_t state = LEDST_ON;
	int period_ms = 0;
	bool clear_error = false;

	if (val < 0) {
		if (!led_get_by_label("status:red:health_led", &led))
			led_set_state(led, LEDST_ON);
		period_ms = 500;
		state = LEDST_BLINK;
	} else {
		switch (val) {
		case BOOTSTAGE_ID_MAIN_LOOP:
		case BOOTSTAGE_ID_ENTER_CLI_LOOP:
		case BOOTSTAGE_KERNELREAD_STOP:
			period_ms = 500;
			state = LEDST_BLINK;
			break;
		case BOOTSTAGE_ID_NET_LOADED:
		case BOOTSTAGE_ID_NET_DONE:
			clear_error = true;
			period_ms = 500;
			state = LEDST_BLINK;
			break;
		case BOOTSTAGE_KERNELREAD_START:
		case BOOTSTAGE_ID_NET_START:
			clear_error = true;
			period_ms = 100;
			state = LEDST_BLINK;
			break;
		case BOOTSTAGE_ID_RUN_OS:
			clear_error = true;
			state = LEDST_ON;
			break;
		default:
			return;
		}
	}

	if (clear_error && !led_get_by_label("status:red:health_led", &led))
		led_set_state(led, LEDST_OFF);

	if (led_get_by_label("status:white:power_led", &led))
		return;

	if (state == LEDST_BLINK && led_set_period(led, period_ms))
		return;

	led_set_state(led, state);
}

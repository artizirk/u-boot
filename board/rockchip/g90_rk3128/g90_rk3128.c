// SPDX-License-Identifier: GPL-2.0+
/*
 * G90 RK3128 board setup.
 */

#include <blk.h>
#include <dm.h>
#include <env.h>
#include <errno.h>
#include <log.h>
#include <mmc.h>
#include <net-common.h>
#include <asm/arch-rockchip/hardware.h>
#include <asm/cache.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/string.h>

/* Rockchip SD/eMMC vendor storage layout (same as the Rockchip BSP). */
#define RK_VENDOR_SECTOR_START	(1024 * 7)
#define RK_VENDOR_COPY_SECTORS	128
#define RK_VENDOR_COPIES	4
#define RK_VENDOR_TAG		0x524B5644
#define RK_VENDOR_ITEM_OFF	16
#define RK_VENDOR_ITEM_MAX	126
#define RK_VENDOR_DATA_OFF	1024
#define RK_VENDOR_DATA_SIZE	(RK_VENDOR_COPY_SECTORS * 512 - \
				 RK_VENDOR_DATA_OFF - 8)
#define RK_VENDOR_WIFI_MAC_ID	2
#define RK_VENDOR_LAN_MAC_ID	3

static u8 vendor_buf[RK_VENDOR_COPY_SECTORS * 512]
	__aligned(ARCH_DMA_MINALIGN);

static u16 vendor_le16(const u8 *p)
{
	return p[0] | (p[1] << 8);
}

static u32 vendor_le32(const u8 *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | ((u32)p[3] << 24);
}

static int g90_read_vendor_mac(struct blk_desc *desc, u8 *mac)
{
	u32 best_version = 0, tag, version, version2;
	u8 lan_mac[6];
	bool have_lan = false;
	u16 item_num, id, offset, size;
	int best = -1, i, ret;

	if (!desc || desc->blksz != 512 ||
	    desc->lba < RK_VENDOR_SECTOR_START +
		       RK_VENDOR_COPIES * RK_VENDOR_COPY_SECTORS)
		return -ENODEV;

	for (i = 0; i < RK_VENDOR_COPIES; i++) {
		ret = blk_dread(desc, RK_VENDOR_SECTOR_START +
				i * RK_VENDOR_COPY_SECTORS,
				RK_VENDOR_COPY_SECTORS, vendor_buf);
		if (ret != RK_VENDOR_COPY_SECTORS)
			continue;

		tag = vendor_le32(vendor_buf);
		version = vendor_le32(vendor_buf + 4);
		version2 = vendor_le32(vendor_buf +
				      RK_VENDOR_COPY_SECTORS * 512 - 4);
		if (tag == RK_VENDOR_TAG && version && version == version2 &&
		    version > best_version) {
			best_version = version;
			best = i;
		}
	}

	if (best < 0)
		return -ENOENT;

	ret = blk_dread(desc, RK_VENDOR_SECTOR_START +
			best * RK_VENDOR_COPY_SECTORS,
			RK_VENDOR_COPY_SECTORS, vendor_buf);
	if (ret != RK_VENDOR_COPY_SECTORS)
		return -EIO;

	if (vendor_le32(vendor_buf) != RK_VENDOR_TAG ||
	    vendor_le32(vendor_buf + 4) !=
	    vendor_le32(vendor_buf + RK_VENDOR_COPY_SECTORS * 512 - 4))
		return -EIO;

	item_num = vendor_le16(vendor_buf + 10);
	if (item_num > RK_VENDOR_ITEM_MAX)
		return -EINVAL;

	for (i = 0; i < item_num; i++) {
		const u8 *item = vendor_buf + RK_VENDOR_ITEM_OFF + i * 8;
		const u8 *data;

		id = vendor_le16(item);
		offset = vendor_le16(item + 2);
		size = vendor_le16(item + 4);
		if (id != RK_VENDOR_WIFI_MAC_ID &&
		    id != RK_VENDOR_LAN_MAC_ID)
			continue;
		if (size < 6 || offset > RK_VENDOR_DATA_SIZE ||
		    size > RK_VENDOR_DATA_SIZE - offset)
			continue;

		data = vendor_buf + RK_VENDOR_DATA_OFF + offset;
		if (!is_valid_ethaddr(data))
			continue;

		if (id == RK_VENDOR_WIFI_MAC_ID) {
			memcpy(mac, data, 6);
			return 0;
		}
		memcpy(lan_mac, data, 6);
		have_lan = true;
	}

	if (have_lan) {
		memcpy(mac, lan_mac, 6);
		return 0;
	}

	return -ENOENT;
}

static void g90_set_factory_mac(void)
{
	struct blk_desc *desc;
	struct udevice *dev;
	struct mmc *mmc;
	u8 mac[6];
	u8 current[6];
	int ret;

	/* Preserve an explicitly configured MAC address. */
	if (eth_env_get_enetaddr("ethaddr", current))
		return;

	ret = uclass_get_device(UCLASS_MMC, 0, &dev);
	if (ret) {
		log_debug("G90: no MMC device for vendor storage (%d)\n", ret);
		return;
	}

	mmc = mmc_get_mmc_dev(dev);
	if (!mmc)
		return;

	ret = mmc_init(mmc);
	if (ret) {
		log_debug("G90: MMC init for vendor storage failed (%d)\n", ret);
		return;
	}

	desc = mmc_get_blk_desc(mmc);
	ret = g90_read_vendor_mac(desc, mac);
	if (ret) {
		log_debug("G90: no factory MAC in vendor storage (%d)\n", ret);
		return;
	}

	if (eth_env_set_enetaddr("ethaddr", mac))
		return;

	printf("G90: WiFi MAC %pM from vendor storage\n", mac);
}

#define RK3128_GRF_BASE		0x20008000
#define RK3128_GPIO1_BASE	0x20080000
#define RK3128_GPIO3_BASE	0x20088000
#define GRF_GPIO1A_IOMUX	0x0b8
#define GRF_GPIO3C_IOMUX	0x0e0
#define RK_GPIO_SWPORT_DR	0x00
#define RK_GPIO_SWPORT_DDR	0x04

/*
 * Drive the RGB LED red right after early DM init, before environment, MMC,
 * timer, console and bootdelay setup.  The LED pins are GPIO1_A7 (green) and
 * GPIO3_C5/C4 (red/blue); put all three in a known low-output state, then
 * mux and drive red (GPIO3_C5) high.  The U-Boot LED device has
 * default-state "on", so driver-model autoprobe keeps red lit until Linux's
 * g90-gamepad driver takes over and starts its colour loop in red.
 */
int board_early_init_f(void)
{
	u32 gpio1 = RK3128_GPIO1_BASE;
	u32 gpio3 = RK3128_GPIO3_BASE;

	/* RK3128 GRF iomux registers use hiword write-enable masks. */
	rk_clrreg(RK3128_GRF_BASE + GRF_GPIO1A_IOMUX, 3u << 14);
	rk_clrreg(RK3128_GRF_BASE + GRF_GPIO3C_IOMUX,
		  (3u << 8) | (3u << 10));

	/* Green (GPIO1_A7) off, blue (GPIO3_C4) off, red (GPIO3_C5) on. */
	writel(readl(gpio1 + RK_GPIO_SWPORT_DR) & ~BIT(7),
	       gpio1 + RK_GPIO_SWPORT_DR);
	writel(readl(gpio1 + RK_GPIO_SWPORT_DDR) | BIT(7),
	       gpio1 + RK_GPIO_SWPORT_DDR);
	writel(readl(gpio3 + RK_GPIO_SWPORT_DR) & ~(BIT(20) | BIT(21)),
	       gpio3 + RK_GPIO_SWPORT_DR);
	writel(readl(gpio3 + RK_GPIO_SWPORT_DDR) | (BIT(20) | BIT(21)),
	       gpio3 + RK_GPIO_SWPORT_DDR);
	writel(readl(gpio3 + RK_GPIO_SWPORT_DR) | BIT(21),
	       gpio3 + RK_GPIO_SWPORT_DR);

	return 0;
}

int rk_board_late_init(void)
{
	g90_set_factory_mac();
	return 0;
}

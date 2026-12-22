/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2026 Arti Zirk <arti.zirk@gmail.com>
 *
 * Configuration for the Iomega StorCenter ix2-200.
 * Based on include/configs/iconnect.h.
 */

#ifndef _CONFIG_IX2_200_H
#define _CONFIG_IX2_200_H

#include "mv-common.h"

/*
 * Environment variables: default load addresses for the kernel, device
 * tree, initrd, boot scripts and PXE config.
 */
#define CFG_EXTRA_ENV_SETTINGS \
	"kernel_addr_r=0x00800000\0" \
	"fdt_addr_r=0x01800000\0" \
	"ramdisk_addr_r=0x02000000\0" \
	"scriptaddr=0x01b00000\0" \
	"pxefile_addr_r=0x01c00000\0"

#endif /* _CONFIG_IX2_200_H */

/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __ROCKCHIP_PL330_H
#define __ROCKCHIP_PL330_H

#include <linux/types.h>
#include <stdbool.h>

struct rockchip_pl330 {
	void *base;
	u8 *mcode;
	u32 periph;
	u32 channel;
	u32 event;
	u32 burst_len;
	bool nonsecure;
};

int rockchip_pl330_init(struct rockchip_pl330 *p, void *base, u32 periph,
			u32 burst_len);
int rockchip_pl330_start(struct rockchip_pl330 *p, ulong mem_addr,
			 ulong fifo_addr, size_t len, bool write);
int rockchip_pl330_wait(struct rockchip_pl330 *p, ulong timeout_ms);
int rockchip_pl330_stop(struct rockchip_pl330 *p);

#endif /* __ROCKCHIP_PL330_H */

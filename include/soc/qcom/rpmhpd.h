/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SOC_QCOM_RPMHPD_H__
#define __SOC_QCOM_RPMHPD_H__

#include <linux/errno.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_QCOM_RPMHPD)
int rpmhpd_set_arc_floor(const char *res_name, u32 vlvl, bool wait_for_ack);
#else
static inline int rpmhpd_set_arc_floor(const char *res_name, u32 vlvl,
				       bool wait_for_ack)
{
	return -ENODEV;
}
#endif

#endif

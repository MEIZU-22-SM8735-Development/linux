/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MEIZU_M2582_H
#define _LINUX_MEIZU_M2582_H

#include <linux/types.h>

/*
 * Board bring-up switches, selected on the kernel command line.
 *
 * m2582_feature_opt_in("name") is true only when "name" appears in
 * m2582.features=, so an experiment cannot switch itself on through a list
 * that was meant to select something else.  m2582_feature_opt_out("name") is
 * true unless "name" appears in m2582.disable=; it is for behaviours that are
 * part of the board's shipped configuration, not experiments.
 */
#if IS_ENABLED(CONFIG_ARM64_MEIZU_M2582_FEATURES)
bool m2582_feature_opt_in(const char *name);
bool m2582_feature_opt_out(const char *name);
#else
static inline bool m2582_feature_opt_in(const char *name)
{
	return false;
}

static inline bool m2582_feature_opt_out(const char *name)
{
	return false;
}
#endif

#endif /* _LINUX_MEIZU_M2582_H */

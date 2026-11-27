/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ASM_MEIZU_M2582_HALT_H
#define __ASM_MEIZU_M2582_HALT_H

#ifdef CONFIG_ARM64_MEIZU_M2582_HALT
/**
 * meizu_m2582_halt() - freeze the machine if this checkpoint was selected
 * @where: checkpoint name, matched against the meizu.halt_at= command line
 *
 * Call it from the place that should be inspected; with no meizu.halt_at=
 * on the command line it returns immediately.
 */
void meizu_m2582_halt(const char *where);
#else
static inline void meizu_m2582_halt(const char *where) { }
#endif

#endif /* __ASM_MEIZU_M2582_HALT_H */

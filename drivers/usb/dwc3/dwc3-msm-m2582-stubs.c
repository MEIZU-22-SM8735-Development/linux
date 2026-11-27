// SPDX-License-Identifier: GPL-2.0-only
/*
 * No-op replacements for the two entry points dwc3-msm-core.c calls that live
 * in the vendor's kprobe-based USB state reporter. That reporter needs
 * CONFIG_ANDROID_USB_CONFIGFS_UEVENT and is not part of this tree.
 */
#include <linux/kernel.h>

#include "dwc3-msm-m2582-compat.h"

int dwc3_msm_kretprobe_init(void) { return 0; }
void dwc3_msm_kretprobe_exit(void) { }

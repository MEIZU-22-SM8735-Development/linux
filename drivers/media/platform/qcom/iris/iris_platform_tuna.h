/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __MEDIA_IRIS_PLATFORM_TUNA_H__
#define __MEDIA_IRIS_PLATFORM_TUNA_H__

/*
 * Reset tables following the IRIS33 sequences, not the flat vendor list:
 * power-up resets AXI and MVS0C and holds them ~1 ms
 * (__power_on_iris33_controller()); power-down also resets MVS0 (the only
 * place vcodec0_core is driven) and holds ~0.5 ms; XO resets the video_cc
 * clock controller, which the vendor cycles around the NoC handshake to
 * clear the mvs0_clk_src rate.
 */
static const char * const tuna_clk_reset_table[] = { "bus0", "core" };
static const char * const tuna_controller_reset_table[] = { "xo" };
static const char * const tuna_power_off_reset_table[] = { "vcodec0_core" };

/*
 * Clock list.  The vendor marks only video_cc_mvs0_clk_src as scalable, and
 * sets it to three times the requested core frequency (the MVS0 divider is a
 * fixed /3).  Mainline reaches the same hardware state by scaling the
 * vcodec0_core branch, whose read-only divider propagates the rate change to
 * the source clock, so no scaling clock is listed here.
 */
static const struct platform_clk_data tuna_clk_table[] = {
	{IRIS_AXI_CLK,	"iface"		},
	{IRIS_CTRL_CLK,	"core"		},
	{IRIS_HW_CLK,	"vcodec0_core"	},
};

/*
 * Registers the vendor re-programs on every power-on: the first five are its
 * platform reg_preset_table (__set_registers()), the last three the NoC error
 * logger setup __power_on_iris33() does for VPU_VERSION_IRIS33_2P.  Both are
 * written after the clock is scaled and before the firmware starts.
 */
static const struct platform_reg_preset tuna_reg_preset_table[] = {
	{ 0x0b0088, 0x00000000, 0x00000011 },
	{ 0x010830, 0x33332211, 0xffffffff },
	{ 0x010834, 0x44444444, 0xffffffff },
	{ 0x010838, 0x00001011, 0xffffffff },
	{ 0x0a013c, 0x00000099, 0xffffffff },
	{ 0x013518, 0x00000001, 0xffffffff },	/* NOC ERL ERRCLR (2P) */
	{ 0x013508, 0x00000003, 0xffffffff },	/* NOC ERL MAINCTL (2P) */
	{ 0x013240, 0x00000001, 0xffffffff },	/* NOC sideband FAULTINEN0 (2P) */
};

/*
 * Device regions of the vendor's tuna table (name, physical address, size,
 * device address); the firmware addresses the AON registers, the protocol
 * fence block and the qtimer through the device addresses.
 */
static const struct iris_device_region tuna_device_region_table[] = {
	{ 0x0aae0000, 0x1000, 0xffae0000 },
	{ 0x00508000, 0x1000, 0xffadf000 },
	{ 0x17421000, 0x1000, 0xffade000 },
};

#endif

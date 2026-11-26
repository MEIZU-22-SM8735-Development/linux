// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/iopoll.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#include "iris_core.h"
#include "iris_instance.h"
#include "iris_vpu_common.h"
#include "iris_vpu_register_defines.h"

#define AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL	(AON_BASE_OFFS + 0x2C)
#define AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS	(AON_BASE_OFFS + 0x30)

#define CTRL_INIT				(CPU_CS_BASE_OFFS + 0x48)
#define CTRL_STATUS				(CPU_CS_BASE_OFFS + 0x4C)

#define CTRL_INIT_IDLE_MSG_BMSK			0x40000000
/* CTRL_STATUS bits, from the vendor's hfi_ctrl_status_type */
#define CTRL_STATUS_READY			BIT(0)
#define CTRL_ERROR_STATUS__M			0xfe
#define CTRL_STATUS_PC_READY			0x100

#define QTBL_INFO				(CPU_CS_BASE_OFFS + 0x50)
#define QTBL_ENABLE				BIT(0)

#define QTBL_ADDR				(CPU_CS_BASE_OFFS + 0x54)
#define CPU_CS_SCIACMDARG3			(CPU_CS_BASE_OFFS + 0x58)
#define SFR_ADDR				(CPU_CS_BASE_OFFS + 0x5C)
#define UC_REGION_ADDR				(CPU_CS_BASE_OFFS + 0x64)
#define UC_REGION_SIZE				(CPU_CS_BASE_OFFS + 0x68)
#define MMAP_ADDR				(CPU_CS_BASE_OFFS + 0x60)

/*
 * The wrapper reports whether the video hardware currently holds power in
 * WRAPPER_CORE_POWER_STATUS bit 1.  The vendor's iris33 sequences use it to
 * skip the idle handshakes when the firmware already collapsed the hardware.
 */
bool iris_vpu_hw_power_collapsed(struct iris_core *core)
{
	u32 value = readl(core->reg_base + WRAPPER_CORE_POWER_STATUS);

	return !(value & CORE_POWER_STATUS_ON);
}

static void iris_vpu_interrupt_init(struct iris_core *core)
{
	u32 mask_val;

	mask_val = readl(core->reg_base + WRAPPER_INTR_MASK);
	mask_val &= ~(WRAPPER_INTR_MASK_A2HWD_BMSK |
		      WRAPPER_INTR_MASK_A2HCPU_BMSK);
	writel(mask_val, core->reg_base + WRAPPER_INTR_MASK);
}

static void iris_vpu_setup_ucregion_memory_map(struct iris_core *core)
{
	const struct iris_platform_data *pd = core->iris_platform_data;
	const struct vpu_ops *vpu_ops = pd->vpu_ops;
	u32 queue_size, value;
	u32 i;

	/* Iris hardware requires 4K queue alignment */
	queue_size = ALIGN(sizeof(struct iris_hfi_queue_table_header) +
		(IFACEQ_QUEUE_SIZE * IFACEQ_NUMQ), SZ_4K);

	value = (u32)core->iface_q_table_daddr;
	writel(value, core->reg_base + UC_REGION_ADDR);

	/* Iris hardware requires 1M queue alignment */
	value = ALIGN(SFR_SIZE + queue_size, SZ_1M);
	writel(value, core->reg_base + UC_REGION_SIZE);

	value = (u32)core->iface_q_table_daddr;
	writel(value, core->reg_base + QTBL_ADDR);

	writel(QTBL_ENABLE, core->reg_base + QTBL_INFO);

	/*
	 * No HFI mmap buffer is allocated. The fixed firmware MMIO windows
	 * are mapped at probe and described by DEVICE_REGION_ADDR/SIZE below.
	 */
	writel(0x0, core->reg_base + MMAP_ADDR);

	if (core->sfr_daddr) {
		value = (u32)core->sfr_daddr + core->iris_firmware_data->core_arch;
		writel(value, core->reg_base + SFR_ADDR);
	}

	/*
	 * The firmware reaches the AON registers, the protocol fence block and
	 * the qtimer through device addresses.  Program the union of the
	 * platform's device regions, as the vendor does before CTRL_INIT.
	 */
	if (pd->dev_region_tbl && pd->dev_region_tbl_size) {
		u32 min_dev = U32_MAX, max_dev = 0;

		for (i = 0; i < pd->dev_region_tbl_size; i++) {
			min_dev = min(min_dev, pd->dev_region_tbl[i].dev);
			max_dev = max(max_dev, pd->dev_region_tbl[i].dev +
					     pd->dev_region_tbl[i].size);
		}

		if (max_dev) {
			writel(min_dev, core->reg_base + DEVICE_REGION_ADDR);
			writel(max_dev - min_dev, core->reg_base + DEVICE_REGION_SIZE);
		}
	}

	if (vpu_ops->program_bootup_registers)
		vpu_ops->program_bootup_registers(core);
}

/*
 * Dump what the firmware and the interconnect left behind on a system error:
 * the SFR buffer carries the firmware's failure reason, and the NoC error
 * logger names the offending master and address.  The logger lives in the MVS0
 * domain, so it can only be read while the hardware holds power; both are
 * read-only and cleared afterwards.
 */
void iris_vpu_dump_fw_error(struct iris_core *core)
{
	static const u32 noc_regs[] = {
		NOC_ERL_MAINCTL,
		NOC_ERL_ERRLOG0_LOW, NOC_ERL_ERRLOG0_HIGH,
		NOC_ERL_ERRLOG1_LOW, NOC_ERL_ERRLOG1_HIGH,
		NOC_ERL_ERRLOG2_LOW, NOC_ERL_ERRLOG2_HIGH,
		NOC_ERL_ERRLOG3_LOW, NOC_ERL_ERRLOG3_HIGH,
	};
	const u32 *sfr;
	u32 i, val;

	/*
	 * Only while the hardware holds power: a late system error can arrive
	 * after the recovery powered the controller down.  core->state is not a
	 * substitute, since the watchdog marks the core IRIS_CORE_ERROR before
	 * this runs, with the hardware still powered.
	 */
	if (!READ_ONCE(core->hw_powered))
		return;

	if (core->sfr_vaddr) {
		sfr = core->sfr_vaddr;
		dev_err(core->dev, "SFR: %*phN\n", 64, sfr);
	}

	if (!core->iris_platform_data->power_ctrl_handshake)
		return;

	if (iris_vpu_hw_power_collapsed(core)) {
		dev_err(core->dev, "video hardware is powered down, NoC error log unavailable\n");
		return;
	}

	for (i = 0; i < ARRAY_SIZE(noc_regs); i++) {
		val = readl(core->reg_base + noc_regs[i]);
		dev_err(core->dev, "NOC ERL %#07x = %#010x\n", noc_regs[i], val);
	}

	writel(NOC_ERL_ERRCLR_CLEAR, core->reg_base + NOC_ERL_ERRCLR);
}

int iris_vpu_boot_firmware(struct iris_core *core)
{
	u32 err_mask = core->iris_platform_data->ctrl_status_err_mask;
	u32 ctrl_init = BIT(0), ctrl_status = 0, count = 0, max_tries = 1000;

	iris_vpu_setup_ucregion_memory_map(core);

	writel(ctrl_init, core->reg_base + CTRL_INIT);
	writel(0x1, core->reg_base + CPU_CS_SCIACMDARG3);

	/*
	 * Wait for the firmware to report that it booted.  The status register
	 * carries the error bits in the same word, so a non-zero read is not a
	 * success: the vendor's __boot_firmware_iris33() fails on any of the
	 * error bits and only accepts CTRL_STATUS_READY.  Platforms that do not
	 * describe their error bits keep the original "any non-zero status"
	 * behaviour.
	 */
	while (count < max_tries) {
		ctrl_status = readl(core->reg_base + CTRL_STATUS);

		if (!err_mask) {
			if ((ctrl_status & CTRL_ERROR_STATUS__M) == 0x4) {
				dev_err(core->dev, "invalid setting for uc_region\n");
				break;
			}

			if (ctrl_status)
				break;
		} else {
			if (ctrl_status & err_mask) {
				dev_err(core->dev, "firmware boot failed, ctrl status %#x\n",
					ctrl_status);
				return -EINVAL;
			}

			if (ctrl_status & CTRL_STATUS_READY)
				break;
		}

		usleep_range(50, 100);
		count++;
	}

	if (count >= max_tries) {
		dev_err(core->dev, "error booting up iris firmware, ctrl status %#x\n",
			ctrl_status);
		return -ETIME;
	}

	writel(HOST2XTENSA_INTR_ENABLE, core->reg_base + CPU_CS_H2XSOFTINTEN);
	writel(0x0, core->reg_base + CPU_CS_X2RPMH);

	return 0;
}

void iris_vpu_raise_interrupt(struct iris_core *core)
{
	writel(1 << CPU_IC_SOFTINT_H2A_SHFT, core->reg_base + CPU_IC_SOFTINT);
}

void iris_vpu_clear_interrupt(struct iris_core *core)
{
	u32 intr_status, mask;

	intr_status = readl(core->reg_base + WRAPPER_INTR_STATUS);
	mask = (WRAPPER_INTR_STATUS_A2H_BMSK |
		WRAPPER_INTR_STATUS_A2HWD_BMSK |
		CTRL_INIT_IDLE_MSG_BMSK);

	if (intr_status & mask)
		core->intr_status |= intr_status;

	writel(CLEAR_XTENSA2HOST_INTR, core->reg_base + CPU_CS_A2HSOFTINTCLR);
}

int iris_vpu_watchdog(struct iris_core *core, u32 intr_status)
{
	if (intr_status & WRAPPER_INTR_STATUS_A2HWD_BMSK) {
		dev_err(core->dev, "received watchdog interrupt\n");
		return -ETIME;
	}

	return 0;
}

int iris_vpu_prepare_pc(struct iris_core *core)
{
	u32 wfi_status, idle_status, pc_ready;
	u32 ctrl_status, val = 0;
	int ret;

	ctrl_status = readl(core->reg_base + CTRL_STATUS);
	pc_ready = ctrl_status & CTRL_STATUS_PC_READY;
	idle_status = ctrl_status & BIT(30);
	if (pc_ready)
		return 0;

	wfi_status = readl(core->reg_base + WRAPPER_TZ_CPU_STATUS);
	wfi_status &= BIT(0);
	if (!wfi_status || !idle_status)
		goto skip_power_off;

	ret = core->hfi_sys_ops->sys_pc_prep(core);
	if (ret)
		goto skip_power_off;

	ret = readl_poll_timeout(core->reg_base + CTRL_STATUS, val,
				 val & CTRL_STATUS_PC_READY, 250, 2500);
	if (ret)
		goto skip_power_off;

	ret = readl_poll_timeout(core->reg_base + WRAPPER_TZ_CPU_STATUS,
				 val, val & BIT(0), 250, 2500);
	if (ret)
		goto skip_power_off;

	return 0;

skip_power_off:
	ctrl_status = readl(core->reg_base + CTRL_STATUS);
	wfi_status = readl(core->reg_base + WRAPPER_TZ_CPU_STATUS);
	wfi_status &= BIT(0);
	dev_err(core->dev, "skip power collapse, wfi=%#x, idle=%#x, pcr=%#x, ctrl=%#x)\n",
		wfi_status, idle_status, pc_ready, ctrl_status);

	return -EAGAIN;
}

int iris_vpu_power_off_controller(struct iris_core *core)
{
	u32 val = 0;
	int ret;

	writel(MSK_SIGNAL_FROM_TENSILICA | MSK_CORE_POWER_ON, core->reg_base + CPU_CS_X2RPMH);

	if (!core->iris_platform_data->no_aon) {
		writel(REQ_POWER_DOWN_PREP, core->reg_base + AON_WRAPPER_MVP_NOC_LPI_CONTROL);

		ret = readl_poll_timeout(core->reg_base + AON_WRAPPER_MVP_NOC_LPI_STATUS,
					 val, val & BIT(0), 200, 2000);
		if (ret)
			goto disable_power;
	}

	writel(REQ_POWER_DOWN_PREP, core->reg_base + WRAPPER_IRIS_CPU_NOC_LPI_CONTROL);

	ret = readl_poll_timeout(core->reg_base + WRAPPER_IRIS_CPU_NOC_LPI_STATUS,
				 val, val & BIT(0), 200, 2000);
	if (ret)
		goto disable_power;

	writel(0x0, core->reg_base + WRAPPER_DEBUG_BRIDGE_LPI_CONTROL);

	ret = readl_poll_timeout(core->reg_base + WRAPPER_DEBUG_BRIDGE_LPI_STATUS,
				 val, val == 0, 200, 2000);
	if (ret)
		goto disable_power;

	writel(CTL_AXI_CLK_HALT | CTL_CLK_HALT,
	       core->reg_base + WRAPPER_TZ_CTL_AXI_CLOCK_CONFIG);
	writel(RESET_HIGH, core->reg_base + WRAPPER_TZ_QNS4PDXFIFO_RESET);
	writel(0x0, core->reg_base + WRAPPER_TZ_QNS4PDXFIFO_RESET);
	writel(0x0, core->reg_base + WRAPPER_TZ_CTL_AXI_CLOCK_CONFIG);

disable_power:
	iris_disable_unprepare_clock(core, IRIS_AHB_CLK);
	iris_disable_unprepare_clock(core, IRIS_CTRL_CLK);
	iris_disable_unprepare_clock(core, IRIS_AXI_CLK);
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);

	return 0;
}

void iris_vpu_power_off_hw(struct iris_core *core)
{
	struct device *hw_pd = core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN];
	int ret;

	/*
	 * Always clear the hardware power-control mode, even when the hardware
	 * already collapsed: leaving the trigger armed against a powered-off
	 * domain is the unstable configuration described on video_cc_mvs0_gdsc.
	 * The GDSC_ON poll inside gdsc_set_hwmode() then cannot complete and this
	 * returns -ETIMEDOUT, which is expected and self-healing: the next
	 * power-up takes the domain back to software control while powered.
	 */
	ret = dev_pm_genpd_set_hwmode(hw_pd, false);
	if (ret && ret != -ETIMEDOUT)
		dev_err(core->dev, "failed to clear the vcodec GDSC hardware mode: %d\n",
			ret);

	iris_disable_power_domains(core, hw_pd);
	iris_disable_unprepare_clock(core, IRIS_BSE_HW_CLK);
	iris_disable_unprepare_clock(core, IRIS_HW_AHB_CLK);
	iris_disable_unprepare_clock(core, IRIS_HW_CLK);
}

void iris_vpu_power_off(struct iris_core *core)
{
	WRITE_ONCE(core->hw_powered, false);
	core->iris_platform_data->vpu_ops->power_off_hw(core);
	core->iris_platform_data->vpu_ops->power_off_controller(core);
	iris_unset_icc_bw(core);

	/*
	 * Drop the rail vote last: the vendor performs no rail/corner vote
	 * before its register teardown, and doing it first would move
	 * MMCX/MXC down while the VPU is still clocked and the display still
	 * holds those rails.
	 */
	iris_opp_set_rate(core->dev, 0);

	if (!iris_vpu_watchdog(core, core->intr_status))
		disable_irq_nosync(core->irq);
}

int iris_vpu_power_on_controller(struct iris_core *core)
{
	const struct iris_platform_data *pd = core->iris_platform_data;
	u32 rst_tbl_size = pd->clk_rst_tbl_size;
	u32 off_rst_tbl_size = pd->power_off_rst_tbl_size;
	int ret;

	ret = iris_enable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);
	if (ret)
		return ret;

	/* Never start with the MVS0 core held in reset. */
	if (off_rst_tbl_size) {
		ret = reset_control_bulk_deassert(off_rst_tbl_size, core->power_off_resets);
		if (ret)
			goto err_disable_power;
	}

	if (pd->reset_hold_us && rst_tbl_size) {
		/*
		 * The vendor asserts AXI and MVS0C, waits ~1 ms and only then
		 * deasserts them; a back-to-back reset pulse is too short for
		 * the controller to latch it.
		 */
		reset_control_bulk_assert(rst_tbl_size, core->resets);
		usleep_range(pd->reset_hold_us, pd->reset_hold_us + 100);
		ret = reset_control_bulk_deassert(rst_tbl_size, core->resets);
	} else {
		ret = reset_control_bulk_reset(rst_tbl_size, core->resets);
	}
	if (ret)
		goto err_disable_power;

	ret = iris_prepare_enable_clock(core, IRIS_AXI_CLK);
	if (ret)
		goto err_disable_power;

	ret = iris_prepare_enable_clock(core, IRIS_CTRL_CLK);
	if (ret)
		goto err_disable_axi_clock;

	ret = iris_prepare_enable_clock(core, IRIS_AHB_CLK);
	if (ret && ret != -ENOENT)
		goto err_disable_ctrl_clock;

	return 0;

err_disable_ctrl_clock:
	iris_disable_unprepare_clock(core, IRIS_CTRL_CLK);
err_disable_axi_clock:
	iris_disable_unprepare_clock(core, IRIS_AXI_CLK);
err_disable_power:
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);

	return ret;
}

/*
 * Put the VPU wrapper in software power-control mode (the write half of the
 * vendor's __switch_gdsc_mode_iris33()).  The vendor writes the register and
 * moves on here, so the status is checked separately once the clocks run.
 */
void iris_vpu_set_power_ctrl_sw(struct iris_core *core)
{
	writel(0x0, core->reg_base + WRAPPER_CORE_POWER_CONTROL);
}

/* Best-effort check that the wrapper sees the video hardware powered. */
static void iris_vpu_check_power_ctrl(struct iris_core *core)
{
	u32 val = readl(core->reg_base + WRAPPER_CORE_POWER_STATUS);

	if (!(val & CORE_POWER_STATUS_ON))
		dev_warn(core->dev, "video hardware did not report powered\n");
}

/*
 * Take the vcodec GDSC back into software control: the domain keeps the mode of
 * the previous session, and while the hardware owns the power request the
 * wrapper handshake can never complete.  Only valid once the domain is powered,
 * because gdsc_set_hwmode() polls GDSC_ON.
 */
static int iris_vpu_gdsc_sw_ctrl(struct iris_core *core)
{
	struct device *pd_dev = core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN];
	int ret;

	ret = dev_pm_genpd_set_hwmode(pd_dev, false);
	if (ret)
		dev_err(core->dev, "failed to take the vcodec GDSC back to software control: %d\n",
			ret);

	return ret;
}

int iris_vpu_power_on_hw(struct iris_core *core)
{
	const struct iris_platform_data *pd = core->iris_platform_data;
	struct device *hw_pd = core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN];
	bool was_powered;
	int ret;

	/*
	 * The vendor clears the wrapper power-control register before the
	 * vcodec GDSC is turned on, so the hardware does not start its own
	 * power-down sequence while the domain comes up.
	 */
	if (pd->power_ctrl_handshake)
		iris_vpu_set_power_ctrl_sw(core);

	/*
	 * Sample the wrapper *before* the domain is enabled: afterwards it
	 * reports "powered" no matter what the previous session left behind.
	 * The wrapper lives in the controller domain, which is already up.
	 */
	was_powered = pd->power_ctrl_handshake && !iris_vpu_hw_power_collapsed(core);

	ret = iris_enable_power_domains(core, hw_pd);
	if (ret)
		return ret;

	/*
	 * Only now that the domain is powered: gdsc_set_hwmode() polls GDSC_ON and
	 * genpd commits its hw_mode cache only when that succeeds.  A swallowed
	 * timeout would leave the cache saying "HW mode", and the later hand-over
	 * to the firmware (iris_vpu_set_hwmode()) would then be skipped.
	 */
	if (pd->power_ctrl_handshake) {
		ret = iris_vpu_gdsc_sw_ctrl(core);
		if (ret)
			goto err_disable_power;
	}

	/*
	 * The vendor recovers from an interrupted session by power cycling the
	 * vcodec domain (gdsc_off/gdsc_on in its CORE_ERROR path): a domain still
	 * holding power carries the previous firmware's state.  Drop and re-take
	 * the reference so it really powers down in between.
	 */
	if (was_powered) {
		dev_dbg(core->dev, "video hardware was left powered, power cycling it\n");
		pm_runtime_put_sync(hw_pd);
		ret = iris_enable_power_domains(core, hw_pd);
		/*
		 * The put above already released the reference this function
		 * took: returning directly is deliberate, falling into
		 * err_disable_power would put it a second time.
		 */
		if (ret)
			return ret;
	}

	if (pd->power_ctrl_handshake)
		iris_vpu_set_power_ctrl_sw(core);

	ret = iris_prepare_enable_clock(core, IRIS_HW_CLK);
	if (ret)
		goto err_disable_power;

	ret = iris_prepare_enable_clock(core, IRIS_HW_AHB_CLK);
	if (ret && ret != -ENOENT)
		goto err_disable_hw_clock;

	ret = iris_prepare_enable_clock(core, IRIS_BSE_HW_CLK);
	if (ret && ret != -ENOENT)
		goto err_disable_hw_ahb_clock;

	/* Diagnostic only: a warning, not a reason to fail the power-up. */
	if (pd->power_ctrl_handshake)
		iris_vpu_check_power_ctrl(core);

	return 0;

err_disable_hw_ahb_clock:
	iris_disable_unprepare_clock(core, IRIS_HW_AHB_CLK);
err_disable_hw_clock:
	iris_disable_unprepare_clock(core, IRIS_HW_CLK);
err_disable_power:
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN]);

	return ret;
}

int iris_vpu_set_hwmode(struct iris_core *core)
{
	struct device *hw_pd = core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN];
	u32 value;
	int ret;

	ret = dev_pm_genpd_set_hwmode(hw_pd, true);
	if (ret || !core->iris_platform_data->power_ctrl_handshake)
		return ret;

	/* IRIS33-2P also has a power request in the VPU wrapper. */
	writel(CORE_POWER_CTRL_HW, core->reg_base + WRAPPER_CORE_POWER_CONTROL);
	ret = readl_poll_timeout(core->reg_base + WRAPPER_CORE_POWER_STATUS,
				 value, !(value & CORE_POWER_STATUS_ON), 200, 2000);
	if (ret)
		dev_warn(core->dev, "video wrapper handoff timed out (status %#x)\n", value);

	return 0;
}

int iris_vpu_switch_to_hwmode(struct iris_core *core)
{
	return core->iris_platform_data->vpu_ops->set_hwmode(core);
}

int iris_vpu35_vpu4x_power_off_controller(struct iris_core *core)
{
	u32 clk_rst_tbl_size = core->iris_platform_data->clk_rst_tbl_size;
	bool handshake_done, handshake_busy;
	u32 count = 0, val = 0;
	int ret;

	writel(MSK_SIGNAL_FROM_TENSILICA | MSK_CORE_POWER_ON, core->reg_base + CPU_CS_X2RPMH);

	writel(REQ_POWER_DOWN_PREP, core->reg_base + WRAPPER_IRIS_CPU_NOC_LPI_CONTROL);

	ret = readl_poll_timeout(core->reg_base + WRAPPER_IRIS_CPU_NOC_LPI_STATUS,
				 val, val & BIT(0), 200, 2000);
	if (ret)
		goto disable_power;

	writel(0, core->reg_base + WRAPPER_IRIS_CPU_NOC_LPI_CONTROL);

	/* Retry up to 1000 times as recommended by hardware documentation */
	do {
		/* set MNoC to low power */
		writel(REQ_POWER_DOWN_PREP, core->reg_base +
		       AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL);
		usleep_range(10, 20);
		val = readl(core->reg_base + AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS);

		handshake_done = val & NOC_LPI_STATUS_DONE;
		handshake_busy = val & (NOC_LPI_STATUS_DENY | NOC_LPI_STATUS_ACTIVE);

		if (handshake_done || !handshake_busy)
			break;

		writel(0, core->reg_base + AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL);
		usleep_range(10, 20);

	} while (++count < 1000);

	if (!handshake_done && handshake_busy)
		dev_err(core->dev, "LPI handshake timeout\n");

	ret = readl_poll_timeout(core->reg_base + AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS,
				 val, val & BIT(0), 200, 2000);
	if (ret)
		goto disable_power;

	writel(0, core->reg_base + AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL);

	writel(0, core->reg_base + WRAPPER_DEBUG_BRIDGE_LPI_CONTROL);

	readl_poll_timeout(core->reg_base + WRAPPER_DEBUG_BRIDGE_LPI_STATUS,
			   val, val == 0, 200, 2000);

disable_power:
	iris_disable_unprepare_clock(core, IRIS_CTRL_CLK);
	iris_disable_unprepare_clock(core, IRIS_CTRL_FREERUN_CLK);
	iris_disable_unprepare_clock(core, IRIS_AXI1_CLK);

	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);

	reset_control_bulk_reset(clk_rst_tbl_size, core->resets);

	return 0;
}

int iris_vpu35_vpu4x_power_on_controller(struct iris_core *core)
{
	int ret;

	ret = iris_enable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);
	if (ret)
		return ret;

	ret = iris_prepare_enable_clock(core, IRIS_AXI1_CLK);
	if (ret)
		goto err_disable_power;

	ret = iris_prepare_enable_clock(core, IRIS_CTRL_FREERUN_CLK);
	if (ret)
		goto err_disable_axi1_clk;

	ret = iris_prepare_enable_clock(core, IRIS_CTRL_CLK);
	if (ret)
		goto err_disable_ctrl_free_clk;

	return 0;

err_disable_ctrl_free_clk:
	iris_disable_unprepare_clock(core, IRIS_CTRL_FREERUN_CLK);
err_disable_axi1_clk:
	iris_disable_unprepare_clock(core, IRIS_AXI1_CLK);
err_disable_power:
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);

	return ret;
}

void iris_vpu35_vpu4x_program_bootup_registers(struct iris_core *core)
{
	writel(0x1, core->reg_base + WRAPPER_IRIS_VCODEC_VPU_WRAPPER_SPARE_0);
}

u64 iris_vpu3x_vpu4x_calculate_frequency(struct iris_inst *inst, size_t data_size)
{
	struct platform_inst_caps *caps = inst->core->iris_platform_data->inst_caps;
	struct v4l2_format *inp_f = inst->fmt_src;
	u32 height, width, mbs_per_second, mbpf;
	u64 fw_cycles, fw_vpp_cycles;
	u64 vsp_cycles, vpp_cycles;
	u32 fps = inst->frame_rate;

	width = max(inp_f->fmt.pix_mp.width, inst->crop.width);
	height = max(inp_f->fmt.pix_mp.height, inst->crop.height);

	mbpf = NUM_MBS_PER_FRAME(height, width);
	mbs_per_second = mbpf * fps;

	fw_cycles = fps * caps->mb_cycles_fw;
	fw_vpp_cycles = fps * caps->mb_cycles_fw_vpp;

	vpp_cycles = mult_frac(mbs_per_second, caps->mb_cycles_vpp, (u32)inst->fw_caps[PIPE].value);
	/* 21 / 20 is minimum overhead factor */
	vpp_cycles += max(div_u64(vpp_cycles, 20), fw_vpp_cycles);

	/* 1.059 is multi-pipe overhead */
	if (inst->fw_caps[PIPE].value > 1)
		vpp_cycles += div_u64(vpp_cycles * 59, 1000);

	/* 1.05 is VPP FW overhead */
	if (inst->fw_caps[STAGE].value == STAGE_2)
		vpp_cycles += div_u64(vpp_cycles * 5, 100);

	vsp_cycles = fps * data_size * 8;
	vsp_cycles = div_u64(vsp_cycles, 2);
	/* VSP FW overhead 1.05 */
	vsp_cycles = div_u64(vsp_cycles * 21, 20);

	if (inst->fw_caps[STAGE].value == STAGE_1)
		vsp_cycles = vsp_cycles * 3;

	return max3(vpp_cycles, vsp_cycles, fw_cycles);
}

int iris_vpu_power_on(struct iris_core *core)
{
	u64 freq;
	int ret;

	ret = iris_set_icc_bw(core, INT_MAX);
	if (ret)
		goto err;

	ret = core->iris_platform_data->vpu_ops->power_on_controller(core);
	if (ret)
		goto err_unvote_icc;

	ret = core->iris_platform_data->vpu_ops->power_on_hw(core);
	if (ret)
		goto err_power_off_controller;

	freq = core->power.clk_freq ? core->power.clk_freq : U32_MAX;

	/*
	 * Warn instead of ignoring: on platforms whose clock source cannot be
	 * reprogrammed before the hardware clock runs, a failure here leaves the
	 * VPU at the wrong frequency while everything else looks healthy.
	 */
	ret = iris_opp_set_rate(core->dev, (unsigned long)freq);
	if (ret)
		dev_warn(core->dev, "failed to set the video clock rate: %d\n", ret);

	iris_vpu_set_preset_registers(core);

	iris_vpu_interrupt_init(core);
	core->intr_status = 0;
	enable_irq(core->irq);
	WRITE_ONCE(core->hw_powered, true);

	return 0;

err_power_off_controller:
	/*
	 * Undo exactly what power_on_controller() enabled.  On IRIS33 that is
	 * only the clocks and the controller power domain: the vendor's full
	 * controller power-off drives the video NoC handshake, which must not be
	 * touched when the hardware was never brought up.  Other platforms keep
	 * calling power_off_controller(), the only place that releases the
	 * pm_runtime reference taken by iris_vpu_power_on_controller().
	 */
	if (core->iris_platform_data->power_ctrl_handshake) {
		iris_disable_unprepare_clock(core, IRIS_CTRL_CLK);
		iris_disable_unprepare_clock(core, IRIS_AXI_CLK);
		iris_disable_power_domains(core,
					   core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);
	} else {
		core->iris_platform_data->vpu_ops->power_off_controller(core);
	}
err_unvote_icc:
	iris_unset_icc_bw(core);
err:
	dev_err(core->dev, "power on failed\n");

	return ret;
}

void iris_vpu_set_preset_registers(struct iris_core *core)
{
	const struct iris_platform_data *pd = core->iris_platform_data;
	u32 i, val;

	/*
	 * Some platforms need more than the AHB2AXI bridge re-programmed after
	 * a power cycle; the vendor keeps that set per platform.
	 */
	if (pd->reg_preset_tbl && pd->reg_preset_tbl_size) {
		for (i = 0; i < pd->reg_preset_tbl_size; i++) {
			val = readl(core->reg_base + pd->reg_preset_tbl[i].reg);
			val &= ~pd->reg_preset_tbl[i].mask;
			val |= pd->reg_preset_tbl[i].value & pd->reg_preset_tbl[i].mask;
			writel(val, core->reg_base + pd->reg_preset_tbl[i].reg);
		}
		return;
	}

	writel(0x0, core->reg_base + 0xb0088);
}

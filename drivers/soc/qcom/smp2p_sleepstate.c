// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2021, The Linux Foundation. All rights reserved.
 */

#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/qcom/smem_state.h>
#include <linux/suspend.h>

/*
 * Handshake with the ADSP about the APSS sleep state.
 *
 * Outbound ("sleepstate" entry): bit 12 is the APSS-awake bit.  The vendor
 * module hard-codes the same bit, and the vendor tree passes 0 in the
 * smem-states specifier, so the bit number is a property of the protocol and
 * not of the DT.
 *
 * Inbound ("sleepstate_see" entry): bit 0.  The vendor node declares
 * "interrupts = <0 0>" against that entry and the driver looks the interrupt
 * up by name; the driver only uses it as a "remote processor is awake" wakeup
 * notification.
 */
#define SLEEPSTATE_AWAKE_BIT	12
#define SLEEPSTATE_WAKEUP_MS	200

struct qcom_smp2p_sleepstate {
	struct device *dev;
	struct qcom_smem_state *state;
	struct wakeup_source *ws;
	struct notifier_block pm_nb;
	unsigned int bit;
};

static int smp2p_sleepstate_pm_notify(struct notifier_block *nb,
				      unsigned long action, void *data)
{
	struct qcom_smp2p_sleepstate *ss =
		container_of(nb, struct qcom_smp2p_sleepstate, pm_nb);
	u32 mask = BIT(ss->bit);
	int ret;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		ret = qcom_smem_state_update_bits(ss->state, mask, 0);
		if (ret)
			dev_err(ss->dev, "failed to clear sleepstate bit %u: %d\n",
				ss->bit, ret);
		break;
	case PM_POST_SUSPEND:
		ret = qcom_smem_state_update_bits(ss->state, mask, mask);
		if (ret)
			dev_err(ss->dev, "failed to set sleepstate bit %u: %d\n",
				ss->bit, ret);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

static irqreturn_t smp2p_sleepstate_cb(int irq, void *data)
{
	struct qcom_smp2p_sleepstate *ss = data;

	/*
	 * The ADSP asserts this when it becomes busy again.  Report it as a
	 * wakeup event so an in-progress s2idle is aborted instead of being
	 * resumed silently; without it the APSS stays asleep until some other
	 * wake source fires and the remote processor's message is only
	 * delivered afterwards.
	 */
	pm_wakeup_ws_event(ss->ws, SLEEPSTATE_WAKEUP_MS, false);

	return IRQ_HANDLED;
}

static void smp2p_sleepstate_remove(struct platform_device *pdev)
{
	struct qcom_smp2p_sleepstate *ss = platform_get_drvdata(pdev);

	wakeup_source_unregister(ss->ws);
	unregister_pm_notifier(&ss->pm_nb);
	device_set_wakeup_capable(ss->dev, false);
}

static int smp2p_sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_smp2p_sleepstate *ss;
	int irq;
	int ret;

	ss = devm_kzalloc(dev, sizeof(*ss), GFP_KERNEL);
	if (!ss)
		return -ENOMEM;

	platform_set_drvdata(pdev, ss);
	ss->dev = dev;

	ss->state = devm_qcom_smem_state_get(dev, NULL, &ss->bit);
	if (IS_ERR(ss->state))
		return dev_err_probe(dev, PTR_ERR(ss->state),
				     "failed to get smem-states\n");

	if (ss->bit != SLEEPSTATE_AWAKE_BIT)
		dev_warn(dev, "unexpected sleepstate bit %u\n", ss->bit);

	if (ss->bit >= 32)
		return -EINVAL;

	ss->ws = wakeup_source_register(dev, "smp2p-sleepstate");
	if (!ss->ws)
		return -ENOMEM;

	/* Signal initial APPS-awake state before any suspend transition. */
	ret = qcom_smem_state_update_bits(ss->state, BIT(ss->bit), BIT(ss->bit));
	if (ret) {
		ret = dev_err_probe(dev, ret,
				    "failed to initialize sleepstate bit %u\n",
				    ss->bit);
		goto err_ws;
	}

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						smp2p_sleepstate_cb,
						IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING |
						IRQF_NO_SUSPEND |
						IRQF_ONESHOT,
						"smp2p_sleepstate", ss);
		if (ret) {
			ret = dev_err_probe(dev, ret,
					    "failed to request sleepstate irq\n");
			goto err_ws;
		}
	} else if (irq < 0 && irq != -ENXIO) {
		ret = irq;
		goto err_ws;
	}

	/*
	 * Let userspace decide whether an ADSP wakeup should abort a system
	 * suspend; the vendor tree leaves the same policy to its power HAL.
	 */
	device_set_wakeup_capable(dev, true);

	ss->pm_nb.notifier_call = smp2p_sleepstate_pm_notify;
	ss->pm_nb.priority = INT_MAX;
	ret = register_pm_notifier(&ss->pm_nb);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to register pm notifier\n");
		goto err_ws;
	}

	return 0;

err_ws:
	wakeup_source_unregister(ss->ws);
	return ret;
}

static const struct of_device_id smp2p_sleepstate_of_match[] = {
	{ .compatible = "qcom,smp2p-sleepstate" },
	{}
};
MODULE_DEVICE_TABLE(of, smp2p_sleepstate_of_match);

static struct platform_driver smp2p_sleepstate_driver = {
	.probe = smp2p_sleepstate_probe,
	.remove = smp2p_sleepstate_remove,
	.driver = {
		.name = "smp2p-sleepstate",
		.of_match_table = smp2p_sleepstate_of_match,
	},
};
module_platform_driver(smp2p_sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm Technologies, Inc. SMP2P sleepstate driver");
MODULE_LICENSE("GPL");

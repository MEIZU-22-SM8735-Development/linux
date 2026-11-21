// SPDX-License-Identifier: GPL-2.0-only
/*
 * PMIC5 LDO votes for the TUNA boards, through the existing RPMh API.
 * Protocol: Qualcomm rpmh-regulator.c (2024), VRM voltage/enable/mode words.
 * Board limits and resource names must come from the actual firmware DT.
 * Active-state votes only; there is no suspend support.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <soc/qcom/cmd-db.h>
#include <soc/qcom/rpmh.h>

#include <dt-bindings/regulator/qcom,rpmh-regulator.h>

struct tuna_boot_vreg {
	struct device *dev;
	struct regulator_desc desc;
	struct regulator_dev *rdev;
	struct list_head list;
	u32 address;
	int voltage;
	int enabled;
};

struct tuna_boot_pmic {
	struct list_head vregs;
};

static int tuna_vreg_write(struct tuna_boot_vreg *vreg, u32 offset, u32 value)
{
	struct tcs_cmd cmd = {
		.addr = vreg->address + offset,
		.data = value,
		.wait = true,
	};

	return rpmh_write(vreg->dev, RPMH_ACTIVE_ONLY_STATE, &cmd, 1);
}

static int tuna_vreg_cache_state(struct tuna_boot_vreg *vreg,
				 enum rpmh_state state, u32 offset, u32 value)
{
	struct tcs_cmd cmd = {
		.addr = vreg->address + offset,
		.data = value,
		.wait = true,
	};

	return rpmh_write_async(vreg->dev, state, &cmd, 1);
}

static int tuna_vreg_set_voltage(struct regulator_dev *rdev, int min_uV,
				 int max_uV, unsigned int *selector)
{
	struct tuna_boot_vreg *vreg = rdev_get_drvdata(rdev);
	int mv = DIV_ROUND_UP(min_uV, 1000);
	int ret;

	if (mv * 1000 > max_uV)
		return -EINVAL;
	ret = tuna_vreg_write(vreg, 0, mv);
	if (!ret)
		vreg->voltage = mv * 1000;
	return ret;
}

static int tuna_vreg_get_voltage(struct regulator_dev *rdev)
{
	struct tuna_boot_vreg *vreg = rdev_get_drvdata(rdev);

	return vreg->voltage;
}

static int tuna_vreg_enable(struct regulator_dev *rdev)
{
	struct tuna_boot_vreg *vreg = rdev_get_drvdata(rdev);
	int ret;

	/* PMIC5 LDO high-power mode, as used by the downstream PMIC5 map. */
	ret = tuna_vreg_write(vreg, 8, 7);
	if (ret)
		return ret;
	ret = tuna_vreg_write(vreg, 4, 1);
	if (!ret) {
		vreg->enabled = 1;
		ret = tuna_vreg_cache_state(vreg, RPMH_SLEEP_STATE, 4, 1);
	}
	return ret;
}

static int tuna_vreg_disable(struct regulator_dev *rdev)
{
	struct tuna_boot_vreg *vreg = rdev_get_drvdata(rdev);
	int ret = tuna_vreg_write(vreg, 4, 0);

	if (!ret) {
		vreg->enabled = 0;
		ret = tuna_vreg_cache_state(vreg, RPMH_SLEEP_STATE, 4, 0);
	}
	return ret;
}

static int tuna_vreg_is_enabled(struct regulator_dev *rdev)
{
	struct tuna_boot_vreg *vreg = rdev_get_drvdata(rdev);

	return vreg->enabled;
}

static int tuna_vreg_map_pmic_mode(unsigned int mode)
{
	switch (mode) {
	case REGULATOR_MODE_STANDBY:
		return 3;
	case REGULATOR_MODE_IDLE:
		return 4;
	case REGULATOR_MODE_NORMAL:
		return 7;
	default:
		return -EINVAL;
	}
}

static unsigned int tuna_vreg_of_map_mode(unsigned int rpmh_mode)
{
	switch (rpmh_mode) {
	case RPMH_REGULATOR_MODE_HPM:
		return REGULATOR_MODE_NORMAL;
	case RPMH_REGULATOR_MODE_LPM:
		return REGULATOR_MODE_IDLE;
	case RPMH_REGULATOR_MODE_RET:
		return REGULATOR_MODE_STANDBY;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static const struct regulator_ops tuna_vreg_ops = {
	.set_voltage = tuna_vreg_set_voltage,
	.get_voltage = tuna_vreg_get_voltage,
	.enable = tuna_vreg_enable,
	.disable = tuna_vreg_disable,
	.is_enabled = tuna_vreg_is_enabled,
};

static int tuna_boot_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tuna_boot_pmic *pmic;
	unsigned int id = 0;
	int ret;

	ret = cmd_db_ready();
	if (ret)
		return dev_err_probe(dev, ret, "Command DB not ready\n");

	pmic = devm_kzalloc(dev, sizeof(*pmic), GFP_KERNEL);
	if (!pmic)
		return -ENOMEM;
	INIT_LIST_HEAD(&pmic->vregs);
	platform_set_drvdata(pdev, pmic);

	for_each_available_child_of_node_scoped(dev->of_node, child) {
		struct regulator_config config = { .dev = dev, .of_node = child };
		struct regulator_dev *rdev;
		struct regulator_init_data *init_data;
		struct tuna_boot_vreg *vreg;
		const char *resource;

		ret = of_property_read_string(child, "qcom,resource-name", &resource);
		if (ret)
			return ret;
		if (strncmp(resource, "ldo", 3))
			return dev_err_probe(dev, -EINVAL, "Only PMIC5 LDOs supported\n");
		vreg = devm_kzalloc(dev, sizeof(*vreg), GFP_KERNEL);
		if (!vreg)
			return -ENOMEM;
		vreg->dev = dev;
		vreg->address = cmd_db_read_addr(resource);
		if (!vreg->address)
			return dev_err_probe(dev, -ENODEV, "Missing resource %s\n", resource);
		if (cmd_db_read_slave_id(resource) != CMD_DB_HW_VRM)
			return dev_err_probe(dev, -EINVAL, "Resource %s is not VRM\n", resource);
		/* No readable voltage register: ask the core to initialize it. */
		vreg->voltage = -ENOTRECOVERABLE;
		vreg->enabled = -EINVAL;
		vreg->desc.name = resource;
		vreg->desc.id = id++;
		vreg->desc.owner = THIS_MODULE;
		vreg->desc.type = REGULATOR_VOLTAGE;
		vreg->desc.ops = &tuna_vreg_ops;
		vreg->desc.of_map_mode = tuna_vreg_of_map_mode;
		vreg->desc.continuous_voltage_range = true;
		config.driver_data = vreg;
		init_data = of_get_regulator_init_data(dev, child, &vreg->desc);
		if (!init_data || init_data->constraints.min_uV <= 0 ||
		    init_data->constraints.max_uV < init_data->constraints.min_uV)
			return dev_err_probe(dev, -EINVAL, "Missing limits for %s\n", resource);
		init_data->constraints.apply_uV = true;
		config.init_data = init_data;
		rdev = devm_regulator_register(dev, &vreg->desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "Register %s\n", resource);
		vreg->rdev = rdev;
		list_add_tail(&vreg->list, &pmic->vregs);
	}
	return 0;
}

static int tuna_boot_regulator_set_suspend_state(struct tuna_boot_pmic *pmic,
						 bool suspend)
{
	struct tuna_boot_vreg *vreg;
	int ret;

	list_for_each_entry(vreg, &pmic->vregs, list) {
		const struct regulator_state *rstate;
		int wake_en, sleep_en, sleep_pmic;

		if (!vreg->rdev || !vreg->rdev->constraints ||
		    !vreg->rdev->constraints->initial_state)
			continue;

		rstate = &vreg->rdev->constraints->state_mem;

		if ((rstate->enabled == DISABLE_IN_SUSPEND ||
		     rstate->enabled == ENABLE_IN_SUSPEND) &&
		    vreg->enabled != -EINVAL) {
			wake_en = vreg->enabled > 0 ? 1 : 0;
			sleep_en = (rstate->enabled == ENABLE_IN_SUSPEND) ? 1 : 0;
			if (suspend) {
				ret = tuna_vreg_cache_state(vreg,
						RPMH_WAKE_ONLY_STATE, 4,
						wake_en);
				if (ret)
					return ret;
				ret = tuna_vreg_cache_state(vreg,
						RPMH_SLEEP_STATE, 4,
						sleep_en);
				if (ret)
					return ret;
			} else {
				ret = tuna_vreg_cache_state(vreg,
						RPMH_SLEEP_STATE, 4,
						wake_en);
				if (ret)
					return ret;
			}
		}

		if (rstate->mode > 0) {
			sleep_pmic = tuna_vreg_map_pmic_mode(rstate->mode);
			if (sleep_pmic >= 0 && sleep_pmic != 7) {
				if (suspend) {
					ret = tuna_vreg_cache_state(vreg,
						RPMH_WAKE_ONLY_STATE, 8, 7);
					if (ret)
						return ret;
					ret = tuna_vreg_cache_state(vreg,
						RPMH_SLEEP_STATE, 8,
						sleep_pmic);
					if (ret)
						return ret;
				} else {
					ret = tuna_vreg_cache_state(vreg,
						RPMH_SLEEP_STATE, 8, 7);
					if (ret)
						return ret;
				}
			}
		}
	}

	return 0;
}

static int tuna_boot_regulator_suspend_late(struct device *dev)
{
	struct tuna_boot_pmic *pmic = dev_get_drvdata(dev);

	return tuna_boot_regulator_set_suspend_state(pmic, true);
}

static int tuna_boot_regulator_resume_early(struct device *dev)
{
	struct tuna_boot_pmic *pmic = dev_get_drvdata(dev);

	return tuna_boot_regulator_set_suspend_state(pmic, false);
}

static const struct dev_pm_ops tuna_boot_regulator_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(tuna_boot_regulator_suspend_late,
				     tuna_boot_regulator_resume_early)
};

static const struct of_device_id tuna_boot_regulator_match[] = {
	{ .compatible = "qcom,tuna-boot-regulators" },
	{ }
};
MODULE_DEVICE_TABLE(of, tuna_boot_regulator_match);

static struct platform_driver tuna_boot_regulator_driver = {
	.probe = tuna_boot_regulator_probe,
	.driver = {
		.name = "qcom-tuna-boot-regulator",
		.of_match_table = tuna_boot_regulator_match,
		.pm = &tuna_boot_regulator_pm_ops,
	},
};
module_platform_driver(tuna_boot_regulator_driver);
MODULE_DESCRIPTION("Experimental TUNA boot-time RPMh LDO votes");
MODULE_LICENSE("GPL");

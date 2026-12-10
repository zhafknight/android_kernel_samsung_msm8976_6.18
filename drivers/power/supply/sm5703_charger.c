// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5703 Battery Charger Driver
 *
 * Ported from stock 3.10 drivers/battery/sm5703_charger.c
 * Copyright (C) 2016 Siliconmitus Technology Corp.
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/extcon.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mfd/sm5703.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/workqueue.h>

#define SM5703_VBUSLIMIT_MIN_UA		100000
#define SM5703_VBUSLIMIT_MAX_UA		2100000
#define SM5703_VBUSLIMIT_STEP_UA	50000

#define SM5703_FASTCHG_MIN_UA		100000
#define SM5703_FASTCHG_MAX_UA		2500000
#define SM5703_FASTCHG_STEP_UA		50000

#define SM5703_BATREG_MIN_UV		4120000
#define SM5703_BATREG_MAX_UV		4430000
#define SM5703_BATREG_STEP_UV		10000

#define SM5703_TOPOFF_MIN_UA		100000
#define SM5703_TOPOFF_MAX_UA		475000
#define SM5703_TOPOFF_STEP_UA		25000

#define SM5703_AICLTH_MIN_UV		4300000
#define SM5703_AICLTH_MAX_UV		4900000
#define SM5703_AICLTH_STEP_UV		100000

#define SM5703_DEFAULT_FLOAT_UV		4350000
#define SM5703_DEFAULT_AICL_UV		4300000
#define SM5703_DEFAULT_TERM_UA		300000
#define SM5703_DEFAULT_SDP_IN_UA	500000
#define SM5703_DEFAULT_SDP_CHG_UA	500000
#define SM5703_DEFAULT_CDP_IN_UA	1000000
#define SM5703_DEFAULT_CDP_CHG_UA	1200000
#define SM5703_DEFAULT_DCP_IN_UA	1750000
#define SM5703_DEFAULT_DCP_CHG_UA	2100000
#define SM5703_SLOW_CHG_LIMIT_UA	999000

struct sm5703_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct gpio_desc *chgen_gpio;
	struct extcon_dev *edev;
	struct notifier_block extcon_nb;
	struct work_struct extcon_work;
	struct regulator_dev *otg_rdev;
	struct mutex lock;

	/* DT configuration */
	bool autostop;
	bool autoset;
	bool aicl_enable;
	bool dualpath;
	u32 aicl_threshold_uv;
	u32 float_voltage_uv;
	u32 term_current_ua;
	u32 sdp_input_ua;
	u32 sdp_chg_ua;
	u32 cdp_input_ua;
	u32 cdp_chg_ua;
	u32 dcp_input_ua;
	u32 dcp_chg_ua;

	/* Runtime state */
	enum power_supply_usb_type usb_type;
	int input_limit_ua;
	int chg_current_ua;
	bool is_charging;
	bool full_charged;
	bool otg_enabled;
	bool usb_host;
};

static char *sm5703_charger_supplied_to[] = {
	"battery",
};

static int sm5703_set_input_current_limit(struct sm5703_charger *chg, int ua)
{
	unsigned int val;
	int ret;

	ua = clamp(ua, SM5703_VBUSLIMIT_MIN_UA, SM5703_VBUSLIMIT_MAX_UA);
	val = (ua - SM5703_VBUSLIMIT_MIN_UA) / SM5703_VBUSLIMIT_STEP_UA;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_VBUSCNTL,
				 SM5703_VBUSLIMIT_MASK, val);
	if (!ret)
		chg->input_limit_ua = SM5703_VBUSLIMIT_MIN_UA +
				      val * SM5703_VBUSLIMIT_STEP_UA;

	return ret;
}

static int sm5703_get_input_current_limit(struct sm5703_charger *chg, int *ua)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chg->regmap, SM5703_REG_VBUSCNTL, &val);
	if (ret)
		return ret;

	val &= SM5703_VBUSLIMIT_MASK;
	*ua = SM5703_VBUSLIMIT_MIN_UA + val * SM5703_VBUSLIMIT_STEP_UA;
	return 0;
}

static int sm5703_set_fast_charge_current(struct sm5703_charger *chg, int ua)
{
	unsigned int val;
	int ret;

	ua = clamp(ua, SM5703_FASTCHG_MIN_UA, SM5703_FASTCHG_MAX_UA);
	val = (ua - SM5703_FASTCHG_MIN_UA) / SM5703_FASTCHG_STEP_UA;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL2,
				 SM5703_FASTCHG_MASK, val);
	if (!ret)
		chg->chg_current_ua = SM5703_FASTCHG_MIN_UA +
				      val * SM5703_FASTCHG_STEP_UA;

	return ret;
}

static int sm5703_get_fast_charge_current(struct sm5703_charger *chg, int *ua)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chg->regmap, SM5703_REG_CHGCNTL2, &val);
	if (ret)
		return ret;

	val &= SM5703_FASTCHG_MASK;
	*ua = SM5703_FASTCHG_MIN_UA + val * SM5703_FASTCHG_STEP_UA;
	return 0;
}

static int sm5703_set_regulation_voltage(struct sm5703_charger *chg, int uv)
{
	unsigned int val;
	int ret;

	uv = clamp(uv, SM5703_BATREG_MIN_UV, SM5703_BATREG_MAX_UV);
	val = (uv - SM5703_BATREG_MIN_UV) / SM5703_BATREG_STEP_UV;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL3,
				 SM5703_BATREG_MASK, val);
	if (!ret)
		chg->float_voltage_uv = SM5703_BATREG_MIN_UV +
					val * SM5703_BATREG_STEP_UV;

	return ret;
}

static int sm5703_get_regulation_voltage(struct sm5703_charger *chg, int *uv)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chg->regmap, SM5703_REG_CHGCNTL3, &val);
	if (ret)
		return ret;

	val &= SM5703_BATREG_MASK;
	*uv = SM5703_BATREG_MIN_UV + val * SM5703_BATREG_STEP_UV;
	return 0;
}

static int sm5703_set_term_current(struct sm5703_charger *chg, int ua)
{
	unsigned int val;
	int ret;

	ua = clamp(ua, SM5703_TOPOFF_MIN_UA, SM5703_TOPOFF_MAX_UA);
	val = (ua - SM5703_TOPOFF_MIN_UA) / SM5703_TOPOFF_STEP_UA;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL4,
				 SM5703_TOPOFF_MASK,
				 val << SM5703_TOPOFF_SHIFT);
	if (!ret)
		chg->term_current_ua = SM5703_TOPOFF_MIN_UA +
				       val * SM5703_TOPOFF_STEP_UA;

	return ret;
}

static int sm5703_get_term_current(struct sm5703_charger *chg, int *ua)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chg->regmap, SM5703_REG_CHGCNTL4, &val);
	if (ret)
		return ret;

	val = (val & SM5703_TOPOFF_MASK) >> SM5703_TOPOFF_SHIFT;
	*ua = SM5703_TOPOFF_MIN_UA + val * SM5703_TOPOFF_STEP_UA;
	return 0;
}

static int sm5703_set_aicl_threshold(struct sm5703_charger *chg, int uv)
{
	unsigned int val;

	uv = clamp(uv, SM5703_AICLTH_MIN_UV, SM5703_AICLTH_MAX_UV);
	val = (uv - SM5703_AICLTH_MIN_UV) / SM5703_AICLTH_STEP_UV;

	return regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL5,
				  SM5703_AICLTH_MASK, val);
}

static int sm5703_set_otg_mode_locked(struct sm5703_charger *chg, bool enable)
{
	int ret;

	if (enable) {
		if (chg->chgen_gpio)
			gpiod_set_value_cansleep(chg->chgen_gpio, 0);
		chg->is_charging = false;
		chg->full_charged = false;

		ret = regmap_update_bits(chg->regmap, SM5703_REG_FLEDCNTL6,
					 SM5703_BSTOUT_MASK, SM5703_BSTOUT_5P0);
		if (ret)
			return ret;

		ret = regmap_update_bits(chg->regmap, SM5703_REG_CNTL,
					 SM5703_OPERATION_MODE_MASK,
					 SM5703_OPERATION_MODE_USB_OTG);
		if (ret)
			return ret;

		chg->otg_enabled = true;
	} else {
		ret = regmap_update_bits(chg->regmap, SM5703_REG_FLEDCNTL6,
					 SM5703_BSTOUT_MASK, SM5703_BSTOUT_4P5);
		if (ret)
			return ret;

		ret = regmap_update_bits(chg->regmap, SM5703_REG_CNTL,
					 SM5703_OPERATION_MODE_MASK,
					 SM5703_OPERATION_MODE_CHG_ON);
		if (ret)
			return ret;

		chg->otg_enabled = false;
	}

	dev_info(chg->dev, "OTG boost %s\n", enable ? "enabled" : "disabled");
	return 0;
}

static int sm5703_set_charging_locked(struct sm5703_charger *chg, bool enable)
{
	unsigned int status2;
	int ret = 0;

	if (enable) {
		if (chg->otg_enabled)
			return 0;

		ret = regmap_update_bits(chg->regmap, SM5703_REG_CNTL,
					 SM5703_OPERATION_MODE_MASK,
					 SM5703_OPERATION_MODE_CHG_ON);
		if (ret)
			return ret;

		/* chgen_gpio is active-low (nCHGEN): logical 1 enables charging */
		if (chg->chgen_gpio)
			gpiod_set_value_cansleep(chg->chgen_gpio, 1);

		chg->is_charging = true;
	} else {
		chg->full_charged = false;
		chg->is_charging = false;

		if (chg->chgen_gpio)
			gpiod_set_value_cansleep(chg->chgen_gpio, 0);

		/*
		 * DUALPATH: if battery is absent while charging is turned off,
		 * place the SM5703 into suspend mode.
		 */
		if (chg->dualpath && !chg->otg_enabled &&
		    !regmap_read(chg->regmap, SM5703_REG_STATUS2, &status2) &&
		    (status2 & SM5703_STATUS2_NOBAT)) {
			ret = regmap_update_bits(chg->regmap, SM5703_REG_CNTL,
						 SM5703_OPERATION_MODE_MASK,
						 SM5703_OPERATION_MODE_SUSPEND);
		}
	}

	return ret;
}

static int sm5703_get_online(struct sm5703_charger *chg, int *online)
{
	unsigned int status5;
	int ret;

	if (chg->otg_enabled || chg->usb_host) {
		*online = 0;
		return 0;
	}

	if (chg->edev && chg->usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN) {
		*online = 0;
		return 0;
	}

	ret = regmap_read(chg->regmap, SM5703_REG_STATUS5, &status5);
	if (ret)
		return ret;

	*online = !!(status5 & SM5703_STATUS5_VBUSOK);
	return 0;
}

static int sm5703_get_status(struct sm5703_charger *chg, int *status)
{
	unsigned int status1, status3, status5;
	bool chg_pin_en = true;
	int ret;

	mutex_lock(&chg->lock);

	if (chg->otg_enabled || chg->usb_host) {
		if (!regmap_read(chg->regmap, SM5703_REG_STATUS1, &status1) &&
		    (status1 & SM5703_STATUS1_OTGFAIL)) {
			dev_warn(chg->dev, "OTG overcurrent detected\n");
			sm5703_set_otg_mode_locked(chg, false);
		}
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		mutex_unlock(&chg->lock);
		return 0;
	}

	if (chg->edev && chg->usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		mutex_unlock(&chg->lock);
		return 0;
	}

	ret = regmap_read(chg->regmap, SM5703_REG_STATUS3, &status3);
	if (ret)
		goto out_unlock;

	ret = regmap_read(chg->regmap, SM5703_REG_STATUS5, &status5);
	if (ret)
		goto out_unlock;

	if (chg->chgen_gpio)
		chg_pin_en = gpiod_get_value_cansleep(chg->chgen_gpio) > 0;

	if (((status3 & SM5703_STATUS3_DONE) ||
	     (status3 & SM5703_STATUS3_TOPOFF)) &&
	    (status5 & SM5703_STATUS5_VBUSOK)) {
		chg->full_charged = true;
		*status = POWER_SUPPLY_STATUS_FULL;
	} else if (status3 & SM5703_STATUS3_CHGON) {
		*status = POWER_SUPPLY_STATUS_CHARGING;
	} else if (!(status5 & SM5703_STATUS5_VBUSOK) || !chg_pin_en) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	} else {
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	}

out_unlock:
	mutex_unlock(&chg->lock);
	return ret;
}

static int sm5703_get_health(struct sm5703_charger *chg, int *health)
{
	unsigned int status3, status5;
	int ret;

	mutex_lock(&chg->lock);

	ret = regmap_read(chg->regmap, SM5703_REG_STATUS5, &status5);
	if (ret) {
		*health = POWER_SUPPLY_HEALTH_UNKNOWN;
		goto out_unlock;
	}

	if (status5 & SM5703_STATUS5_VBUSOK)
		*health = POWER_SUPPLY_HEALTH_GOOD;
	else if (status5 & SM5703_STATUS5_VBUSOVP)
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (status5 & SM5703_STATUS5_VBUSUVLO)
		*health = POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	else
		*health = POWER_SUPPLY_HEALTH_UNKNOWN;

	/* Recover from fake DONE latch when nCHGEN was toggled off */
	if (*health == POWER_SUPPLY_HEALTH_GOOD && chg->is_charging &&
	    chg->chgen_gpio &&
	    !regmap_read(chg->regmap, SM5703_REG_STATUS3, &status3) &&
	    (status3 & SM5703_STATUS3_DONE) &&
	    gpiod_get_value_cansleep(chg->chgen_gpio) == 0) {
		dev_info(chg->dev, "Re-enabling charger from fake DONE state\n");
		gpiod_set_value_cansleep(chg->chgen_gpio, 1);
	}

out_unlock:
	mutex_unlock(&chg->lock);
	return ret;
}

static int sm5703_get_charge_type(struct sm5703_charger *chg, int *charge_type)
{
	int online = 0;

	sm5703_get_online(chg, &online);
	if (!chg->is_charging || !online || chg->otg_enabled)
		*charge_type = POWER_SUPPLY_CHARGE_TYPE_NONE;
	else if (chg->input_limit_ua <= SM5703_SLOW_CHG_LIMIT_UA)
		*charge_type = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
	else
		*charge_type = POWER_SUPPLY_CHARGE_TYPE_FAST;

	return 0;
}

static enum power_supply_property sm5703_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int sm5703_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct sm5703_charger *chg = power_supply_get_drvdata(psy);
	unsigned int status2;
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = sm5703_get_online(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = sm5703_get_status(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = sm5703_get_charge_type(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = sm5703_get_health(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(chg->regmap, SM5703_REG_STATUS2, &status2);
		if (!ret)
			val->intval = !(status2 & SM5703_STATUS2_NOBAT);
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = chg->usb_type;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = sm5703_get_input_current_limit(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sm5703_get_fast_charge_current(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = SM5703_FASTCHG_MAX_UA;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = sm5703_get_regulation_voltage(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = SM5703_BATREG_MAX_UV;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = sm5703_get_term_current(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "SM5703";
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Silicon Mitus";
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int sm5703_charger_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct sm5703_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	mutex_lock(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sm5703_set_input_current_limit(chg, val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sm5703_set_fast_charge_current(chg, val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = sm5703_set_regulation_voltage(chg, val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = sm5703_set_term_current(chg, val->intval);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&chg->lock);

	if (!ret)
		power_supply_changed(chg->psy);

	return ret;
}

static int sm5703_charger_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static const struct power_supply_desc sm5703_charger_desc = {
	.name = "sm5703-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.properties = sm5703_charger_props,
	.num_properties = ARRAY_SIZE(sm5703_charger_props),
	.get_property = sm5703_charger_get_property,
	.set_property = sm5703_charger_set_property,
	.property_is_writeable = sm5703_charger_property_is_writeable,
};

#if IS_ENABLED(CONFIG_REGULATOR)
static int sm5703_otg_vbus_enable(struct regulator_dev *rdev)
{
	struct sm5703_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	ret = sm5703_set_otg_mode_locked(chg, true);
	mutex_unlock(&chg->lock);

	if (!ret && chg->psy)
		power_supply_changed(chg->psy);

	return ret;
}

static int sm5703_otg_vbus_disable(struct regulator_dev *rdev)
{
	struct sm5703_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	ret = sm5703_set_otg_mode_locked(chg, false);
	if (!ret && !chg->usb_host &&
	    chg->usb_type != POWER_SUPPLY_USB_TYPE_UNKNOWN)
		sm5703_set_charging_locked(chg, true);
	mutex_unlock(&chg->lock);

	if (!ret && chg->psy)
		power_supply_changed(chg->psy);

	return ret;
}

static int sm5703_otg_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct sm5703_charger *chg = rdev_get_drvdata(rdev);
	unsigned int cntl;
	int ret;

	ret = regmap_read(chg->regmap, SM5703_REG_CNTL, &cntl);
	if (ret)
		return ret;

	return (cntl & SM5703_OPERATION_MODE_MASK) ==
	       SM5703_OPERATION_MODE_USB_OTG;
}

static const struct regulator_ops sm5703_otg_vbus_ops = {
	.enable = sm5703_otg_vbus_enable,
	.disable = sm5703_otg_vbus_disable,
	.is_enabled = sm5703_otg_vbus_is_enabled,
};

static const struct regulator_desc sm5703_otg_vbus_desc = {
	.name = "sm5703-otg-vbus",
	.of_match = of_match_ptr("otg-vbus"),
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.ops = &sm5703_otg_vbus_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static int sm5703_register_otg_regulator(struct sm5703_charger *chg)
{
	struct regulator_config cfg = {};
	struct device_node *np;

	np = of_get_child_by_name(chg->dev->of_node, "otg-vbus");
	if (!np)
		return 0;
	of_node_put(np);

	cfg.dev = chg->dev;
	cfg.driver_data = chg;
	cfg.regmap = chg->regmap;

	chg->otg_rdev = devm_regulator_register(chg->dev,
						&sm5703_otg_vbus_desc, &cfg);
	if (IS_ERR(chg->otg_rdev))
		return dev_err_probe(chg->dev, PTR_ERR(chg->otg_rdev),
				     "Failed to register OTG VBUS regulator\n");

	return 0;
}
#else
static int sm5703_register_otg_regulator(struct sm5703_charger *chg)
{
	return 0;
}
#endif

static void sm5703_charger_extcon_work(struct work_struct *work)
{
	struct sm5703_charger *chg =
		container_of(work, struct sm5703_charger, extcon_work);
	struct extcon_dev *edev = chg->edev;
	int input_ua = chg->sdp_input_ua;
	int fast_ua = chg->sdp_chg_ua;
	bool enable_chg = false;
	bool usb_host = false;
	enum power_supply_usb_type usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	if (extcon_get_state(edev, EXTCON_USB_HOST) > 0) {
		usb_host = true;
	} else if (extcon_get_state(edev, EXTCON_CHG_USB_DCP) > 0) {
		usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		input_ua = chg->dcp_input_ua;
		fast_ua = chg->dcp_chg_ua;
		enable_chg = true;
	} else if (extcon_get_state(edev, EXTCON_CHG_USB_CDP) > 0) {
		usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		input_ua = chg->cdp_input_ua;
		fast_ua = chg->cdp_chg_ua;
		enable_chg = true;
	} else if (extcon_get_state(edev, EXTCON_CHG_USB_SDP) > 0 ||
		   extcon_get_state(edev, EXTCON_USB) > 0) {
		usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		input_ua = chg->sdp_input_ua;
		fast_ua = chg->sdp_chg_ua;
		enable_chg = true;
	}

	mutex_lock(&chg->lock);

	chg->usb_host = usb_host;
	chg->usb_type = usb_type;

	if (usb_host) {
		sm5703_set_charging_locked(chg, false);
		/*
		 * If no OTG VBUS regulator consumer is wired, drive boost
		 * directly from the charger driver on USB_HOST attach.
		 */
		if (!chg->otg_rdev)
			sm5703_set_otg_mode_locked(chg, true);
	} else {
		if (!chg->otg_rdev && chg->otg_enabled)
			sm5703_set_otg_mode_locked(chg, false);

		sm5703_set_input_current_limit(chg, input_ua);
		sm5703_set_regulation_voltage(chg, chg->float_voltage_uv);
		if (enable_chg) {
			sm5703_set_fast_charge_current(chg, fast_ua);
			sm5703_set_term_current(chg, chg->term_current_ua);
		}
		sm5703_set_charging_locked(chg, enable_chg);
	}

	mutex_unlock(&chg->lock);

	dev_info(chg->dev, "cable update: host=%d usb_type=%d in=%duA chg=%duA\n",
		 usb_host, usb_type, input_ua, enable_chg ? fast_ua : 0);

	power_supply_changed(chg->psy);
}

static int sm5703_charger_extcon_notifier(struct notifier_block *nb,
					  unsigned long event, void *param)
{
	struct sm5703_charger *chg =
		container_of(nb, struct sm5703_charger, extcon_nb);

	schedule_work(&chg->extcon_work);

	return NOTIFY_OK;
}

static irqreturn_t sm5703_done_irq(int irq, void *data)
{
	struct sm5703_charger *chg = data;

	mutex_lock(&chg->lock);
	chg->full_charged = true;
	if (chg->chgen_gpio) {
		gpiod_set_value_cansleep(chg->chgen_gpio, 0);
		msleep(10);
	}
	mutex_unlock(&chg->lock);

	dev_info(chg->dev, "Charging done\n");
	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t sm5703_topoff_irq(int irq, void *data)
{
	struct sm5703_charger *chg = data;

	mutex_lock(&chg->lock);
	chg->full_charged = true;
	mutex_unlock(&chg->lock);

	dev_info(chg->dev, "Charging top-off reached\n");
	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t sm5703_otgfail_irq(int irq, void *data)
{
	struct sm5703_charger *chg = data;
	unsigned int status1;

	if (!regmap_read(chg->regmap, SM5703_REG_STATUS1, &status1) &&
	    (status1 & SM5703_STATUS1_OTGFAIL)) {
		dev_warn(chg->dev, "OTG overcurrent fault, disabling boost\n");
		mutex_lock(&chg->lock);
		sm5703_set_otg_mode_locked(chg, false);
		mutex_unlock(&chg->lock);

#if IS_ENABLED(CONFIG_REGULATOR)
		if (chg->otg_rdev)
			regulator_notifier_call_chain(chg->otg_rdev,
						      REGULATOR_EVENT_OVER_CURRENT,
						      NULL);
#endif
		power_supply_changed(chg->psy);
	}

	return IRQ_HANDLED;
}

static irqreturn_t sm5703_aicl_irq(int irq, void *data)
{
	struct sm5703_charger *chg = data;

	dev_info(chg->dev, "AICL event detected\n");
	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t sm5703_nobat_irq(int irq, void *data)
{
	struct sm5703_charger *chg = data;

	dev_warn(chg->dev, "Battery absent interrupt\n");
	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static int sm5703_charger_hw_init(struct sm5703_charger *chg)
{
	int ret;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL4,
				 SM5703_AUTOSTOP_MASK,
				 chg->autostop ? SM5703_AUTOSTOP_MASK : 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CNTL,
				 SM5703_AUTOSET_MASK,
				 chg->autoset ? SM5703_AUTOSET_MASK : 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL5,
				 SM5703_AICLEN_MASK,
				 chg->aicl_enable ? SM5703_AICLEN_MASK : 0);
	if (ret)
		return ret;

	ret = sm5703_set_aicl_threshold(chg, chg->aicl_threshold_uv);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL6,
				 SM5703_FREQSEL_MASK,
				 SM5703_FREQSEL_1P5MHZ << SM5703_FREQSEL_SHIFT);
	if (ret)
		return ret;

	ret = sm5703_set_term_current(chg, chg->term_current_ua);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_CHGCNTL5,
				 SM5703_TOPOFF_TIMER_MASK,
				 SM5703_TOPOFF_TIMER_45M <<
				 SM5703_TOPOFF_TIMER_SHIFT);
	if (ret)
		return ret;

	ret = sm5703_set_regulation_voltage(chg, chg->float_voltage_uv);
	if (ret)
		return ret;

	/* Set OTG boost current limit to 1.2 A and Q3 limit to 1x */
	ret = regmap_update_bits(chg->regmap, SM5703_REG_OTGCURRENTCNTL,
				 SM5703_OTGCURRENT_MASK,
				 SM5703_OTGCURRENT_1P2A);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, SM5703_REG_Q3LIMITCNTL,
				 SM5703_BST_IQ3LIMIT_MASK,
				 SM5703_BST_IQ3LIMIT_1X <<
				 SM5703_BST_IQ3LIMIT_SHIFT);
	if (ret)
		return ret;

	sm5703_get_input_current_limit(chg, &chg->input_limit_ua);
	sm5703_get_fast_charge_current(chg, &chg->chg_current_ua);

	return 0;
}

static void sm5703_charger_parse_dt(struct sm5703_charger *chg)
{
	struct device *dev = chg->dev;

	chg->autostop = true;
	chg->autoset = true;
	chg->aicl_enable = true;
	chg->dualpath = device_property_read_bool(dev, "siliconmitus,dualpath");

	if (device_property_read_bool(dev, "siliconmitus,disable-autostop"))
		chg->autostop = false;
	if (device_property_read_bool(dev, "siliconmitus,disable-autoset"))
		chg->autoset = false;
	if (device_property_read_bool(dev, "siliconmitus,disable-aicl"))
		chg->aicl_enable = false;

	chg->aicl_threshold_uv = SM5703_DEFAULT_AICL_UV;
	device_property_read_u32(dev, "siliconmitus,aicl-threshold-uv",
				 &chg->aicl_threshold_uv);

	chg->float_voltage_uv = SM5703_DEFAULT_FLOAT_UV;
	device_property_read_u32(dev, "siliconmitus,float-voltage-uv",
				 &chg->float_voltage_uv);

	chg->term_current_ua = SM5703_DEFAULT_TERM_UA;
	device_property_read_u32(dev, "siliconmitus,term-current-ua",
				 &chg->term_current_ua);

	chg->sdp_input_ua = SM5703_DEFAULT_SDP_IN_UA;
	device_property_read_u32(dev, "siliconmitus,sdp-input-limit-ua",
				 &chg->sdp_input_ua);

	chg->sdp_chg_ua = SM5703_DEFAULT_SDP_CHG_UA;
	device_property_read_u32(dev, "siliconmitus,sdp-charge-current-ua",
				 &chg->sdp_chg_ua);

	chg->cdp_input_ua = SM5703_DEFAULT_CDP_IN_UA;
	device_property_read_u32(dev, "siliconmitus,cdp-input-limit-ua",
				 &chg->cdp_input_ua);

	chg->cdp_chg_ua = SM5703_DEFAULT_CDP_CHG_UA;
	device_property_read_u32(dev, "siliconmitus,cdp-charge-current-ua",
				 &chg->cdp_chg_ua);

	chg->dcp_input_ua = SM5703_DEFAULT_DCP_IN_UA;
	device_property_read_u32(dev, "siliconmitus,dcp-input-limit-ua",
				 &chg->dcp_input_ua);

	chg->dcp_chg_ua = SM5703_DEFAULT_DCP_CHG_UA;
	device_property_read_u32(dev, "siliconmitus,dcp-charge-current-ua",
				 &chg->dcp_chg_ua);
}

static int sm5703_request_named_irq(struct platform_device *pdev,
				    const char *name,
				    irq_handler_t handler,
				    struct sm5703_charger *chg)
{
	int irq, ret;

	irq = platform_get_irq_byname_optional(pdev, name);
	if (irq <= 0)
		return 0;

	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, handler,
					IRQF_ONESHOT, name, chg);
	if (ret)
		dev_err(&pdev->dev, "Failed to request IRQ %s (%d): %d\n",
			name, irq, ret);

	return ret;
}

static int sm5703_charger_probe(struct platform_device *pdev)
{
	struct power_supply_config psy_cfg = {};
	struct sm5703_charger *chg;
	int ret;

	chg = devm_kzalloc(&pdev->dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = &pdev->dev;
	chg->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chg->regmap)
		return -ENODEV;

	mutex_init(&chg->lock);
	platform_set_drvdata(pdev, chg);

	sm5703_charger_parse_dt(chg);

	chg->chgen_gpio = devm_gpiod_get_optional(chg->dev, "chgen",
						  GPIOD_ASIS);
	if (IS_ERR(chg->chgen_gpio))
		return dev_err_probe(chg->dev, PTR_ERR(chg->chgen_gpio),
				     "Failed to request chgen GPIO\n");
	if (chg->chgen_gpio && gpiod_get_direction(chg->chgen_gpio) != 0)
		gpiod_direction_output(chg->chgen_gpio,
				       gpiod_get_value_cansleep(chg->chgen_gpio));

	if (device_property_present(chg->dev, "extcon")) {
		chg->edev = extcon_get_edev_by_phandle(chg->dev, 0);
		if (IS_ERR(chg->edev))
			return dev_err_probe(chg->dev, PTR_ERR(chg->edev),
					     "Failed to get extcon device\n");
	}

	ret = sm5703_charger_hw_init(chg);
	if (ret)
		return dev_err_probe(chg->dev, ret,
				     "Failed to initialize SM5703 charger\n");

	ret = sm5703_register_otg_regulator(chg);
	if (ret)
		return ret;

	psy_cfg.fwnode = dev_fwnode(chg->dev);
	psy_cfg.drv_data = chg;
	psy_cfg.supplied_to = sm5703_charger_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(sm5703_charger_supplied_to);

	chg->psy = devm_power_supply_register(chg->dev, &sm5703_charger_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(chg->dev, PTR_ERR(chg->psy),
				     "Failed to register charger power supply\n");

	ret = sm5703_request_named_irq(pdev, "done", sm5703_done_irq, chg);
	if (ret)
		return ret;
	ret = sm5703_request_named_irq(pdev, "topoff", sm5703_topoff_irq, chg);
	if (ret)
		return ret;
	ret = sm5703_request_named_irq(pdev, "otgfail", sm5703_otgfail_irq, chg);
	if (ret)
		return ret;
	ret = sm5703_request_named_irq(pdev, "aicl", sm5703_aicl_irq, chg);
	if (ret)
		return ret;
	ret = sm5703_request_named_irq(pdev, "nobat", sm5703_nobat_irq, chg);
	if (ret)
		return ret;

	if (chg->edev) {
		ret = devm_work_autocancel(chg->dev, &chg->extcon_work,
					   sm5703_charger_extcon_work);
		if (ret)
			return ret;

		chg->extcon_nb.notifier_call = sm5703_charger_extcon_notifier;
		ret = devm_extcon_register_notifier_all(chg->dev, chg->edev,
							&chg->extcon_nb);
		if (ret)
			return dev_err_probe(chg->dev, ret,
					     "Failed to register extcon notifier\n");

		schedule_work(&chg->extcon_work);
	}

	dev_info(chg->dev, "SM5703 charger probed (float=%duV, dcp=%duA/%duA)\n",
		 chg->float_voltage_uv, chg->dcp_input_ua, chg->dcp_chg_ua);

	return 0;
}

static const struct platform_device_id sm5703_charger_id[] = {
	{ "sm5703-charger" },
	{ }
};
MODULE_DEVICE_TABLE(platform, sm5703_charger_id);

static const struct of_device_id sm5703_charger_of_match[] = {
	{ .compatible = "siliconmitus,sm5703-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5703_charger_of_match);

static struct platform_driver sm5703_charger_driver = {
	.driver = {
		.name = "sm5703-charger",
		.of_match_table = sm5703_charger_of_match,
	},
	.probe = sm5703_charger_probe,
	.id_table = sm5703_charger_id,
};
module_platform_driver(sm5703_charger_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5703 battery charger driver");
MODULE_LICENSE("GPL");

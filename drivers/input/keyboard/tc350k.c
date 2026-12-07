// SPDX-License-Identifier: GPL-2.0-only
/*
 * Coreriver TC350K/TC300K capacitive touchkey driver
 *
 * Ported from Samsung MSM8976 3.10 kernel (drivers/input/keyboard/tc350k.c)
 * to Linux 6.18.
 *
 * Copyright (C) 2013 Samsung Electronics Co. Ltd
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm.h>
#include <linux/sec_sysfs.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define TC350K_NAME			"tc350k"

/* Samsung Android keylayout (sec_touchkey.kl) expects 254 -> APP_SWITCH */
#ifndef KEY_RECENT
#define KEY_RECENT			254
#endif

/* TSK IC variants */
#define TC300K_TSK_IC			0x00
#define TC350K_TSK_IC			0x01

/* Common registers */
#define TC350K_REG_KEYCODE		0x00
#define TC350K_REG_FWVER		0x01
#define TC350K_REG_MDVER		0x02
#define TC350K_REG_MODE			0x03
#define TC350K_REG_CHECKS_H		0x04
#define TC350K_REG_CHECKS_L		0x05
#define TC350K_REG_THRES_H		0x06
#define TC350K_REG_THRES_L		0x07

/* TC350K per-channel registers (Galaxy Tab S2) */
#define TC350K_1KEY			0x10	/* recent inner */
#define TC350K_2KEY			0x18	/* back inner */
#define TC350K_3KEY			0x20	/* recent outer */
#define TC350K_4KEY			0x28	/* back outer */

#define TC350K_THRES_DATA_OFFSET	0x00
#define TC350K_CH_PER_DATA_OFFSET	0x02
#define TC350K_CH_DIFF_DATA_OFFSET	0x04
#define TC350K_CH_RAW_DATA_OFFSET	0x06
#define TC350K_DATA_SIZE		2

/* Commands written to register 0x00 */
#define TC350K_CMD_ADDR			0x00
#define TC350K_CMD_LED_ON		0x10
#define TC350K_CMD_LED_OFF		0x20
#define TC350K_CMD_GLOVE_ON		0x30
#define TC350K_CMD_GLOVE_OFF		0x40
#define TC350K_CMD_FAC_ON		0x50
#define TC350K_CMD_FAC_OFF		0x60
#define TC350K_CMD_CAL_CHECKSUM		0x70
#define TC350K_CMD_DELAY_MS		50
#define TC350K_CHECKSUM_DELAY_MS	500

/* Firmware update status */
#define TK_UPDATE_PASS			0
#define TK_UPDATE_DOWN			1
#define TK_UPDATE_FAIL			2

/* ISP commands */
#define TC350K_ISP_CSYNC1		0xA3
#define TC350K_ISP_CSYNC2		0xAC
#define TC350K_ISP_CSYNC3		0xA5
#define TC350K_ISP_CCFG			0x92
#define TC350K_ISP_PRDATA		0x81
#define TC350K_ISP_PWDATA		0x83
#define TC350K_ISP_PECHIP		0x8A
#define TC350K_ISP_PEDISC		0xB0
#define TC350K_ISP_LDDATA		0xB2
#define TC350K_ISP_LDMODE		0xB8
#define TC350K_ISP_PCRST		0xB4

#define TSK_RELEASE			0x00
#define TSK_PRESS			0x01

struct tc350k_fw_image {
	u8 hdr_ver;
	u8 hdr_len;
	__le16 first_fw_ver;
	__le16 second_fw_ver;
	__le16 third_ver;
	__le32 fw_len;
	__le16 checksum;
	__le16 alignment_dummy;
	u8 data[];
} __packed;

struct tc350k_event_val {
	u16 bitmap;
	u8 status;
	unsigned int keycode;
	const char *keyname;
};

static const struct tc350k_event_val tc350k_ev_bitmap[] = {
	{ BIT(0), TSK_PRESS,   KEY_RECENT, "recent" },
	{ BIT(1), TSK_PRESS,   KEY_BACK,   "back"   },
	{ BIT(4), TSK_RELEASE, KEY_RECENT, "recent" },
	{ BIT(5), TSK_RELEASE, KEY_BACK,   "back"   },
};

static const struct tc350k_event_val tc350k_ev_legacy[] = {
	{ 0x01, TSK_PRESS,   KEY_BACK,   "back"   },
	{ 0x02, TSK_PRESS,   KEY_RECENT, "recent" },
	{ 0x09, TSK_RELEASE, KEY_BACK,   "back"   },
	{ 0x0A, TSK_RELEASE, KEY_RECENT, "recent" },
};

struct tc350k_data {
	struct i2c_client *client;
	struct input_dev *input_dev;
	struct device *sec_touchkey;
	struct led_classdev led_cdev;
	struct mutex lock;
	struct mutex lock_fac;

	struct gpio_desc *en_gpio;
	struct gpio_desc *sda_gpio;
	struct gpio_desc *scl_gpio;
	struct gpio_desc *sub_det_gpio;

	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_active;
	struct pinctrl_state *pins_suspend;

	const char *fw_name;
	u32 sensing_ch_num;
	u32 tsk_ic_num;
	bool use_bitmap;
	bool boot_on_ldo;
	bool i2c_gpio;

	const struct tc350k_event_val *events;
	unsigned int num_events;
	unsigned int key_num;

	u8 fw_ver;
	u8 fw_ver_bin;
	u8 fw_update_status;
	bool power_on;
	bool enabled;
	bool input_disabled;
	bool fw_downloading;
	bool glove_mode;
	bool factory_mode;
	bool led_on;
	bool led_registered;
	bool sec_link_created;

	struct drm_panel_follower panel_follower;
	struct work_struct resume_work;
	bool panel_follower_added;
	bool panel_off;
	bool sys_suspended;
};

static void tc350k_pinctrl_select(struct tc350k_data *data, bool active)
{
	struct pinctrl_state *state = active ? data->pins_active : data->pins_suspend;
	int ret;

	if (!data->pinctrl || IS_ERR_OR_NULL(state))
		return;

	ret = pinctrl_select_state(data->pinctrl, state);
	if (ret)
		dev_err(&data->client->dev, "failed to select pinctrl %s: %d\n",
			active ? "active" : "suspend", ret);
}

static void tc350k_power(struct tc350k_data *data, bool on)
{
	if (data->power_on == on)
		return;

	if (data->en_gpio)
		gpiod_set_value_cansleep(data->en_gpio, on ? 1 : 0);

	data->power_on = on;
}

static void tc350k_release_all_keys(struct tc350k_data *data)
{
	unsigned int i;

	if (!data->input_dev)
		return;

	for (i = 0; i < data->key_num; i++)
		input_report_key(data->input_dev, data->events[i].keycode, 0);
	input_sync(data->input_dev);
}

static void tc350k_reset(struct tc350k_data *data, bool release_keys)
{
	if (release_keys)
		tc350k_release_all_keys(data);

	tc350k_power(data, false);
	msleep(50);
	tc350k_power(data, true);
	msleep(200);
}

static int tc350k_get_fw_version(struct tc350k_data *data, bool probe)
{
	struct i2c_client *client = data->client;
	int retry = 3;
	int ret;

	if (!data->enabled || data->fw_downloading)
		return -EBUSY;

	ret = i2c_smbus_read_byte_data(client, TC350K_REG_FWVER);
	while (ret < 0 && retry--) {
		dev_err(&client->dev, "fw_ver read failed (%d), retry=%d\n",
			ret, retry);
		tc350k_reset(data, !probe);
		ret = i2c_smbus_read_byte_data(client, TC350K_REG_FWVER);
	}

	if (ret < 0) {
		data->fw_ver = 0;
		return ret;
	}

	data->fw_ver = (u8)ret;
	dev_info(&client->dev, "fw_ver: 0x%02x\n", data->fw_ver);
	return 0;
}

static int tc350k_set_led_state(struct tc350k_data *data, bool on)
{
	struct i2c_client *client = data->client;
	u8 cmd = on ? TC350K_CMD_LED_ON : TC350K_CMD_LED_OFF;
	int ret;

	data->led_on = on;
	if (!data->enabled || data->fw_downloading)
		return 0;

	ret = i2c_smbus_write_byte_data(client, TC350K_CMD_ADDR, cmd);
	if (ret < 0) {
		dev_err(&client->dev, "led %s cmd failed: %d\n",
			on ? "on" : "off", ret);
		return ret;
	}

	msleep(TC350K_CMD_DELAY_MS);
	return 0;
}

/* 9-bit bit-banged ISP programming helpers (only when SDA/SCL GPIOs are owned) */
static void tc350k_isp_send_9bit(struct tc350k_data *data, u8 val)
{
	int i;

	gpiod_direction_output(data->scl_gpio, 1);
	ndelay(20);
	gpiod_direction_output(data->sda_gpio, 0);
	ndelay(20);
	gpiod_direction_output(data->scl_gpio, 0);
	ndelay(20);

	for (i = 0; i < 8; i++) {
		gpiod_direction_output(data->scl_gpio, 1);
		ndelay(20);
		gpiod_direction_output(data->sda_gpio, (val >> i) & 0x01);
		ndelay(20);
		gpiod_direction_output(data->scl_gpio, 0);
		ndelay(20);
	}

	gpiod_direction_output(data->sda_gpio, 0);
}

static u8 tc350k_isp_wait_9bit(struct tc350k_data *data)
{
	u8 out = 0;
	int i;

	gpiod_direction_input(data->sda_gpio);
	gpiod_get_value(data->sda_gpio);
	ndelay(10);
	gpiod_direction_output(data->scl_gpio, 1);
	ndelay(40);
	gpiod_direction_output(data->scl_gpio, 0);
	ndelay(20);

	for (i = 0; i < 8; i++) {
		gpiod_direction_output(data->scl_gpio, 1);
		ndelay(20);
		if (gpiod_get_value(data->sda_gpio))
			out |= BIT(i);
		ndelay(20);
		gpiod_direction_output(data->scl_gpio, 0);
		ndelay(20);
	}

	gpiod_direction_output(data->sda_gpio, 0);
	return out;
}

static void tc350k_isp_load(struct tc350k_data *data, u8 val)
{
	tc350k_isp_send_9bit(data, TC350K_ISP_LDDATA);
	udelay(1);
	tc350k_isp_send_9bit(data, val);
	udelay(1);
}

static void tc350k_isp_step(struct tc350k_data *data, u8 val)
{
	tc350k_isp_send_9bit(data, TC350K_ISP_CCFG);
	udelay(1);
	tc350k_isp_send_9bit(data, val);
	udelay(2);
}

static void tc350k_isp_setpc(struct tc350k_data *data, u16 addr)
{
	u8 buf[4] = { 0x02, addr >> 8, addr & 0xff, 0x00 };
	int i;

	for (i = 0; i < ARRAY_SIZE(buf); i++)
		tc350k_isp_step(data, buf[i]);
}

static void tc350k_isp_reset(struct tc350k_data *data, bool start)
{
	if (start) {
		gpiod_direction_output(data->scl_gpio, 0);
		gpiod_direction_output(data->sda_gpio, 0);
		tc350k_power(data, false);
		msleep(100);
		tc350k_power(data, true);
		usleep_range(5000, 6000);
	} else {
		tc350k_power(data, false);
		msleep(100);
		tc350k_power(data, true);
		msleep(200);
		gpiod_direction_input(data->sda_gpio);
		gpiod_direction_input(data->scl_gpio);
	}
}

static int tc350k_isp_erase_fw(struct tc350k_data *data)
{
	static const u8 cfg_seq[] = { 0x75, 0xFC, 0xAC, 0x75, 0xFC, 0x35, 0x00 };
	u8 state;
	int i;

	tc350k_isp_reset(data, true);

	tc350k_isp_send_9bit(data, TC350K_ISP_CSYNC1);
	udelay(9);
	tc350k_isp_send_9bit(data, TC350K_ISP_CSYNC2);
	udelay(9);
	tc350k_isp_send_9bit(data, TC350K_ISP_CSYNC3);
	usleep_range(150, 160);

	state = tc350k_isp_wait_9bit(data);
	if (state != 0x01) {
		dev_err(&data->client->dev, "ISP enable error: 0x%02x\n", state);
		return -EIO;
	}

	for (i = 0; i < ARRAY_SIZE(cfg_seq); i++)
		tc350k_isp_step(data, cfg_seq[i]);

	tc350k_isp_send_9bit(data, TC350K_ISP_PCRST);
	udelay(1);
	tc350k_isp_send_9bit(data, TC350K_ISP_PECHIP);
	usleep_range(15000, 15500);

	for (i = 0; i < 100; i++) {
		udelay(2);
		tc350k_isp_send_9bit(data, TC350K_ISP_CSYNC3);
		udelay(1);
		state = tc350k_isp_wait_9bit(data);
		if ((state & 0x04) == 0)
			return 0;
	}

	dev_err(&data->client->dev, "ISP erase timed out\n");
	return -ETIMEDOUT;
}

static int tc350k_isp_write_and_verify(struct tc350k_data *data,
				       const struct tc350k_fw_image *img)
{
	u32 fw_len = le32_to_cpu(img->fw_len);
	u16 addr;

	tc350k_isp_setpc(data, 0);
	tc350k_isp_load(data, TC350K_ISP_PWDATA);
	tc350k_isp_send_9bit(data, TC350K_ISP_LDMODE);
	udelay(1);

	for (addr = 0; addr < fw_len; addr++) {
		tc350k_isp_load(data, img->data[addr]);
		usleep_range(20, 21);
	}

	tc350k_isp_send_9bit(data, TC350K_ISP_PEDISC);
	udelay(1);

	tc350k_isp_setpc(data, 0);
	for (addr = 0; addr < fw_len; addr++) {
		u8 rd;

		tc350k_isp_send_9bit(data, TC350K_ISP_PRDATA);
		udelay(2);
		rd = tc350k_isp_wait_9bit(data);
		udelay(1);
		if (rd != img->data[addr]) {
			dev_err(&data->client->dev,
				"ISP verify mismatch at 0x%04x (got 0x%02x, exp 0x%02x)\n",
				addr, rd, img->data[addr]);
			return -EIO;
		}
	}

	return 0;
}

static int tc350k_crc_check(struct tc350k_data *data, u16 expected)
{
	struct i2c_client *client = data->client;
	int ret, hi, lo;
	u16 checksum;

	ret = i2c_smbus_write_byte_data(client, TC350K_CMD_ADDR,
					TC350K_CMD_CAL_CHECKSUM);
	if (ret < 0)
		return ret;

	msleep(TC350K_CHECKSUM_DELAY_MS);

	hi = i2c_smbus_read_byte_data(client, TC350K_REG_CHECKS_H);
	if (hi < 0)
		return hi;

	lo = i2c_smbus_read_byte_data(client, TC350K_REG_CHECKS_L);
	if (lo < 0)
		return lo;

	checksum = ((u16)hi << 8) | (u16)lo;
	if (checksum != expected) {
		dev_err(&client->dev, "checksum mismatch: expected 0x%04x, got 0x%04x\n",
			expected, checksum);
		return -EIO;
	}

	return 0;
}

static int tc350k_fw_update(struct tc350k_data *data, bool force)
{
	struct i2c_client *client = data->client;
	const struct firmware *fw = NULL;
	const struct tc350k_fw_image *img;
	u32 fw_len;
	u16 fw_ver_bin;
	int retry, ret;

	if (!data->fw_name)
		return -EINVAL;

	if (!force) {
		ret = tc350k_get_fw_version(data, false);
		if (ret < 0)
			return ret;
	}

	ret = request_firmware(&fw, data->fw_name, &client->dev);
	if (ret) {
		dev_info(&client->dev, "firmware %s unavailable (%d), keeping IC firmware\n",
			 data->fw_name, ret);
		return ret;
	}

	if (fw->size < sizeof(*img)) {
		dev_err(&client->dev, "firmware image too small (%zu)\n", fw->size);
		ret = -EINVAL;
		goto out_release;
	}

	img = (const struct tc350k_fw_image *)fw->data;
	fw_len = le32_to_cpu(img->fw_len);
	fw_ver_bin = le16_to_cpu(img->first_fw_ver);
	if (fw->size < sizeof(*img) + fw_len) {
		dev_err(&client->dev, "truncated firmware (%zu < %zu)\n",
			fw->size, sizeof(*img) + fw_len);
		ret = -EINVAL;
		goto out_release;
	}

	data->fw_ver_bin = (u8)fw_ver_bin;
	if (!force && data->fw_ver >= data->fw_ver_bin) {
		dev_info(&client->dev, "firmware up to date (IC=0x%02x, BIN=0x%02x)\n",
			 data->fw_ver, data->fw_ver_bin);
		ret = 0;
		goto out_release;
	}

	if (!data->sda_gpio || !data->scl_gpio) {
		dev_warn(&client->dev,
			 "ISP bit-bang unavailable (SDA/SCL owned by i2c-gpio), skipping flash\n");
		ret = -EOPNOTSUPP;
		goto out_release;
	}

	for (retry = 4; retry > 0; retry--) {
		int flash_retry;

		data->fw_downloading = true;

		ret = -EIO;
		for (flash_retry = 5; flash_retry > 0; flash_retry--) {
			ret = tc350k_isp_erase_fw(data);
			if (!ret)
				break;
		}
		if (!ret) {
			for (flash_retry = 5; flash_retry > 0; flash_retry--) {
				ret = tc350k_isp_write_and_verify(data, img);
				if (!ret)
					break;
			}
			tc350k_isp_reset(data, false);
		}

		data->fw_downloading = false;
		if (ret)
			continue;

		ret = tc350k_get_fw_version(data, false);
		if (ret || data->fw_ver != data->fw_ver_bin) {
			ret = -EIO;
			continue;
		}

		ret = tc350k_crc_check(data, le16_to_cpu(img->checksum));
		if (!ret)
			break;
	}

out_release:
	release_firmware(fw);
	return ret;
}

static irqreturn_t tc350k_interrupt(int irq, void *dev_id)
{
	struct tc350k_data *data = dev_id;
	struct i2c_client *client = data->client;
	int ret, retry = 3;
	unsigned int i;
	u8 key_val;

	if (!data->enabled || data->fw_downloading)
		return IRQ_HANDLED;

	ret = i2c_smbus_read_byte_data(client, TC350K_REG_KEYCODE);
	while (ret < 0 && retry--) {
		msleep(10);
		ret = i2c_smbus_read_byte_data(client, TC350K_REG_KEYCODE);
	}
	if (ret < 0) {
		dev_err(&client->dev, "keycode read failed (%d), resetting\n", ret);
		tc350k_reset(data, true);
		return IRQ_HANDLED;
	}

	key_val = (u8)ret;
	for (i = 0; i < data->num_events; i++) {
		bool matched = data->use_bitmap ?
			!!(key_val & data->events[i].bitmap) :
			(key_val == data->events[i].bitmap);

		if (matched) {
			input_report_key(data->input_dev,
					 data->events[i].keycode,
					 data->events[i].status);
			dev_dbg(&client->dev, "key %s: %s (0x%02x)\n",
				data->events[i].status ? "P" : "R",
				data->events[i].keyname, key_val);
		}
	}

	input_sync(data->input_dev);
	return IRQ_HANDLED;
}

static int tc350k_suspend_dev(struct tc350k_data *data)
{
	struct i2c_client *client = data->client;

	mutex_lock(&data->lock);
	if (!data->enabled) {
		mutex_unlock(&data->lock);
		return 0;
	}

	disable_irq(client->irq);
	data->enabled = false;
	tc350k_release_all_keys(data);
	tc350k_power(data, false);
	tc350k_pinctrl_select(data, false);
	data->led_on = false;

	mutex_unlock(&data->lock);
	return 0;
}

static int tc350k_resume_dev(struct tc350k_data *data)
{
	struct i2c_client *client = data->client;
	int ret;

	mutex_lock(&data->lock);
	if (data->enabled || data->input_disabled ||
	    data->panel_off || data->sys_suspended) {
		mutex_unlock(&data->lock);
		return 0;
	}

	tc350k_pinctrl_select(data, true);
	tc350k_power(data, true);
	msleep(200);
	data->enabled = true;
	enable_irq(client->irq);

	if (data->led_on) {
		ret = i2c_smbus_write_byte_data(client, TC350K_CMD_ADDR,
						TC350K_CMD_LED_ON);
		if (ret < 0)
			dev_err(&client->dev, "resume led on failed: %d\n", ret);
		else
			msleep(TC350K_CMD_DELAY_MS);
	}

	if (data->glove_mode) {
		ret = i2c_smbus_write_byte_data(client, TC350K_CMD_ADDR,
						TC350K_CMD_GLOVE_ON);
		if (ret < 0)
			dev_err(&client->dev, "resume glove mode failed: %d\n", ret);
		else
			msleep(TC350K_CMD_DELAY_MS);
	}

	if (data->factory_mode) {
		ret = i2c_smbus_write_byte_data(client, TC350K_CMD_ADDR,
						TC350K_CMD_FAC_ON);
		if (ret < 0)
			dev_err(&client->dev, "resume factory mode failed: %d\n", ret);
		else
			msleep(TC350K_CMD_DELAY_MS);
	}

	mutex_unlock(&data->lock);
	return 0;
}

static int tc350k_input_open(struct input_dev *dev)
{
	struct tc350k_data *data = input_get_drvdata(dev);

	return tc350k_resume_dev(data);
}

static void tc350k_input_close(struct input_dev *dev)
{
	struct tc350k_data *data = input_get_drvdata(dev);

	tc350k_suspend_dev(data);
}

static void tc350k_resume_work_fn(struct work_struct *work)
{
	struct tc350k_data *data =
		container_of(work, struct tc350k_data, resume_work);

	tc350k_resume_dev(data);
}

static int tc350k_panel_prepared(struct drm_panel_follower *follower)
{
	struct tc350k_data *data =
		container_of(follower, struct tc350k_data, panel_follower);

	mutex_lock(&data->lock);
	data->panel_off = false;
	mutex_unlock(&data->lock);

	schedule_work(&data->resume_work);
	return 0;
}

static int tc350k_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct tc350k_data *data =
		container_of(follower, struct tc350k_data, panel_follower);

	cancel_work_sync(&data->resume_work);
	mutex_lock(&data->lock);
	data->panel_off = true;
	mutex_unlock(&data->lock);

	return tc350k_suspend_dev(data);
}

static const struct drm_panel_follower_funcs tc350k_panel_follower_funcs = {
	.panel_prepared = tc350k_panel_prepared,
	.panel_unpreparing = tc350k_panel_unpreparing,
};

/* LineageOS KEY_DISABLER_NODE: /sys/class/sec/sec_touchkey/input/enabled */
static ssize_t enabled_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct input_dev *input_dev = to_input_dev(dev);
	struct tc350k_data *data = input_get_drvdata(input_dev);

	return sysfs_emit(buf, "%d\n", !data->input_disabled);
}

static ssize_t enabled_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct input_dev *input_dev = to_input_dev(dev);
	struct tc350k_data *data = input_get_drvdata(input_dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 10, &val);
	if (ret)
		return ret;

	if (val) {
		mutex_lock(&data->lock);
		data->input_disabled = false;
		mutex_unlock(&data->lock);
		tc350k_resume_dev(data);
	} else {
		mutex_lock(&data->lock);
		data->input_disabled = true;
		mutex_unlock(&data->lock);
		tc350k_suspend_dev(data);
	}

	return count;
}

static DEVICE_ATTR_RW(enabled);

static struct attribute *tc350k_input_attrs[] = {
	&dev_attr_enabled.attr,
	NULL,
};

static const struct attribute_group tc350k_input_attr_group = {
	.attrs = tc350k_input_attrs,
};

static const struct attribute_group *tc350k_input_attr_groups[] = {
	&tc350k_input_attr_group,
	NULL,
};

static int tc350k_led_brightness_set_blocking(struct led_classdev *led_cdev,
					      enum led_brightness value)
{
	struct tc350k_data *data = container_of(led_cdev, struct tc350k_data, led_cdev);
	int ret;

	mutex_lock(&data->lock);
	ret = tc350k_set_led_state(data, value != LED_OFF);
	mutex_unlock(&data->lock);

	return ret;
}

/* sec_touchkey sysfs attributes */
static int tc350k_read_reg16(struct tc350k_data *data, u8 reg)
{
	u8 buff[TC350K_DATA_SIZE];
	int ret;

	if (!data->enabled || data->fw_downloading)
		return -EPERM;

	mutex_lock(&data->lock_fac);
	ret = i2c_smbus_read_i2c_block_data(data->client, reg,
					    TC350K_DATA_SIZE, buff);
	mutex_unlock(&data->lock_fac);
	if (ret != TC350K_DATA_SIZE)
		return 0;

	return ((int)buff[0] << 8) | buff[1];
}

static ssize_t brightness_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", data->led_on ? 1 : 0);
}

static ssize_t brightness_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	mutex_lock(&data->lock);
	tc350k_set_led_state(data, val > 0);
	mutex_unlock(&data->lock);

	return count;
}

static ssize_t touchkey_firm_update_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	bool force = false;
	int ret;

	if (!count)
		return -EINVAL;

	switch (buf[0]) {
	case 's':
	case 'S':
		force = false;
		break;
	case 'f':
	case 'F':
		force = true;
		break;
	default:
		data->fw_update_status = TK_UPDATE_FAIL;
		return count;
	}

	data->fw_update_status = TK_UPDATE_DOWN;
	disable_irq(data->client->irq);
	ret = tc350k_fw_update(data, force);
	enable_irq(data->client->irq);
	data->fw_update_status = ret ? TK_UPDATE_FAIL : TK_UPDATE_PASS;

	return count;
}

static ssize_t touchkey_firm_update_status_show(struct device *dev,
						struct device_attribute *attr,
						char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	const char *status;

	switch (data->fw_update_status) {
	case TK_UPDATE_PASS:
		status = "PASS";
		break;
	case TK_UPDATE_DOWN:
		status = "DOWNLOADING";
		break;
	case TK_UPDATE_FAIL:
		status = "FAIL";
		break;
	default:
		status = "NG";
		break;
	}

	return sysfs_emit(buf, "%s\n", status);
}

static ssize_t touchkey_firm_version_phone_show(struct device *dev,
						struct device_attribute *attr,
						char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%02x\n", data->fw_ver_bin);
}

static ssize_t touchkey_firm_version_panel_show(struct device *dev,
						struct device_attribute *attr,
						char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);

	tc350k_get_fw_version(data, false);
	return sysfs_emit(buf, "0x%02x\n", data->fw_ver);
}

static ssize_t touchkey_factory_mode_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", data->factory_mode ? 1 : 0);
}

static ssize_t touchkey_factory_mode_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret || (val != 0 && val != 1))
		return count;

	mutex_lock(&data->lock);
	data->factory_mode = !!val;
	if (data->enabled && !data->fw_downloading) {
		i2c_smbus_write_byte_data(data->client, TC350K_CMD_ADDR,
					  val ? TC350K_CMD_FAC_ON : TC350K_CMD_FAC_OFF);
		msleep(TC350K_CMD_DELAY_MS);
	}
	mutex_unlock(&data->lock);

	return count;
}

static ssize_t glove_mode_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", data->glove_mode ? 1 : 0);
}

static ssize_t glove_mode_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret || (val != 0 && val != 1))
		return count;

	mutex_lock(&data->lock);
	data->glove_mode = !!val;
	if (data->enabled && !data->fw_downloading) {
		i2c_smbus_write_byte_data(data->client, TC350K_CMD_ADDR,
					  val ? TC350K_CMD_GLOVE_ON : TC350K_CMD_GLOVE_OFF);
		msleep(TC350K_CMD_DELAY_MS);
	}
	mutex_unlock(&data->lock);

	return count;
}

static ssize_t modecheck_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	int ret;

	if (!data->enabled || data->fw_downloading)
		return -EPERM;

	ret = i2c_smbus_read_byte_data(data->client, TC350K_REG_MODE);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "glove:%d, factory:%d\n",
			  (ret & 0xf0) >> 4, ret & 0x0f);
}

#define TC350K_CH_ATTR(_name, _key, _offset)				\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct tc350k_data *data = dev_get_drvdata(dev);		\
	int val = tc350k_read_reg16(data, (_key) + (_offset));		\
	if (val < 0)							\
		return val;						\
	return sysfs_emit(buf, "%d\n", val);				\
}									\
static DEVICE_ATTR_RO(_name)

TC350K_CH_ATTR(touchkey_back_raw_inner,        TC350K_2KEY, TC350K_CH_RAW_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_raw_outer,        TC350K_4KEY, TC350K_CH_RAW_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_raw_inner,      TC350K_1KEY, TC350K_CH_RAW_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_raw_outer,      TC350K_3KEY, TC350K_CH_RAW_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_idac_inner,       TC350K_2KEY, TC350K_CH_DIFF_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_idac_outer,       TC350K_4KEY, TC350K_CH_DIFF_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_idac_inner,     TC350K_1KEY, TC350K_CH_DIFF_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_idac_outer,     TC350K_3KEY, TC350K_CH_DIFF_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_inner,            TC350K_2KEY, TC350K_CH_PER_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_outer,            TC350K_4KEY, TC350K_CH_PER_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_inner,          TC350K_1KEY, TC350K_CH_PER_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_outer,          TC350K_3KEY, TC350K_CH_PER_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_threshold_inner, TC350K_1KEY, TC350K_THRES_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_threshold_inner,  TC350K_2KEY, TC350K_THRES_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_recent_threshold_outer, TC350K_3KEY, TC350K_THRES_DATA_OFFSET);
TC350K_CH_ATTR(touchkey_back_threshold_outer,  TC350K_4KEY, TC350K_THRES_DATA_OFFSET);

static DEVICE_ATTR_RW(brightness);
static DEVICE_ATTR_WO(touchkey_firm_update);
static DEVICE_ATTR_RO(touchkey_firm_update_status);
static DEVICE_ATTR_RO(touchkey_firm_version_phone);
static DEVICE_ATTR_RO(touchkey_firm_version_panel);
static DEVICE_ATTR_RW(touchkey_factory_mode);
static DEVICE_ATTR_RW(glove_mode);
static DEVICE_ATTR_RO(modecheck);

static struct attribute *sec_touchkey_attributes[] = {
	&dev_attr_brightness.attr,
	&dev_attr_touchkey_firm_update.attr,
	&dev_attr_touchkey_firm_update_status.attr,
	&dev_attr_touchkey_firm_version_phone.attr,
	&dev_attr_touchkey_firm_version_panel.attr,
	&dev_attr_touchkey_back_raw_inner.attr,
	&dev_attr_touchkey_back_raw_outer.attr,
	&dev_attr_touchkey_recent_raw_inner.attr,
	&dev_attr_touchkey_recent_raw_outer.attr,
	&dev_attr_touchkey_back_idac_inner.attr,
	&dev_attr_touchkey_back_idac_outer.attr,
	&dev_attr_touchkey_recent_idac_inner.attr,
	&dev_attr_touchkey_recent_idac_outer.attr,
	&dev_attr_touchkey_back_inner.attr,
	&dev_attr_touchkey_back_outer.attr,
	&dev_attr_touchkey_recent_inner.attr,
	&dev_attr_touchkey_recent_outer.attr,
	&dev_attr_touchkey_recent_threshold_inner.attr,
	&dev_attr_touchkey_back_threshold_inner.attr,
	&dev_attr_touchkey_recent_threshold_outer.attr,
	&dev_attr_touchkey_back_threshold_outer.attr,
	&dev_attr_touchkey_factory_mode.attr,
	&dev_attr_glove_mode.attr,
	&dev_attr_modecheck.attr,
	NULL,
};

static const struct attribute_group sec_touchkey_attr_group = {
	.attrs = sec_touchkey_attributes,
};

static int tc350k_parse_dt(struct tc350k_data *data)
{
	struct device *dev = &data->client->dev;
	struct device_node *np = dev->of_node;
	u32 use_bitmap = 1;

	of_property_read_u32(np, "coreriver,use_bitmap", &use_bitmap);
	data->use_bitmap = !!use_bitmap;

	data->boot_on_ldo = of_property_read_bool(np, "coreriver,boot-on-ldo");
	data->i2c_gpio = of_property_read_bool(np, "coreriver,i2c_gpio");

	of_property_read_string(np, "coreriver,fw_name", &data->fw_name);

	if (of_property_read_u32(np, "coreriver,sensing_ch_num",
				 &data->sensing_ch_num))
		data->sensing_ch_num = 4;

	if (of_property_read_u32(np, "coreriver,tsk_ic_num", &data->tsk_ic_num))
		data->tsk_ic_num = TC350K_TSK_IC;

	data->en_gpio = devm_gpiod_get_optional(dev, "coreriver,en", GPIOD_OUT_LOW);
	if (IS_ERR(data->en_gpio))
		return dev_err_probe(dev, PTR_ERR(data->en_gpio),
				     "failed to get enable gpio\n");
	if (!data->en_gpio) {
		data->en_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
		if (IS_ERR(data->en_gpio))
			return dev_err_probe(dev, PTR_ERR(data->en_gpio),
					     "failed to get enable-gpios\n");
	}

	data->sub_det_gpio = devm_gpiod_get_optional(dev, "coreriver,sub-det", GPIOD_IN);
	if (IS_ERR(data->sub_det_gpio))
		return dev_err_probe(dev, PTR_ERR(data->sub_det_gpio),
				     "failed to get sub-det gpio\n");

	if (!data->i2c_gpio) {
		data->sda_gpio = devm_gpiod_get_optional(dev, "coreriver,sda", GPIOD_ASIS);
		if (IS_ERR(data->sda_gpio))
			data->sda_gpio = NULL;
		data->scl_gpio = devm_gpiod_get_optional(dev, "coreriver,scl", GPIOD_ASIS);
		if (IS_ERR(data->scl_gpio))
			data->scl_gpio = NULL;
	}

	data->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(data->pinctrl)) {
		data->pinctrl = NULL;
	} else {
		data->pins_active = pinctrl_lookup_state(data->pinctrl, "touchkey_active");
		data->pins_suspend = pinctrl_lookup_state(data->pinctrl, "touchkey_suspend");
	}

	return 0;
}

static int tc350k_probe(struct i2c_client *client)
{
	struct tc350k_data *data;
	struct input_dev *input_dev;
	unsigned int i;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;

	data = devm_kzalloc(&client->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	mutex_init(&data->lock);
	mutex_init(&data->lock_fac);
	i2c_set_clientdata(client, data);

	ret = tc350k_parse_dt(data);
	if (ret)
		return ret;

	if (data->sub_det_gpio && gpiod_get_value_cansleep(data->sub_det_gpio)) {
		dev_info(&client->dev, "touchkey IC disconnected via sub_det\n");
		return -ENODEV;
	}

	tc350k_pinctrl_select(data, true);
	tc350k_power(data, true);
	if (!data->boot_on_ldo)
		msleep(200);
	data->enabled = true;

	ret = tc350k_get_fw_version(data, true);
	if (ret < 0)
		dev_warn(&client->dev, "initial fw_ver read failed (%d)\n", ret);
	else if (data->fw_name && (!data->fw_ver || data->fw_ver == 0xff))
		tc350k_fw_update(data, false);

	input_dev = devm_input_allocate_device(&client->dev);
	if (!input_dev) {
		ret = -ENOMEM;
		goto err_power_off;
	}

	data->input_dev = input_dev;
	input_dev->name = "sec_touchkey";
	input_dev->id.bustype = BUS_I2C;
	input_dev->dev.parent = &client->dev;
	input_dev->dev.groups = tc350k_input_attr_groups;
	input_dev->open = tc350k_input_open;
	input_dev->close = tc350k_input_close;

	if (data->use_bitmap) {
		data->events = tc350k_ev_bitmap;
		data->num_events = ARRAY_SIZE(tc350k_ev_bitmap);
	} else {
		data->events = tc350k_ev_legacy;
		data->num_events = ARRAY_SIZE(tc350k_ev_legacy);
	}
	data->key_num = data->num_events / 2;

	__set_bit(EV_KEY, input_dev->evbit);
	__set_bit(EV_LED, input_dev->evbit);
	__set_bit(LED_MISC, input_dev->ledbit);
	for (i = 0; i < data->key_num; i++)
		__set_bit(data->events[i].keycode, input_dev->keybit);

	input_set_drvdata(input_dev, data);

	ret = input_register_device(input_dev);
	if (ret) {
		dev_err(&client->dev, "failed to register input device: %d\n", ret);
		goto err_power_off;
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(&client->dev, client->irq,
						NULL, tc350k_interrupt,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						TC350K_NAME, data);
		if (ret) {
			dev_err(&client->dev, "failed to request irq %d: %d\n",
				client->irq, ret);
			goto err_power_off;
		}
	}

	data->led_cdev.name = "button-backlight";
	data->led_cdev.max_brightness = LED_ON;
	data->led_cdev.brightness_set_blocking = tc350k_led_brightness_set_blocking;
	ret = devm_led_classdev_register(&client->dev, &data->led_cdev);
	if (ret)
		dev_warn(&client->dev, "failed to register led classdev: %d\n", ret);
	else
		data->led_registered = true;

	data->sec_touchkey = sec_device_create(data, "sec_touchkey");
	if (!IS_ERR(data->sec_touchkey)) {
		ret = sysfs_create_group(&data->sec_touchkey->kobj,
					 &sec_touchkey_attr_group);
		if (ret)
			dev_err(&client->dev, "failed to create sec_touchkey sysfs: %d\n", ret);

		ret = sysfs_create_link(&data->sec_touchkey->kobj,
					&input_dev->dev.kobj, "input");
		if (ret)
			dev_err(&client->dev, "failed to create input symlink: %d\n", ret);
		else
			data->sec_link_created = true;
	} else {
		data->sec_touchkey = NULL;
	}

	INIT_WORK(&data->resume_work, tc350k_resume_work_fn);
	if (drm_is_panel_follower(&client->dev)) {
		data->panel_follower.funcs = &tc350k_panel_follower_funcs;
		ret = drm_panel_add_follower(&client->dev, &data->panel_follower);
		if (ret)
			goto err_remove_sec;
		data->panel_follower_added = true;
	}

	dev_info(&client->dev, "TC350K touchkey probed (fw=0x%02x)\n", data->fw_ver);
	return 0;

err_remove_sec:
	cancel_work_sync(&data->resume_work);
	if (data->sec_touchkey) {
		if (data->sec_link_created)
			sysfs_remove_link(&data->sec_touchkey->kobj, "input");
		sysfs_remove_group(&data->sec_touchkey->kobj, &sec_touchkey_attr_group);
		sec_device_destroy(data->sec_touchkey->devt);
		data->sec_touchkey = NULL;
	}
err_power_off:
	data->enabled = false;
	tc350k_power(data, false);
	tc350k_pinctrl_select(data, false);
	return ret;
}

static void tc350k_remove(struct i2c_client *client)
{
	struct tc350k_data *data = i2c_get_clientdata(client);

	if (data->panel_follower_added) {
		drm_panel_remove_follower(&data->panel_follower);
		data->panel_follower_added = false;
	}
	cancel_work_sync(&data->resume_work);

	if (data->sec_touchkey) {
		if (data->sec_link_created)
			sysfs_remove_link(&data->sec_touchkey->kobj, "input");
		sysfs_remove_group(&data->sec_touchkey->kobj, &sec_touchkey_attr_group);
		sec_device_destroy(data->sec_touchkey->devt);
	}

	tc350k_suspend_dev(data);
}

static void tc350k_shutdown(struct i2c_client *client)
{
	struct tc350k_data *data = i2c_get_clientdata(client);

	cancel_work_sync(&data->resume_work);
	tc350k_suspend_dev(data);
}

static int tc350k_pm_suspend(struct device *dev)
{
	struct tc350k_data *data = dev_get_drvdata(dev);

	cancel_work_sync(&data->resume_work);
	mutex_lock(&data->lock);
	data->sys_suspended = true;
	mutex_unlock(&data->lock);

	return tc350k_suspend_dev(data);
}

static int tc350k_pm_resume(struct device *dev)
{
	struct tc350k_data *data = dev_get_drvdata(dev);
	bool panel_off;
	bool is_follower;

	mutex_lock(&data->lock);
	data->sys_suspended = false;
	panel_off = data->panel_off;
	is_follower = data->panel_follower_added;
	mutex_unlock(&data->lock);

	if (panel_off)
		return 0;

	if (is_follower) {
		schedule_work(&data->resume_work);
		return 0;
	}

	return tc350k_resume_dev(data);
}

static DEFINE_SIMPLE_DEV_PM_OPS(tc350k_pm_ops, tc350k_pm_suspend, tc350k_pm_resume);

static const struct i2c_device_id tc350k_id[] = {
	{ TC350K_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tc350k_id);

static const struct of_device_id tc350k_of_match[] = {
	{ .compatible = "coreriver,tc350k-keypad" },
	{ }
};
MODULE_DEVICE_TABLE(of, tc350k_of_match);

static struct i2c_driver tc350k_driver = {
	.driver = {
		.name = TC350K_NAME,
		.of_match_table = tc350k_of_match,
		.pm = pm_sleep_ptr(&tc350k_pm_ops),
	},
	.probe = tc350k_probe,
	.remove = tc350k_remove,
	.shutdown = tc350k_shutdown,
	.id_table = tc350k_id,
};
module_i2c_driver(tc350k_driver);

MODULE_AUTHOR("Samsung Electronics");
MODULE_DESCRIPTION("Coreriver TC350K capacitive touchkey driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * Dongwoon DW9800V Bi-VCM (voice coil motor) driver
 *
 * DW9800V is a single 10-bit DAC with +/-130mA current sinking capability,
 * driving a bi-directional VCM.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define DW9800V_MAX_FOCUS_POS	1023
#define DW9800V_FOCUS_STEPS	1

/*
 * Power-on default focus position.
 */
#define DW9800V_DEFAULT_POS	543

/* Register map */
#define DW9800V_ID		0x00
#define DW9800V_ID_VALUE		0xeb

#define DW9800V_CONTROL		0x02
#define DW9800V_STANDBY		0x00
#define DW9800V_SHUTDOWN		0x01
#define DW9800V_ENABLE_RINGING	0x02

#define DW9800V_DAC_MSB		0x03
#define DW9800V_DAC_LSB		0x04
#define DW9800V_STATUS		0x05
#define DW9800V_STATUS_BUSY	BIT(0)
#define DW9800V_MODE		0x06
#define DW9800V_RESONANCE	0x07

#define DW9800V_SAC_SHIFT	6
#define DW9800V_SAC_DEFAULT	3

#define DW9800V_DIV_SHIFT	6
#define DW9800V_DIV_LOW_SHIFT	2
#define DW9800V_DIV_DEFAULT	1

#define DW9800V_SACT_DEFAULT	0x20

#define DW9800V_PW_DELAY_US	100
#define DW9800V_BUSY_DELAY_US	1000
#define DW9800V_BUSY_TIMEOUT_US	30000

struct dw9800v {
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct regmap *regmap;
	struct i2c_client *client;
	struct regulator *vdd;
	unsigned int current_val;
};

static inline struct dw9800v *to_dw9800v(struct v4l2_subdev *sd)
{
	return container_of(sd, struct dw9800v, sd);
}

static const struct regmap_config dw9800v_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

static int dw9800v_read_status(void *ctx)
{
	struct dw9800v *priv = ctx;
	unsigned int val;
	int ret;

	ret = regmap_read(priv->regmap, DW9800V_STATUS, &val);
	if (ret)
		return ret;

	return val & DW9800V_STATUS_BUSY;
}

/*
 * Write the 10-bit position. MSB and LSB are sent in one transaction so the
 * DAC never sees a partially updated value.
 */
static int dw9800v_set_dac(struct dw9800v *priv, unsigned int val)
{
	const u8 tx[3] = { DW9800V_DAC_MSB, (val >> 8) & 0x03, val & 0xff };
	int status, ret;

	/*
	 * A write while the previous SAC move is still running is dropped,
	 * so wait for STATUS.busy to fall first.
	 */
	ret = readx_poll_timeout(dw9800v_read_status, priv, status, status <= 0,
				 DW9800V_BUSY_DELAY_US,
				 DW9800V_BUSY_TIMEOUT_US);
	if (ret || status < 0) {
		if (ret)
			dev_warn(&priv->client->dev,
				 "VCM busy, position %u not written\n", val);
		return ret ? -EBUSY : status;
	}

	ret = i2c_master_send(priv->client, tx, sizeof(tx));
	if (ret < 0)
		dev_err(&priv->client->dev, "I2C write position failed: %d\n",
			ret);

	return ret < 0 ? ret : 0;
}

/* shutdown -> standby -> ringing on -> SAC3 / DIV / SACT */
static int dw9800v_init_regs(struct dw9800v *priv)
{
	struct regmap *map = priv->regmap;
	int ret;

	ret = regmap_write(map, DW9800V_CONTROL, DW9800V_SHUTDOWN);
	if (ret)
		return ret;
	usleep_range(DW9800V_PW_DELAY_US, DW9800V_PW_DELAY_US * 2);

	ret = regmap_write(map, DW9800V_CONTROL, DW9800V_STANDBY);
	if (ret)
		return ret;
	usleep_range(DW9800V_PW_DELAY_US, DW9800V_PW_DELAY_US * 2);

	ret = regmap_write(map, DW9800V_CONTROL, DW9800V_ENABLE_RINGING);
	if (ret)
		return ret;

	ret = regmap_write(map, DW9800V_MODE,
			   (DW9800V_SAC_DEFAULT << DW9800V_SAC_SHIFT) |
			   (DW9800V_DIV_DEFAULT >> DW9800V_DIV_LOW_SHIFT));
	if (ret)
		return ret;

	return regmap_write(map, DW9800V_RESONANCE,
			    (DW9800V_DIV_DEFAULT << DW9800V_DIV_SHIFT) |
			    DW9800V_SACT_DEFAULT);
}

static int dw9800v_power_on(struct dw9800v *priv)
{
	int ret;

	if (priv->vdd) {
		ret = regulator_enable(priv->vdd);
		if (ret) {
			dev_err(&priv->client->dev,
				"failed to enable VDD: %d\n", ret);
			return ret;
		}
	}

	ret = dw9800v_init_regs(priv);
	if (ret) {
		dev_err(&priv->client->dev, "failed to init registers: %d\n",
			ret);
		if (priv->vdd)
			regulator_disable(priv->vdd);
		return ret;
	}

	return dw9800v_set_dac(priv, priv->current_val);
}

static int dw9800v_power_off(struct dw9800v *priv)
{
	regmap_write(priv->regmap, DW9800V_CONTROL, DW9800V_SHUTDOWN);

	if (priv->vdd)
		regulator_disable(priv->vdd);

	return 0;
}

static int dw9800v_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9800v *priv = container_of(ctrl->handler, struct dw9800v,
					   ctrls);

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	priv->current_val = ctrl->val;

	return dw9800v_set_dac(priv, ctrl->val);
}

static const struct v4l2_ctrl_ops dw9800v_ctrl_ops = {
	.s_ctrl = dw9800v_set_ctrl,
};

static int dw9800v_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int dw9800v_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops dw9800v_int_ops = {
	.open = dw9800v_open,
	.close = dw9800v_close,
};

static const struct v4l2_subdev_ops dw9800v_ops = { };

static int dw9800v_init_controls(struct dw9800v *priv)
{
	struct v4l2_ctrl_handler *hdl = &priv->ctrls;

	v4l2_ctrl_handler_init(hdl, 1);
	v4l2_ctrl_new_std(hdl, &dw9800v_ctrl_ops, V4L2_CID_FOCUS_ABSOLUTE,
			  0, DW9800V_MAX_FOCUS_POS, DW9800V_FOCUS_STEPS,
			  priv->current_val);
	priv->sd.ctrl_handler = hdl;

	if (hdl->error) {
		dev_err(&priv->client->dev, "ctrl handler failed: %d\n",
			hdl->error);
		return hdl->error;
	}

	return 0;
}

static int dw9800v_probe(struct i2c_client *client)
{
	struct dw9800v *priv;
	unsigned int id;
	int ret;

	priv = devm_kzalloc(&client->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->client = client;
	priv->current_val = DW9800V_DEFAULT_POS;
	priv->regmap = devm_regmap_init_i2c(client, &dw9800v_regmap_config);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(priv->regmap),
				     "failed to init regmap\n");

	priv->vdd = devm_regulator_get_optional(&client->dev, "VDD");
	if (IS_ERR(priv->vdd)) {
		if (PTR_ERR(priv->vdd) != -ENODEV)
			return dev_err_probe(&client->dev, PTR_ERR(priv->vdd),
					     "failed to get VDD\n");
		priv->vdd = NULL;
	}

	ret = dw9800v_init_regs(priv);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to init\n");

	ret = regmap_read(priv->regmap, DW9800V_ID, &id);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to read ID\n");
	if (id != DW9800V_ID_VALUE)
		dev_warn(&client->dev, "unexpected chip id 0x%02x\n", id);

	v4l2_i2c_subdev_init(&priv->sd, client, &dw9800v_ops);
	priv->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	priv->sd.internal_ops = &dw9800v_int_ops;

	ret = dw9800v_init_controls(priv);
	if (ret)
		goto err_free_handler;

	ret = media_entity_pads_init(&priv->sd.entity, 0, NULL);
	if (ret)
		goto err_free_handler;

	priv->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&priv->sd);
	if (ret)
		goto err_cleanup_media;

	pm_runtime_set_active(&client->dev);
	pm_runtime_get_noresume(&client->dev);
	pm_runtime_enable(&client->dev);
	pm_runtime_set_autosuspend_delay(&client->dev, 5000);
	pm_runtime_use_autosuspend(&client->dev);
	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	dev_info(&client->dev,
		 "DW9800V ready (id 0x%02x, SAC%u, DIV=%u, SACT=0x%02x)\n",
		 id, DW9800V_SAC_DEFAULT, DW9800V_DIV_DEFAULT,
		 DW9800V_SACT_DEFAULT);

	return 0;

err_cleanup_media:
	media_entity_cleanup(&priv->sd.entity);
err_free_handler:
	v4l2_ctrl_handler_free(&priv->ctrls);

	return ret;
}

static void dw9800v_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9800v *priv = to_dw9800v(sd);

	pm_runtime_disable(&client->dev);
	pm_runtime_set_suspended(&client->dev);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&priv->ctrls);
	media_entity_cleanup(&sd->entity);
}

static int __maybe_unused dw9800v_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	return dw9800v_power_off(to_dw9800v(sd));
}

static int __maybe_unused dw9800v_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	return dw9800v_power_on(to_dw9800v(sd));
}

static const struct dev_pm_ops dw9800v_pm_ops = {
	SET_RUNTIME_PM_OPS(dw9800v_suspend, dw9800v_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(dw9800v_suspend, dw9800v_resume)
};

static const struct of_device_id dw9800v_of_table[] = {
	{ .compatible = "dongwoon,dw9800v" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dw9800v_of_table);

static const struct i2c_device_id dw9800v_id_table[] = {
	{ "dw9800v" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, dw9800v_id_table);

static struct i2c_driver dw9800v_i2c_driver = {
	.driver = {
		.name = "dw9800v",
		.pm = &dw9800v_pm_ops,
		.of_match_table = dw9800v_of_table,
	},
	.probe = dw9800v_probe,
	.remove = dw9800v_remove,
	.id_table = dw9800v_id_table,
};

module_i2c_driver(dw9800v_i2c_driver);

MODULE_AUTHOR("Waveshare Team <support@waveshare.com>");
MODULE_DESCRIPTION("Dongwoon DW9800V Bi-VCM driver");
MODULE_LICENSE("GPL v2");

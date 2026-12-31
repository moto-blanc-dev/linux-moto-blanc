// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SPMI PMIC haptics driver (PMIH0108 / HAP530_HV)
 *
 * Implements DIRECT_PLAY vibration via the Linux Input Force-Feedback
 * (ff-memless, FF_RUMBLE) interface per
 * Documentation/devicetree/bindings/input/qcom,spmi-haptics.yaml.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* HAPTICS_CFG (cfg) register offsets */
#define HAP_CFG_REVISION1_REG			0x00
#define HAP_CFG_REVISION2_REG			0x01
#define HAP_CFG_V5				0x05

#define HAP_CFG_HPWR_INTF_REG			0x0b
#define HPWR_INTF_STATUS_MASK			GENMASK(1, 0)
#define HPWR_DISABLED				0x00

#define HAP_CFG_HW_CONFIG_REG			0x0d
#define HV_HAP_DRIVER_BIT			BIT(1)

#define HAP_CFG_EN_CTL_REG			0x46
#define HAPTICS_EN_BIT				BIT(7)

#define HAP_CFG_VMAX_REG			0x48
#define VMAX_HV_STEP_MV				50
#define VMAX_MV_STEP_MV				32
#define VMAX_HV_MAX_MV				10000
#define VMAX_MV_MAX_MV				6000

#define HAP_CFG_DRV_WF_SEL_REG			0x49
#define DRV_WF_FMT_BIT				BIT(4)
#define DRV_WF_SEL_MASK				GENMASK(1, 0)
#define WF_SINE					0x01

#define HAP_CFG_AUTO_SHUTDOWN_CFG_REG		0x4a
#define EN_WFHOLD_FIFO_BIT			BIT(2)

#define HAP_CFG_TRIG_PRIORITY_REG		0x4b
#define SWR_IGNORE_BIT				BIT(4)

#define HAP_CFG_SPMI_PLAY_REG			0x4c
#define PLAY_EN_BIT				BIT(7)
#define PAT_SRC_DIRECT_PLAY			0x01

#define HAP_CFG_TLRA_OL_HIGH_REG		0x5c
#define TLRA_OL_MSB_MASK			GENMASK(3, 0)
#define HAP_CFG_TLRA_OL_LOW_REG			0x5d
#define TLRA_STEP_US				5
#define TLRA_MIN_US				5
#define TLRA_MAX_US				20475

#define HAP_CFG_DRV_DUTY_CFG_REG		0x60
#define ADT_DRV_DUTY_EN_BIT			BIT(7)
#define ADT_BRK_DUTY_EN_BIT			BIT(6)
#define DRV_DUTY_MASK				GENMASK(5, 3)
#define DRV_DUTY_62P5_PCT			2
#define BRK_DUTY_MASK				GENMASK(2, 0)
#define BRK_DUTY_62P5_PCT			5

#define HAP_CFG_AUTORES_CFG_REG			0x63
#define AUTORES_EN_BIT				BIT(7)

#define HAP_CFG_FAULT_CLR_REG			0x66
#define HAP_ZX_TO_FAULT_CLR_BIT			BIT(4)
#define SC_CLR_BIT				BIT(2)
#define AUTO_RES_ERR_CLR_BIT			BIT(1)
#define HPWR_RDY_FAULT_CLR_BIT			BIT(0)
#define HAP530_FAULT_CLR_ALL			(HAP_ZX_TO_FAULT_CLR_BIT | \
						 SC_CLR_BIT | \
						 AUTO_RES_ERR_CLR_BIT | \
						 HPWR_RDY_FAULT_CLR_BIT)

#define HAP_CFG_VMAX_HDRM_REG			0x67
#define VMAX_HDRM_STEP_MV			50

#define HAP_CFG_ZX_SYNC_CFG_REG			0x6f
#define EN_PDN_ZX_TO_FAULT_BIT			BIT(2)

#define HAP_CFG_CAL_EN_REG			0x72
#define CAL_RC_CLK_MASK				GENMASK(3, 2)
#define CAL_RC_CLK_AUTO_VAL			1

/* HAPTICS_PATTERN (ptn) register offsets */
#define HAP_PTN_REVISION1_REG			0x00
#define HAP_PTN_REVISION2_REG			0x01
#define HAP_PTN_DIRECT_PLAY_REG			0x26
#define HAP_PTN_CL_VDRIVE_CTL_REG		0x4a
#define EN_CL_VDRIVE_BIT			BIT(7)

#define DIRECT_PLAY_MAX_AMPLITUDE		0xff
#define HPWR_POLL_DELAY_US			1000
#define HPWR_POLL_TIMEOUT_US			20000

struct qcom_spmi_haptics {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct work_struct play_work;
	struct mutex lock;

	u32 cfg_base;
	u32 ptn_base;
	u32 vmax_mv;
	u32 t_lra_us;
	bool is_hv;
	bool active;
	u16 magnitude;
};

static int qcom_haptics_clear_faults(struct qcom_spmi_haptics *hap)
{
	return regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_FAULT_CLR_REG,
			    HAP530_FAULT_CLR_ALL);
}

static int qcom_haptics_set_vmax(struct qcom_spmi_haptics *hap, u32 vmax_mv)
{
	u32 max_mv = hap->is_hv ? VMAX_HV_MAX_MV : VMAX_MV_MAX_MV;
	u32 step_mv = hap->is_hv ? VMAX_HV_STEP_MV : VMAX_MV_STEP_MV;
	unsigned int cl_vdrv_ctl;
	u32 hdrm_mv;
	u8 val;
	int rc;

	if (vmax_mv > max_mv)
		vmax_mv = max_mv;

	if (vmax_mv > 7000)
		hdrm_mv = 1500;
	else if (vmax_mv > 3500)
		hdrm_mv = 1000;
	else
		hdrm_mv = 500;

	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_VMAX_HDRM_REG,
			  hdrm_mv / VMAX_HDRM_STEP_MV);
	if (rc)
		return rc;

	rc = regmap_update_bits(hap->regmap,
				hap->cfg_base + HAP_CFG_ZX_SYNC_CFG_REG,
				EN_PDN_ZX_TO_FAULT_BIT,
				EN_PDN_ZX_TO_FAULT_BIT);
	if (rc)
		return rc;

	rc = regmap_read(hap->regmap,
			 hap->ptn_base + HAP_PTN_CL_VDRIVE_CTL_REG,
			 &cl_vdrv_ctl);
	if (rc)
		goto restore_zx;

	rc = regmap_update_bits(hap->regmap,
				hap->ptn_base + HAP_PTN_CL_VDRIVE_CTL_REG,
				EN_CL_VDRIVE_BIT, 0);
	if (rc)
		goto restore_zx;

	rc = qcom_haptics_clear_faults(hap);
	if (rc)
		goto restore_cl;

	val = vmax_mv / step_mv;
	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_VMAX_REG, val);

restore_cl:
	regmap_write(hap->regmap, hap->ptn_base + HAP_PTN_CL_VDRIVE_CTL_REG,
		     cl_vdrv_ctl);
restore_zx:
	regmap_update_bits(hap->regmap,
			   hap->cfg_base + HAP_CFG_ZX_SYNC_CFG_REG,
			   EN_PDN_ZX_TO_FAULT_BIT, 0);
	return rc;
}

static int qcom_haptics_hw_init(struct qcom_spmi_haptics *hap)
{
	unsigned int rev1, rev2, ptn1, ptn2, hw_cfg;
	u8 tlra[2];
	u32 tlra_code;
	int rc;

	rc = regmap_read(hap->regmap, hap->cfg_base + HAP_CFG_REVISION1_REG, &rev1);
	if (rc)
		return rc;
	rc = regmap_read(hap->regmap, hap->cfg_base + HAP_CFG_REVISION2_REG, &rev2);
	if (rc)
		return rc;
	rc = regmap_read(hap->regmap, hap->ptn_base + HAP_PTN_REVISION1_REG, &ptn1);
	if (rc)
		return rc;
	rc = regmap_read(hap->regmap, hap->ptn_base + HAP_PTN_REVISION2_REG, &ptn2);
	if (rc)
		return rc;

	if (rev2 < HAP_CFG_V5) {
		dev_err(hap->dev, "unsupported HAP_CFG revision 0x%02x%02x\n",
			rev2, rev1);
		return -ENODEV;
	}

	rc = regmap_read(hap->regmap, hap->cfg_base + HAP_CFG_HW_CONFIG_REG, &hw_cfg);
	if (rc)
		return rc;
	hap->is_hv = !!(hw_cfg & HV_HAP_DRIVER_BIT);

	rc = qcom_haptics_set_vmax(hap, hap->vmax_mv);
	if (rc)
		return rc;

	/* Sine drive waveform, 2's complement format */
	rc = regmap_update_bits(hap->regmap, hap->cfg_base + HAP_CFG_DRV_WF_SEL_REG,
				DRV_WF_SEL_MASK | DRV_WF_FMT_BIT, WF_SINE);
	if (rc)
		return rc;

	/* Adaptive 62.5% drive/brake duty cycle for HAP530_HV */
	rc = regmap_update_bits(hap->regmap, hap->cfg_base + HAP_CFG_DRV_DUTY_CFG_REG,
				ADT_DRV_DUTY_EN_BIT | ADT_BRK_DUTY_EN_BIT |
				DRV_DUTY_MASK | BRK_DUTY_MASK,
				ADT_DRV_DUTY_EN_BIT | ADT_BRK_DUTY_EN_BIT |
				FIELD_PREP(DRV_DUTY_MASK, DRV_DUTY_62P5_PCT) |
				FIELD_PREP(BRK_DUTY_MASK, BRK_DUTY_62P5_PCT));
	if (rc)
		return rc;

	/* Disable FIFO hold-on-underflow */
	rc = regmap_update_bits(hap->regmap,
				hap->cfg_base + HAP_CFG_AUTO_SHUTDOWN_CFG_REG,
				EN_WFHOLD_FIFO_BIT, 0);
	if (rc)
		return rc;

	/* Enable automatic RC clock calibration */
	rc = regmap_update_bits(hap->regmap, hap->cfg_base + HAP_CFG_CAL_EN_REG,
				CAL_RC_CLK_MASK,
				FIELD_PREP(CAL_RC_CLK_MASK, CAL_RC_CLK_AUTO_VAL));
	if (rc)
		return rc;

	/* Program open-loop LRA period and enable auto-resonance tracking */
	tlra_code = hap->t_lra_us / TLRA_STEP_US;
	tlra[0] = (tlra_code >> 8) & TLRA_OL_MSB_MASK;
	tlra[1] = tlra_code & 0xff;
	rc = regmap_bulk_write(hap->regmap,
			       hap->cfg_base + HAP_CFG_TLRA_OL_HIGH_REG,
			       tlra, sizeof(tlra));
	if (rc)
		return rc;

	rc = regmap_update_bits(hap->regmap, hap->cfg_base + HAP_CFG_AUTORES_CFG_REG,
				AUTORES_EN_BIT, AUTORES_EN_BIT);
	if (rc)
		return rc;

	/* Ensure playback is stopped and module disabled while idle */
	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_SPMI_PLAY_REG, 0);
	if (rc)
		return rc;

	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_EN_CTL_REG, 0);
	if (rc)
		return rc;

	dev_info(hap->dev,
		 "PMIH0108 haptics ready: HAP_CFG 0x%x%02x, HAP_PTN 0x%x%02x, %s, Vmax %u mV, TLRA %u us\n",
		 rev2, rev1, ptn2, ptn1, hap->is_hv ? "HV" : "MV",
		 hap->vmax_mv, hap->t_lra_us);
	return 0;
}

static int qcom_haptics_start_locked(struct qcom_spmi_haptics *hap, u16 magnitude)
{
	u8 amp;
	int rc;

	amp = clamp_t(u32, DIV_ROUND_UP((u32)magnitude * DIRECT_PLAY_MAX_AMPLITUDE,
					U16_MAX),
		      1, DIRECT_PLAY_MAX_AMPLITUDE);

	if (hap->active)
		return regmap_write(hap->regmap,
				    hap->ptn_base + HAP_PTN_DIRECT_PLAY_REG,
				    amp);

	rc = qcom_haptics_clear_faults(hap);
	if (rc)
		return rc;

	rc = regmap_update_bits(hap->regmap,
				hap->cfg_base + HAP_CFG_TRIG_PRIORITY_REG,
				SWR_IGNORE_BIT, SWR_IGNORE_BIT);
	if (rc)
		return rc;

	/* 500 us pre-enable delay avoids VNDRV overshoot on HAP530_HV */
	usleep_range(500, 600);
	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_EN_CTL_REG,
			  HAPTICS_EN_BIT);
	if (rc)
		goto err_clear_swr;

	rc = regmap_write(hap->regmap, hap->ptn_base + HAP_PTN_DIRECT_PLAY_REG,
			  amp);
	if (rc)
		goto err_disable_mod;

	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_SPMI_PLAY_REG,
			  PLAY_EN_BIT | PAT_SRC_DIRECT_PLAY);
	if (rc)
		goto err_disable_mod;

	hap->active = true;
	return 0;

err_disable_mod:
	regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_EN_CTL_REG, 0);
err_clear_swr:
	regmap_update_bits(hap->regmap,
			   hap->cfg_base + HAP_CFG_TRIG_PRIORITY_REG,
			   SWR_IGNORE_BIT, 0);
	return rc;
}

static int qcom_haptics_stop_locked(struct qcom_spmi_haptics *hap)
{
	unsigned int status;
	int poll_rc, rc;

	if (!hap->active)
		return 0;

	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_SPMI_PLAY_REG,
			  PAT_SRC_DIRECT_PLAY);
	if (rc)
		dev_warn(hap->dev, "failed to stop SPMI play: %d\n", rc);

	poll_rc = regmap_read_poll_timeout(hap->regmap,
					   hap->cfg_base + HAP_CFG_HPWR_INTF_REG,
					   status,
					   (status & HPWR_INTF_STATUS_MASK) == HPWR_DISABLED,
					   HPWR_POLL_DELAY_US, HPWR_POLL_TIMEOUT_US);
	if (poll_rc)
		dev_warn(hap->dev, "HPWR disable timed out: %d (status=0x%02x)\n",
			 poll_rc, status);

	/* Discharge VNDRV LDO before disabling module */
	usleep_range(500, 600);

	rc = regmap_write(hap->regmap, hap->cfg_base + HAP_CFG_EN_CTL_REG, 0);
	if (rc)
		dev_warn(hap->dev, "failed to disable haptics module: %d\n", rc);

	regmap_update_bits(hap->regmap,
			   hap->cfg_base + HAP_CFG_TRIG_PRIORITY_REG,
			   SWR_IGNORE_BIT, 0);

	hap->active = false;
	return rc;
}

static void qcom_haptics_play_work(struct work_struct *work)
{
	struct qcom_spmi_haptics *hap =
		container_of(work, struct qcom_spmi_haptics, play_work);
	u16 mag;
	int rc;

	mutex_lock(&hap->lock);
	mag = READ_ONCE(hap->magnitude);
	if (mag)
		rc = qcom_haptics_start_locked(hap, mag);
	else
		rc = qcom_haptics_stop_locked(hap);
	mutex_unlock(&hap->lock);

	if (rc)
		dev_err(hap->dev, "haptics playback update failed: %d\n", rc);
}

static int qcom_haptics_play_effect(struct input_dev *dev, void *data,
				    struct ff_effect *effect)
{
	struct qcom_spmi_haptics *hap = input_get_drvdata(dev);
	u16 mag;

	if (effect->type != FF_RUMBLE)
		return 0;

	mag = effect->u.rumble.strong_magnitude;
	if (!mag)
		mag = effect->u.rumble.weak_magnitude;

	WRITE_ONCE(hap->magnitude, mag);
	schedule_work(&hap->play_work);
	return 0;
}

static void qcom_haptics_close(struct input_dev *dev)
{
	struct qcom_spmi_haptics *hap = input_get_drvdata(dev);

	WRITE_ONCE(hap->magnitude, 0);
	cancel_work_sync(&hap->play_work);

	mutex_lock(&hap->lock);
	qcom_haptics_stop_locked(hap);
	mutex_unlock(&hap->lock);
}

static int qcom_haptics_parse_dt(struct qcom_spmi_haptics *hap)
{
	struct device_node *np = hap->dev->of_node;
	u32 vmax_uv, tlra_us;
	int cfg_idx, ptn_idx, rc;

	cfg_idx = of_property_match_string(np, "reg-names", "cfg");
	ptn_idx = of_property_match_string(np, "reg-names", "ptn");
	if (cfg_idx < 0 || ptn_idx < 0)
		return dev_err_probe(hap->dev, -EINVAL,
				     "missing cfg/ptn reg-names\n");

	rc = of_property_read_u32_index(np, "reg", cfg_idx, &hap->cfg_base);
	if (rc)
		return dev_err_probe(hap->dev, rc, "failed to read cfg reg\n");

	rc = of_property_read_u32_index(np, "reg", ptn_idx, &hap->ptn_base);
	if (rc)
		return dev_err_probe(hap->dev, rc, "failed to read ptn reg\n");

	rc = of_property_read_u32(np, "qcom,vmax-microvolt", &vmax_uv);
	if (rc)
		return dev_err_probe(hap->dev, rc,
				     "missing qcom,vmax-microvolt\n");
	if (vmax_uv < 50000 || vmax_uv > 10000000)
		return dev_err_probe(hap->dev, -EINVAL,
				     "qcom,vmax-microvolt out of range: %u\n",
				     vmax_uv);
	hap->vmax_mv = vmax_uv / 1000;

	rc = of_property_read_u32(np, "qcom,lra-period-us", &tlra_us);
	if (rc)
		return dev_err_probe(hap->dev, rc,
				     "missing qcom,lra-period-us\n");
	if (tlra_us < TLRA_MIN_US || tlra_us > TLRA_MAX_US)
		return dev_err_probe(hap->dev, -EINVAL,
				     "qcom,lra-period-us out of range: %u\n",
				     tlra_us);
	hap->t_lra_us = tlra_us;

	return 0;
}

static void qcom_haptics_stop_action(void *data)
{
	struct qcom_spmi_haptics *hap = data;

	WRITE_ONCE(hap->magnitude, 0);
	disable_work_sync(&hap->play_work);

	mutex_lock(&hap->lock);
	qcom_haptics_stop_locked(hap);
	mutex_unlock(&hap->lock);
}

static int qcom_spmi_haptics_probe(struct platform_device *pdev)
{
	struct qcom_spmi_haptics *hap;
	struct input_dev *input;
	int rc;

	hap = devm_kzalloc_obj(&pdev->dev, *hap);
	if (!hap)
		return -ENOMEM;

	hap->dev = &pdev->dev;
	mutex_init(&hap->lock);
	INIT_WORK(&hap->play_work, qcom_haptics_play_work);

	hap->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!hap->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "failed to get parent SPMI regmap\n");

	rc = qcom_haptics_parse_dt(hap);
	if (rc)
		return rc;

	rc = qcom_haptics_hw_init(hap);
	if (rc)
		return dev_err_probe(&pdev->dev, rc,
				     "failed to initialize haptics hardware\n");

	/*
	 * Register teardown action before input_register_device() so devm LIFO
	 * unregisters the input device first (closing userspace handles) and
	 * then disables play_work and stops hardware with zero race window.
	 */
	rc = devm_add_action_or_reset(&pdev->dev, qcom_haptics_stop_action, hap);
	if (rc)
		return rc;

	input = devm_input_allocate_device(&pdev->dev);
	if (!input)
		return -ENOMEM;

	input->name = "qcom-spmi-haptics";
	input->phys = "qcom-spmi-haptics/input0";
	input->id.bustype = BUS_HOST;
	input->id.version = 1;
	input->close = qcom_haptics_close;
	input_set_drvdata(input, hap);
	input_set_capability(input, EV_FF, FF_RUMBLE);

	rc = input_ff_create_memless(input, NULL, qcom_haptics_play_effect);
	if (rc)
		return dev_err_probe(&pdev->dev, rc,
				     "failed to create ff-memless device\n");

	hap->input = input;
	platform_set_drvdata(pdev, hap);

	rc = input_register_device(input);
	if (rc)
		return dev_err_probe(&pdev->dev, rc,
				     "failed to register input device\n");

	return 0;
}

static int qcom_spmi_haptics_suspend(struct device *dev)
{
	struct qcom_spmi_haptics *hap = dev_get_drvdata(dev);

	WRITE_ONCE(hap->magnitude, 0);
	disable_work_sync(&hap->play_work);

	mutex_lock(&hap->lock);
	qcom_haptics_stop_locked(hap);
	mutex_unlock(&hap->lock);

	return 0;
}

static int qcom_spmi_haptics_resume(struct device *dev)
{
	struct qcom_spmi_haptics *hap = dev_get_drvdata(dev);

	enable_work(&hap->play_work);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_spmi_haptics_pm_ops,
				qcom_spmi_haptics_suspend,
				qcom_spmi_haptics_resume);

static const struct of_device_id qcom_spmi_haptics_of_match[] = {
	{ .compatible = "qcom,pmih0108-haptics" },
	{ .compatible = "qcom,spmi-haptics" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_spmi_haptics_of_match);

static struct platform_driver qcom_spmi_haptics_driver = {
	.probe = qcom_spmi_haptics_probe,
	.driver = {
		.name = "qcom-spmi-haptics",
		.pm = pm_sleep_ptr(&qcom_spmi_haptics_pm_ops),
		.of_match_table = qcom_spmi_haptics_of_match,
	},
};
module_platform_driver(qcom_spmi_haptics_driver);

MODULE_DESCRIPTION("Qualcomm SPMI PMIC haptics driver (HAP530_HV)");
MODULE_LICENSE("GPL");

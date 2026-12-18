// SPDX-License-Identifier: GPL-2.0
/*
 * TI BQ25710 SMBus Narrow VDC buck-boost battery charger driver
 *
 * Driver for the BQ25710 charger used on the Samsung Galaxy Book Go
 * (SC7180, SMBus address 0x09). It exposes charger status, ADC measurements
 * and charge limits through the power supply class, and periodically refreshes
 * the charge registers to keep the 175 s watchdog from stopping charging.
 *
 * It also monitors the SBS battery (monitored-battery): charge voltage and
 * current follow the battery gauge requests capped by the device tree values,
 * and charging stops when the battery is full, its temperature is outside the
 * configured range, or the gauge asks for zero or out-of-range limits.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* BQ25710 registers (SMBus 16-bit little-endian values). */
#define BQ25710_REG_CHARGE_OPTION_0	0x12
#define BQ25710_REG_CHARGE_CURRENT	0x14
#define BQ25710_REG_MAX_CHARGE_VOLTAGE	0x15
#define BQ25710_REG_CHARGER_STATUS	0x20
#define BQ25710_REG_ADC_IBAT		0x24
#define BQ25710_REG_ADC_VSYS_VBAT	0x26
#define BQ25710_REG_ADC_OPTION		0x35
#define BQ25710_REG_MANUFACTURER_ID	0xfe
#define BQ25710_REG_DEVICE_ID		0xff

#define BQ25710_MANUFACTURER_ID_VALUE	0x0040
#define BQ25710_DEVICE_ID_VALUE		0x0089

/* ChargeOption0 (0x12). */
#define BQ25710_CHARGE_OPTION_0_EN_LWPWR	BIT(15)

/* ChargeCurrent (0x14): bits 12:6, 64 mA/LSB, range 0..8128 mA. */
#define BQ25710_CHARGE_CURRENT_MASK		GENMASK(12, 6)
#define BQ25710_CHARGE_CURRENT_STEP_MA		64
#define BQ25710_CHARGE_CURRENT_MAX_MA		8128

/* MaxChargeVoltage (0x15): bits 14:3, 8 mV/LSB, range 1.024..19.2 V. */
#define BQ25710_MAX_CHARGE_VOLTAGE_MASK		GENMASK(14, 3)
#define BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV	8
#define BQ25710_CHARGE_VOLTAGE_MIN_MV		1024
#define BQ25710_CHARGE_VOLTAGE_MAX_MV		19200

/* ChargerStatus (0x20). */
#define BQ25710_STATUS_AC_STAT			BIT(15)
#define BQ25710_STATUS_IN_FCHRG			BIT(10)
#define BQ25710_STATUS_IN_PCHRG			BIT(9)
#define BQ25710_STATUS_FAULT_ACOV		BIT(7)
#define BQ25710_STATUS_FAULT_BATOC		BIT(6)
#define BQ25710_STATUS_FAULT_ACOC		BIT(5)
#define BQ25710_STATUS_SYSOVP_STAT		BIT(4)

/* ADCOption (0x35). */
#define BQ25710_ADC_OPTION_CONV			BIT(15)
#define BQ25710_ADC_OPTION_START		BIT(14)
#define BQ25710_ADC_OPTION_EN_VBAT		BIT(0)
#define BQ25710_ADC_OPTION_EN_ICHG		BIT(2)
#define BQ25710_ADC_OPTION_EN_IDCHG		BIT(3)

/* ADCIBAT (0x24) and ADCVSYSVBAT (0x26), 10 mOhm sense resistor. */
#define BQ25710_ADC_IBAT_ICHG_MASK		GENMASK(14, 8)
#define BQ25710_ADC_IBAT_IDCHG_MASK		GENMASK(6, 0)
#define BQ25710_ADC_IBAT_ICHG_STEP_MA		64
#define BQ25710_ADC_IBAT_IDCHG_STEP_MA		256
#define BQ25710_ADC_VBAT_MASK			GENMASK(7, 0)
#define BQ25710_ADC_VOLTAGE_OFFSET_MV		2880
#define BQ25710_ADC_VOLTAGE_STEP_MV		64

/* Book Go defaults; can be lowered in the device tree. */
#define BQ25710_DEFAULT_CHARGE_VOLTAGE_MV	8760
#define BQ25710_DEFAULT_CHARGE_CURRENT_MA	2048
#define BQ25710_DEFAULT_TEMP_MIN_C		0
#define BQ25710_DEFAULT_TEMP_MAX_C		45
#define BQ25710_TEMP_LIMIT_MAX_C		100

/* Battery gauge request limits, matching the bookgo-charge rules. */
#define BQ25710_SBS_VOLTAGE_MIN_MV		8000
#define BQ25710_SBS_VOLTAGE_MAX_MV		8900
#define BQ25710_SBS_CURRENT_MAX_MA		0xffff

/* power_supply temperature is in 0.1 degrees Celsius. */
#define BQ25710_TEMP_PER_C			10

/* Feed the watchdog (175 s at POR) well before it expires. */
#define BQ25710_WATCHDOG_INTERVAL_MS		60000
#define BQ25710_ADC_CONVERSION_MS		20

struct bq25710_charger {
	struct i2c_client *client;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *battery;
	struct mutex lock;	/* protects regmap access and cached values */
	unsigned int charge_voltage_mv;		/* sysfs cap, <= max */
	unsigned int charge_current_ma;		/* sysfs cap, <= max */
	unsigned int charge_voltage_max_mv;	/* DT cap */
	unsigned int charge_current_max_ma;	/* DT cap */
	unsigned int applied_voltage_mv;		/* last values written */
	unsigned int applied_current_ma;
	bool have_applied;
	int temp_min_c;
	int temp_max_c;
	unsigned int battery_voltage_uv;
	int battery_current_ua;
	struct delayed_work watchdog_work;
};

static const struct regmap_config bq25710_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = BQ25710_REG_DEVICE_ID,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
};

/*
 * Program MaxChargeVoltage before ChargeCurrent, as required by the datasheet.
 * The caller must hold bq->lock.
 */
static int bq25710_write_limits(struct bq25710_charger *bq,
				unsigned int voltage_mv, unsigned int current_ma)
{
	unsigned int reg;
	int ret;

	reg = FIELD_PREP(BQ25710_MAX_CHARGE_VOLTAGE_MASK,
			 voltage_mv / BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV);
	ret = regmap_write(bq->regmap, BQ25710_REG_MAX_CHARGE_VOLTAGE, reg);
	if (ret)
		return ret;

	reg = FIELD_PREP(BQ25710_CHARGE_CURRENT_MASK,
			 current_ma / BQ25710_CHARGE_CURRENT_STEP_MA);
	return regmap_write(bq->regmap, BQ25710_REG_CHARGE_CURRENT, reg);
}

/* The caller must hold bq->lock. */
static int bq25710_read_charge_voltage(struct bq25710_charger *bq, int *uV)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(bq->regmap, BQ25710_REG_MAX_CHARGE_VOLTAGE, &reg);
	if (ret)
		return ret;

	*uV = FIELD_GET(BQ25710_MAX_CHARGE_VOLTAGE_MASK, reg) *
	      BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV * 1000;
	return 0;
}

/* The caller must hold bq->lock. */
static int bq25710_read_charge_current(struct bq25710_charger *bq, int *uA)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(bq->regmap, BQ25710_REG_CHARGE_CURRENT, &reg);
	if (ret)
		return ret;

	*uA = FIELD_GET(BQ25710_CHARGE_CURRENT_MASK, reg) *
	      BQ25710_CHARGE_CURRENT_STEP_MA * 1000;
	return 0;
}

/*
 * Read the SBS battery and update the charger limits. Charging follows the
 * gauge requests, capped by the DT limits and the sysfs caps, and stops when
 * the battery is full, out of the allowed temperature range, absent, or asks
 * for zero or out-of-range limits. The caller must hold bq->lock and sends
 * power_supply_changed() after unlocking when *changed is set.
 */
static int bq25710_update_charge(struct bq25710_charger *bq, bool *changed)
{
	struct device *dev = &bq->client->dev;
	union power_supply_propval val;
	unsigned int voltage_mv, current_ma = 0;
	const char *stop_reason = NULL;
	int ret, temp;

	*changed = false;
	voltage_mv = (bq->charge_voltage_mv / BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV) *
		     BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV;

	ret = power_supply_get_property(bq->battery, POWER_SUPPLY_PROP_PRESENT,
					&val);
	if (ret) {
		dev_warn_ratelimited(dev, "failed to read battery presence: %d\n",
				     ret);
		stop_reason = "battery presence read failed";
		goto apply;
	}
	if (!val.intval) {
		stop_reason = "battery not present";
		goto apply;
	}

	/*
	 * CAPACITY_LEVEL reflects the SBS FULL_CHARGED bit directly, while
	 * sbs-battery rewrites STATUS to CHARGING/DISCHARGING based on
	 * CURRENT_NOW. Check both so an uninitialized gauge with no current is
	 * also treated as full.
	 */
	ret = power_supply_get_property(bq->battery,
					POWER_SUPPLY_PROP_CAPACITY_LEVEL, &val);
	if (ret) {
		dev_warn_ratelimited(dev,
				     "failed to read battery capacity level: %d\n",
				     ret);
		stop_reason = "battery capacity level read failed";
		goto apply;
	}
	if (val.intval == POWER_SUPPLY_CAPACITY_LEVEL_FULL) {
		stop_reason = "battery fully charged";
		goto apply;
	}

	ret = power_supply_get_property(bq->battery, POWER_SUPPLY_PROP_STATUS,
					&val);
	if (ret) {
		dev_warn_ratelimited(dev, "failed to read battery status: %d\n",
				     ret);
		stop_reason = "battery status read failed";
		goto apply;
	}
	if (val.intval == POWER_SUPPLY_STATUS_FULL) {
		stop_reason = "battery fully charged";
		goto apply;
	}

	ret = power_supply_get_property(bq->battery, POWER_SUPPLY_PROP_TEMP, &val);
	if (ret) {
		dev_warn_ratelimited(dev,
				     "failed to read battery temperature: %d\n", ret);
		stop_reason = "battery temperature read failed";
		goto apply;
	}
	temp = val.intval;
	if (temp < bq->temp_min_c * BQ25710_TEMP_PER_C ||
	    temp > bq->temp_max_c * BQ25710_TEMP_PER_C) {
		dev_dbg(dev, "battery temperature %d (0.1 C) outside %d..%d C\n",
			temp, bq->temp_min_c, bq->temp_max_c);
		stop_reason = "battery temperature out of range";
		goto apply;
	}

	ret = power_supply_get_property(bq->battery,
			POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX, &val);
	if (ret) {
		dev_warn_ratelimited(dev,
				     "failed to read battery charge current request: %d\n",
				     ret);
		stop_reason = "battery current request read failed";
		goto apply;
	}
	if (val.intval <= 0 ||
	    val.intval >= BQ25710_SBS_CURRENT_MAX_MA * 1000) {
		stop_reason = "battery requested no charge current";
		goto apply;
	}
	current_ma = val.intval / 1000;

	ret = power_supply_get_property(bq->battery,
			POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX, &val);
	if (ret) {
		dev_warn_ratelimited(dev,
				     "failed to read battery charge voltage request: %d\n",
				     ret);
		stop_reason = "battery voltage request read failed";
		goto apply;
	}
	if (val.intval < BQ25710_SBS_VOLTAGE_MIN_MV * 1000 ||
	    val.intval > BQ25710_SBS_VOLTAGE_MAX_MV * 1000) {
		stop_reason = "battery requested voltage out of range";
		goto apply;
	}
	voltage_mv = val.intval / 1000;

	voltage_mv = min(voltage_mv, bq->charge_voltage_mv);
	current_ma = min(current_ma, bq->charge_current_ma);

apply:
	if (stop_reason)
		current_ma = 0;
	voltage_mv = (voltage_mv / BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV) *
		     BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV;
	current_ma = (current_ma / BQ25710_CHARGE_CURRENT_STEP_MA) *
		     BQ25710_CHARGE_CURRENT_STEP_MA;

	ret = bq25710_write_limits(bq, voltage_mv, current_ma);
	if (ret)
		return ret;
	if (bq->have_applied &&
	    bq->applied_voltage_mv == voltage_mv &&
	    bq->applied_current_ma == current_ma)
		return 0;

	if (current_ma)
		dev_info(dev, "charging at %u mV, %u mA\n", voltage_mv,
			 current_ma);
	else if (stop_reason)
		dev_info(dev, "charging stopped: %s\n", stop_reason);
	else
		dev_info(dev, "charging stopped: charge current is zero\n");
	bq->applied_voltage_mv = voltage_mv;
	bq->applied_current_ma = current_ma;
	bq->have_applied = true;
	*changed = true;
	return 0;
}

/*
 * Read VBAT and IBAT through the ADC. The ADC does not work in low power
 * mode, so leave low power mode for the short conversion and restore it
 * afterwards. The caller must hold bq->lock.
 */
static int bq25710_refresh_measurements(struct bq25710_charger *bq)
{
	unsigned int option0, vsys_vbat, ibat;
	bool restore_lpm = false;
	int ret;

	ret = regmap_read(bq->regmap, BQ25710_REG_CHARGE_OPTION_0, &option0);
	if (ret)
		return ret;

	if (option0 & BQ25710_CHARGE_OPTION_0_EN_LWPWR) {
		ret = regmap_update_bits(bq->regmap, BQ25710_REG_CHARGE_OPTION_0,
					 BQ25710_CHARGE_OPTION_0_EN_LWPWR, 0);
		if (ret)
			return ret;
		restore_lpm = true;
	}

	ret = regmap_update_bits(bq->regmap, BQ25710_REG_ADC_OPTION,
		BQ25710_ADC_OPTION_CONV | BQ25710_ADC_OPTION_START |
		BQ25710_ADC_OPTION_EN_VBAT | BQ25710_ADC_OPTION_EN_ICHG |
		BQ25710_ADC_OPTION_EN_IDCHG,
		BQ25710_ADC_OPTION_START | BQ25710_ADC_OPTION_EN_VBAT |
		BQ25710_ADC_OPTION_EN_ICHG | BQ25710_ADC_OPTION_EN_IDCHG);
	if (ret)
		goto restore_lpm;

	msleep(BQ25710_ADC_CONVERSION_MS);

	ret = regmap_read(bq->regmap, BQ25710_REG_ADC_VSYS_VBAT, &vsys_vbat);
	if (ret)
		goto restore_lpm;

	ret = regmap_read(bq->regmap, BQ25710_REG_ADC_IBAT, &ibat);
	if (ret)
		goto restore_lpm;

	bq->battery_voltage_uv =
		(BQ25710_ADC_VOLTAGE_OFFSET_MV +
		 FIELD_GET(BQ25710_ADC_VBAT_MASK, vsys_vbat) *
		 BQ25710_ADC_VOLTAGE_STEP_MV) * 1000;

	if (FIELD_GET(BQ25710_ADC_IBAT_ICHG_MASK, ibat))
		bq->battery_current_ua =
			FIELD_GET(BQ25710_ADC_IBAT_ICHG_MASK, ibat) *
			BQ25710_ADC_IBAT_ICHG_STEP_MA * 1000;
	else if (FIELD_GET(BQ25710_ADC_IBAT_IDCHG_MASK, ibat))
		bq->battery_current_ua =
			-(int)(FIELD_GET(BQ25710_ADC_IBAT_IDCHG_MASK, ibat) *
			       BQ25710_ADC_IBAT_IDCHG_STEP_MA * 1000);
	else
		bq->battery_current_ua = 0;

restore_lpm:
	if (restore_lpm) {
		int restore_ret;

		restore_ret = regmap_update_bits(bq->regmap,
			BQ25710_REG_CHARGE_OPTION_0,
			BQ25710_CHARGE_OPTION_0_EN_LWPWR,
			BQ25710_CHARGE_OPTION_0_EN_LWPWR);
		if (!ret)
			ret = restore_ret;
	}

	return ret;
}

static int bq25710_get_status_register(struct bq25710_charger *bq,
				       unsigned int *status)
{
	int ret;

	mutex_lock(&bq->lock);
	ret = regmap_read(bq->regmap, BQ25710_REG_CHARGER_STATUS, status);
	mutex_unlock(&bq->lock);
	return ret;
}

static int bq25710_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct bq25710_charger *bq = power_supply_get_drvdata(psy);
	unsigned int status;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Texas Instruments";
		return 0;

	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "bq25710";
		return 0;

	case POWER_SUPPLY_PROP_STATUS:
		ret = bq25710_get_status_register(bq, &status);
		if (ret)
			return ret;
		if (!(status & BQ25710_STATUS_AC_STAT))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (status & (BQ25710_STATUS_IN_FCHRG |
				   BQ25710_STATUS_IN_PCHRG))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;

	case POWER_SUPPLY_PROP_ONLINE:
		ret = bq25710_get_status_register(bq, &status);
		if (ret)
			return ret;
		val->intval = !!(status & BQ25710_STATUS_AC_STAT);
		return 0;

	case POWER_SUPPLY_PROP_HEALTH:
		ret = bq25710_get_status_register(bq, &status);
		if (ret)
			return ret;
		if (status & (BQ25710_STATUS_FAULT_ACOV |
			      BQ25710_STATUS_SYSOVP_STAT))
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if (status & (BQ25710_STATUS_FAULT_BATOC |
				   BQ25710_STATUS_FAULT_ACOC))
			val->intval = POWER_SUPPLY_HEALTH_OVERCURRENT;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		mutex_lock(&bq->lock);
		val->intval = bq->battery_voltage_uv;
		mutex_unlock(&bq->lock);
		return 0;

	case POWER_SUPPLY_PROP_CURRENT_NOW:
		mutex_lock(&bq->lock);
		val->intval = bq->battery_current_ua;
		mutex_unlock(&bq->lock);
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		mutex_lock(&bq->lock);
		ret = bq25710_read_charge_voltage(bq, &val->intval);
		mutex_unlock(&bq->lock);
		return ret;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		mutex_lock(&bq->lock);
		ret = bq25710_read_charge_current(bq, &val->intval);
		mutex_unlock(&bq->lock);
		return ret;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		mutex_lock(&bq->lock);
		val->intval = bq->charge_voltage_max_mv * 1000;
		mutex_unlock(&bq->lock);
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		mutex_lock(&bq->lock);
		val->intval = bq->charge_current_max_ma * 1000;
		mutex_unlock(&bq->lock);
		return 0;

	default:
		return -EINVAL;
	}
}

static int bq25710_set_property(struct power_supply *psy,
				enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct bq25710_charger *bq = power_supply_get_drvdata(psy);
	unsigned int old, value;
	bool changed = false;
	int ret;

	if (val->intval < 0)
		return -EINVAL;

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		value = clamp_t(unsigned int, val->intval / 1000,
				BQ25710_CHARGE_VOLTAGE_MIN_MV,
				bq->charge_voltage_max_mv);
		value = (value / BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV) *
			BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV;

		mutex_lock(&bq->lock);
		old = bq->charge_voltage_mv;
		bq->charge_voltage_mv = value;
		ret = bq25710_update_charge(bq, &changed);
		if (ret)
			bq->charge_voltage_mv = old;
		mutex_unlock(&bq->lock);
		if (ret)
			return ret;
		if (changed)
			power_supply_changed(bq->psy);
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		value = clamp_t(unsigned int, val->intval / 1000, 0,
				bq->charge_current_max_ma);
		value = (value / BQ25710_CHARGE_CURRENT_STEP_MA) *
			BQ25710_CHARGE_CURRENT_STEP_MA;

		mutex_lock(&bq->lock);
		old = bq->charge_current_ma;
		bq->charge_current_ma = value;
		ret = bq25710_update_charge(bq, &changed);
		if (ret)
			bq->charge_current_ma = old;
		mutex_unlock(&bq->lock);
		if (ret)
			return ret;
		if (changed)
			power_supply_changed(bq->psy);
		return 0;

	default:
		return -EINVAL;
	}
}

static int bq25710_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static const enum power_supply_property bq25710_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
};

static const struct power_supply_desc bq25710_psy_desc = {
	.name = "bq25710-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = bq25710_properties,
	.num_properties = ARRAY_SIZE(bq25710_properties),
	.get_property = bq25710_get_property,
	.set_property = bq25710_set_property,
	.property_is_writeable = bq25710_property_is_writeable,
};

static void bq25710_watchdog_work(struct work_struct *work)
{
	struct bq25710_charger *bq = container_of(work,
		struct bq25710_charger, watchdog_work.work);
	bool changed = false;
	int ret;

	mutex_lock(&bq->lock);
	ret = bq25710_update_charge(bq, &changed);
	if (!ret)
		ret = bq25710_refresh_measurements(bq);
	mutex_unlock(&bq->lock);

	if (changed)
		power_supply_changed(bq->psy);
	if (ret)
		dev_warn(&bq->client->dev, "charger refresh failed: %d\n", ret);

	schedule_delayed_work(&bq->watchdog_work,
			      msecs_to_jiffies(BQ25710_WATCHDOG_INTERVAL_MS));
}

static void bq25710_cancel_work(void *data)
{
	struct bq25710_charger *bq = data;

	cancel_delayed_work_sync(&bq->watchdog_work);
}

static int bq25710_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct bq25710_charger *bq;
	unsigned int id;
	bool changed = false;
	u32 prop;
	int ret;

	bq = devm_kzalloc(dev, sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;

	bq->client = client;
	mutex_init(&bq->lock);
	INIT_DELAYED_WORK(&bq->watchdog_work, bq25710_watchdog_work);

	bq->regmap = devm_regmap_init_i2c(client, &bq25710_regmap_config);
	if (IS_ERR(bq->regmap))
		return dev_err_probe(dev, PTR_ERR(bq->regmap),
				     "failed to initialize regmap\n");

	i2c_set_clientdata(client, bq);

	ret = regmap_read(bq->regmap, BQ25710_REG_MANUFACTURER_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read manufacturer ID\n");
	if (id != BQ25710_MANUFACTURER_ID_VALUE)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected manufacturer ID 0x%04x\n", id);

	ret = regmap_read(bq->regmap, BQ25710_REG_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device ID\n");
	if (id != BQ25710_DEVICE_ID_VALUE)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected device ID 0x%04x\n", id);

	bq->charge_voltage_max_mv = BQ25710_DEFAULT_CHARGE_VOLTAGE_MV;
	ret = device_property_read_u32(dev, "ti,charge-voltage-microvolt", &prop);
	if (!ret) {
		if (prop < BQ25710_CHARGE_VOLTAGE_MIN_MV * 1000 ||
		    prop > BQ25710_CHARGE_VOLTAGE_MAX_MV * 1000)
			return dev_err_probe(dev, -EINVAL,
				"ti,charge-voltage-microvolt out of range\n");
		bq->charge_voltage_max_mv =
			(prop / 1000 / BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV) *
			BQ25710_MAX_CHARGE_VOLTAGE_STEP_MV;
	}

	bq->charge_current_max_ma = BQ25710_DEFAULT_CHARGE_CURRENT_MA;
	ret = device_property_read_u32(dev, "ti,charge-current-microamp", &prop);
	if (!ret) {
		if (prop > BQ25710_CHARGE_CURRENT_MAX_MA * 1000)
			return dev_err_probe(dev, -EINVAL,
				"ti,charge-current-microamp out of range\n");
		bq->charge_current_max_ma =
			(prop / 1000 / BQ25710_CHARGE_CURRENT_STEP_MA) *
			BQ25710_CHARGE_CURRENT_STEP_MA;
	}

	bq->temp_min_c = BQ25710_DEFAULT_TEMP_MIN_C;
	ret = device_property_read_u32(dev, "ti,charge-temp-min-celsius", &prop);
	if (!ret) {
		if (prop > BQ25710_TEMP_LIMIT_MAX_C)
			return dev_err_probe(dev, -EINVAL,
				"ti,charge-temp-min-celsius out of range\n");
		bq->temp_min_c = prop;
	}

	bq->temp_max_c = BQ25710_DEFAULT_TEMP_MAX_C;
	ret = device_property_read_u32(dev, "ti,charge-temp-max-celsius", &prop);
	if (!ret) {
		if (prop > BQ25710_TEMP_LIMIT_MAX_C)
			return dev_err_probe(dev, -EINVAL,
				"ti,charge-temp-max-celsius out of range\n");
		bq->temp_max_c = prop;
	}

	if (bq->temp_min_c >= bq->temp_max_c)
		return dev_err_probe(dev, -EINVAL,
				     "invalid battery temperature range\n");

	bq->battery = devm_power_supply_get_by_reference(dev,
							 "monitored-battery");
	if (IS_ERR(bq->battery))
		return dev_err_probe(dev, PTR_ERR(bq->battery),
				     "failed to get monitored battery\n");
	if (!bq->battery)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "monitored battery is not ready\n");

	bq->charge_voltage_mv = bq->charge_voltage_max_mv;
	bq->charge_current_ma = bq->charge_current_max_ma;

	ret = bq25710_update_charge(bq, &changed);
	if (ret)
		return dev_err_probe(dev, ret, "failed to program charge limits\n");

	ret = bq25710_refresh_measurements(bq);
	if (ret)
		dev_warn(dev, "initial ADC read failed: %d\n", ret);

	psy_cfg.drv_data = bq;
	psy_cfg.fwnode = dev_fwnode(dev);
	bq->psy = devm_power_supply_register(dev, &bq25710_psy_desc, &psy_cfg);
	if (IS_ERR(bq->psy))
		return dev_err_probe(dev, PTR_ERR(bq->psy),
				     "failed to register power supply\n");

	ret = devm_add_action_or_reset(dev, bq25710_cancel_work, bq);
	if (ret)
		return ret;

	schedule_delayed_work(&bq->watchdog_work,
			      msecs_to_jiffies(BQ25710_WATCHDOG_INTERVAL_MS));

	dev_info(dev, "BQ25710 charger registered (caps %u mV, %u mA, temp %d..%d C)\n",
		 bq->charge_voltage_max_mv, bq->charge_current_max_ma,
		 bq->temp_min_c, bq->temp_max_c);
	return 0;
}

static const struct of_device_id bq25710_of_match[] = {
	{ .compatible = "ti,bq25710" },
	{ }
};
MODULE_DEVICE_TABLE(of, bq25710_of_match);

static const struct i2c_device_id bq25710_i2c_id[] = {
	{ "bq25710" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bq25710_i2c_id);

static struct i2c_driver bq25710_driver = {
	.driver = {
		.name = "bq25710-charger",
		.of_match_table = bq25710_of_match,
	},
	.probe = bq25710_probe,
	.id_table = bq25710_i2c_id,
};
module_i2c_driver(bq25710_driver);

MODULE_DESCRIPTION("TI BQ25710 battery charger driver");
MODULE_LICENSE("GPL");

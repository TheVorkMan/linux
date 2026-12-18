// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MM005 USB Type-C and USB Power Delivery controller driver
 *
 * The S2MM005 firmware runs the Type-C and PD policy engines. This driver
 * polls the controller over I2C, reports Type-C state, controls the 5 V
 * source switch, selects a PD sink contract through the firmware mailbox
 * and drives DisplayPort alternate mode together with an external mux.
 *
 * Register layout and mailbox commands come from Samsung's GPL-2.0-or-later
 * OSRC drivers/ccic sources (s2mm005.c, s2mm005_cc.c, s2mm005_pd.c,
 * ccic_alternate.c, s2mm005_usbpd_interface.c). The mailbox sequences for
 * the Book Go charger and DisplayPort paths were verified with the
 * bookgo-usbc-power userspace tool.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/usb/pd.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

/* S2MM005 external SRAM register map from OSRC include/linux/ccic/s2mm005.h */
#define S2MM005_REG_CMD			0x0010
#define S2MM005_REG_RSP			0x0014
#define S2MM005_REG_FUNC_STATE		0x0020
#define S2MM005_REG_SINK_CAPS		0x0220
#define S2MM005_REG_ACTIVE_RDO		0x0244
#define S2MM005_REG_SRC_CAPS		0x0260

/* Alternate mode response registers from OSRC ccic_alternate.h */
#define S2MM005_REG_DISCOVER_MODES	0x0560
#define S2MM005_REG_ENTER_MODE		0x0580
#define S2MM005_REG_ATTENTION		0x05c0
#define S2MM005_REG_DP_STATUS		0x0600
#define S2MM005_REG_DP_CONFIGURE	0x0620

/* FUNC_STATE byte 3 flags */
#define S2MM005_FUNC_ATTACHED		BIT(0)
#define S2MM005_FUNC_IS_SOURCE		BIT(1)
#define S2MM005_FUNC_IS_DFP		BIT(2)

/* PD policy engine states used by the mailbox */
#define S2MM005_STATE_SRC_MAX		15
#define S2MM005_STATE_SNK_READY		21

/* Mailbox commands (register 0x0010) */
#define S2MM005_MODE_INTERFACE		0x03
#define S2MM005_MODE_INT_CLEAR		0x01
#define S2MM005_PDO_SELECT		0x03
#define S2MM005_PD_NEXT_STATE		0x02
#define S2MM005_DP_ALT_MODE_REQ		0x30
#define S2MM005_DP_ALT_MODE_ENTER	0x32
#define S2MM005_CONSUMER_SWITCH_GET	0x92
#define S2MM005_CONSUMER_SWITCH_ON	0x91
#define S2MM005_STATE_SNK_WAIT_CAPS	0x11

/* Book Go sink policy: highest fixed source PDO up to 15 V */
#define S2MM005_MAX_CHARGE_MV		15000
#define S2MM005_VSAFE5V_MV		5000

#define S2MM005_POLL_MS			500
#define S2MM005_SETTLE_MS		6000
#define S2MM005_CONSUMER_DELAY_MS	1000
#define S2MM005_CONSUMER_RETRY_MS	3000
#define S2MM005_PDO_RETRY_MS		5000
#define S2MM005_PDO_ACK_MS		2000
#define S2MM005_DP_STEP_MS		2000
#define S2MM005_DP_MAX_TRIES		6

/* reply bytes expected from the controller for acked VDM responses */
#define S2MM005_VDM_ACK_DISCOVER_MODES	0x43
#define S2MM005_VDM_ACK_ENTER_MODE	0x44
#define S2MM005_VDM_ACK_DP_STATUS	0x50
#define S2MM005_VDM_ACK_DP_CONFIGURE	0x51
#define S2MM005_VDM_ATTENTION		0x06

struct s2mm005 {
	struct i2c_client *client;
	struct mutex lock; /* protects cached state and I2C access */
	struct delayed_work work;
	bool suspended;

	struct device_node *connector;
	struct typec_port *port;
	struct typec_partner *partner;
	struct usb_power_delivery *pd;
	struct usb_power_delivery *partner_pd;
	struct usb_power_delivery_capabilities *source_caps;
	struct typec_mux *mux;
	struct typec_altmode dp_alt;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;

	struct gpio_desc *vbus_gpio;
	struct gpio_desc *orientation_gpio;
	u32 muic_addr;
	bool dp_altmode;

	bool attached;
	enum typec_role power_role;
	enum typec_data_role data_role;
	enum typec_orientation orientation;
	u8 pd_state;

	bool vbus_on;
	bool vbus_hold;
	unsigned long vbus_hold_start;

	bool nopd_wait;
	unsigned long nopd_start;
	bool consumer_on;
	bool consumer_cmd_pending;
	unsigned long consumer_cmd_at;
	unsigned long pd_ready_at;
	u32 requested_pdo;
	unsigned long pd_request_at;
	unsigned long pd_ack_at;
	u32 voltage_uv;
	u32 current_ua;

	unsigned long mux_mode;
	bool dp_configured;
	bool dp_mux_active;
	u8 dp_pin_assign;
	u8 dp_tries;
	unsigned long dp_next_at;
	int dp_hpd;
	u32 dp_status;
};

static int s2mm005_read(struct s2mm005 *pdic, u16 reg, void *buf, size_t len)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{
			.addr = pdic->client->addr,
			.len = sizeof(addr),
			.buf = addr,
		},
		{
			.addr = pdic->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret, attempt;

	/*
	 * An idle S2MM005 NAKs the first transfer after roughly two seconds
	 * without bus traffic and answers the immediate retry.
	 */
	for (attempt = 0; attempt < 2; attempt++) {
		ret = i2c_transfer(pdic->client->adapter, msgs,
				   ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs))
			return 0;
		if (ret >= 0)
			ret = -EIO;
		if (attempt == 0)
			usleep_range(1000, 2000);
	}

	return ret;
}

static int s2mm005_write(struct s2mm005 *pdic, u16 reg, const void *buf,
			 size_t len)
{
	u8 data[2 + 16];
	int ret, attempt, total;

	if (len > sizeof(data) - 2)
		return -EINVAL;

	data[0] = reg >> 8;
	data[1] = reg & 0xff;
	memcpy(data + 2, buf, len);
	total = len + 2;

	for (attempt = 0; attempt < 2; attempt++) {
		ret = i2c_master_send(pdic->client, data, total);
		if (ret == total)
			return 0;
		if (ret >= 0)
			ret = -EIO;
		if (attempt == 0)
			usleep_range(1000, 2000);
	}

	return ret;
}

static int s2mm005_command(struct s2mm005 *pdic, const u8 *cmd, size_t len)
{
	return s2mm005_write(pdic, S2MM005_REG_CMD, cmd, len);
}

static void s2mm005_ack(struct s2mm005 *pdic)
{
	u8 clear = S2MM005_MODE_INT_CLEAR;
	int i;

	for (i = 0; pdic->muic_addr && i < 2; i++) {
		u8 reg = 0x03 + i;
		u8 val;
		struct i2c_msg msgs[2] = {
			{
				.addr = pdic->muic_addr,
				.len = 1,
				.buf = &reg,
			},
			{
				.addr = pdic->muic_addr,
				.flags = I2C_M_RD,
				.len = 1,
				.buf = &val,
			},
		};

		/* Reading INT1/INT2 acknowledges the SM5508 MUIC. */
		i2c_transfer(pdic->client->adapter, msgs, ARRAY_SIZE(msgs));
	}

	if (s2mm005_command(pdic, &clear, sizeof(clear)))
		dev_dbg(&pdic->client->dev, "failed to clear PD interrupt\n");
}

static int s2mm005_get_consumer(struct s2mm005 *pdic, bool *on)
{
	u8 cmd[2] = { S2MM005_MODE_INTERFACE,
		      S2MM005_CONSUMER_SWITCH_GET };
	u8 rsp[4];
	int ret;

	ret = s2mm005_command(pdic, cmd, sizeof(cmd));
	if (ret)
		return ret;

	ret = s2mm005_read(pdic, S2MM005_REG_RSP, rsp, sizeof(rsp));
	if (ret)
		return ret;

	*on = rsp[1] == 0x01;
	return 0;
}

static int s2mm005_enable_consumer(struct s2mm005 *pdic)
{
	u8 cmd[] = { S2MM005_MODE_INTERFACE,
		     S2MM005_CONSUMER_SWITCH_ON, 0x00, 0x01, 0x00, 0x02 };

	return s2mm005_command(pdic, cmd, sizeof(cmd));
}

static bool s2mm005_ensure_consumer(struct s2mm005 *pdic)
{
	bool on = false;
	int ret;

	ret = s2mm005_get_consumer(pdic, &on);
	if (ret)
		on = pdic->consumer_on;
	else
		pdic->consumer_on = on;

	if (on) {
		pdic->consumer_cmd_pending = false;
		return false;
	}

	if (pdic->consumer_cmd_pending &&
	    time_before(jiffies, pdic->consumer_cmd_at +
			msecs_to_jiffies(S2MM005_CONSUMER_RETRY_MS)))
		return false;

	if (s2mm005_enable_consumer(pdic)) {
		dev_warn_ratelimited(&pdic->client->dev,
				     "failed to enable consumer power path\n");
		return false;
	}

	s2mm005_ack(pdic);
	pdic->consumer_cmd_pending = true;
	pdic->consumer_cmd_at = jiffies;
	pdic->pd_ready_at = jiffies +
			    msecs_to_jiffies(S2MM005_CONSUMER_DELAY_MS);
	dev_info(&pdic->client->dev, "consumer power path enabled\n");
	return true;
}

static void s2mm005_report_power(struct s2mm005 *pdic, u32 mv, u32 ma)
{
	u32 uv = mv * 1000U;
	u32 ua = ma * 1000U;

	if (pdic->voltage_uv == uv && pdic->current_ua == ua)
		return;

	pdic->voltage_uv = uv;
	pdic->current_ua = ua;
	if (pdic->psy)
		power_supply_changed(pdic->psy);
}

static void s2mm005_update_mux(struct s2mm005 *pdic)
{
	struct typec_mux_state state = { };
	struct typec_displayport_data dp_data = { };
	unsigned long mode;
	int ret;

	if (!pdic->mux)
		return;

	if (pdic->dp_mux_active && pdic->dp_pin_assign) {
		mode = TYPEC_MODAL_STATE(pdic->dp_pin_assign);
		dp_data.status = pdic->dp_status;
		dp_data.conf = DP_CONF_UFP_U_AS_UFP_D |
			       DP_CONF_SET_PIN_ASSIGN(BIT(pdic->dp_pin_assign));
		state.alt = &pdic->dp_alt;
		state.data = &dp_data;
	} else {
		mode = TYPEC_STATE_USB;
	}

	if (pdic->mux_mode == mode)
		return;

	state.mode = mode;
	ret = typec_mux_set(pdic->mux, &state);
	if (ret) {
		dev_warn_ratelimited(&pdic->client->dev,
				     "failed to set Type-C mux mode %lx: %d\n",
				     mode, ret);
		return;
	}

	pdic->mux_mode = mode;
}

static void s2mm005_update_orientation(struct s2mm005 *pdic)
{
	enum typec_orientation orientation;
	int val, ret;

	if (!pdic->orientation_gpio)
		return;

	val = gpiod_get_value_cansleep(pdic->orientation_gpio);
	if (val < 0) {
		dev_dbg(&pdic->client->dev,
			"failed to read orientation GPIO: %d\n", val);
		return;
	}

	orientation = val ? TYPEC_ORIENTATION_NORMAL :
			    TYPEC_ORIENTATION_REVERSE;
	if (pdic->orientation == orientation)
		return;

	ret = typec_set_orientation(pdic->port, orientation);
	if (ret) {
		dev_warn_ratelimited(&pdic->client->dev,
				     "failed to set orientation: %d\n", ret);
		return;
	}
	pdic->orientation = orientation;
}

static void s2mm005_clear_orientation(struct s2mm005 *pdic)
{
	int ret;

	if (pdic->orientation == TYPEC_ORIENTATION_NONE)
		return;

	ret = typec_set_orientation(pdic->port, TYPEC_ORIENTATION_NONE);
	if (!ret)
		pdic->orientation = TYPEC_ORIENTATION_NONE;
}

static void s2mm005_reset_dp(struct s2mm005 *pdic)
{
	pdic->dp_configured = false;
	pdic->dp_mux_active = false;
	pdic->dp_pin_assign = 0;
	pdic->dp_hpd = -1;
	pdic->dp_status = 0;
}

static void s2mm005_unregister_partner_pd(struct s2mm005 *pdic)
{
	if (pdic->source_caps) {
		usb_power_delivery_unregister_capabilities(pdic->source_caps);
		pdic->source_caps = NULL;
	}

	if (pdic->partner_pd) {
		if (pdic->partner)
			typec_partner_set_usb_power_delivery(pdic->partner,
							     NULL);
		usb_power_delivery_unregister(pdic->partner_pd);
		pdic->partner_pd = NULL;
	}
}

static void s2mm005_detach(struct s2mm005 *pdic)
{
	if (!pdic->attached)
		return;

	dev_info(&pdic->client->dev, "detached\n");

	s2mm005_reset_dp(pdic);
	pdic->dp_tries = 0;
	pdic->dp_next_at = 0;

	/* Keep the external switch powered in USB 3.x mode for hot-plug. */
	s2mm005_update_mux(pdic);
	s2mm005_clear_orientation(pdic);

	s2mm005_unregister_partner_pd(pdic);
	if (pdic->partner) {
		typec_unregister_partner(pdic->partner);
		pdic->partner = NULL;
	}

	pdic->attached = false;
	pdic->power_role = TYPEC_SINK;
	pdic->data_role = TYPEC_DEVICE;
	typec_set_pwr_role(pdic->port, TYPEC_SINK);
	typec_set_data_role(pdic->port, TYPEC_DEVICE);
	pdic->nopd_wait = false;
	pdic->nopd_start = 0;
	pdic->consumer_on = false;
	pdic->consumer_cmd_pending = false;
	pdic->pd_ready_at = 0;
	pdic->requested_pdo = 0;
	pdic->pd_request_at = 0;
	pdic->pd_ack_at = 0;
	typec_set_pwr_opmode(pdic->port, TYPEC_PWR_MODE_USB);
	s2mm005_report_power(pdic, 0, 0);
	if (pdic->psy)
		power_supply_changed(pdic->psy);
}

static void s2mm005_handle_attach(struct s2mm005 *pdic, bool attached,
				  bool is_source, bool is_dfp)
{
	enum typec_role power_role = is_source ? TYPEC_SOURCE : TYPEC_SINK;
	enum typec_data_role data_role = is_dfp ? TYPEC_HOST : TYPEC_DEVICE;

	if (!attached) {
		if (pdic->attached)
			s2mm005_detach(pdic);
		return;
	}

	if (pdic->attached &&
	    (pdic->power_role != power_role || pdic->data_role != data_role))
		s2mm005_detach(pdic);

	if (!pdic->attached) {
		struct typec_partner_desc desc = {
			.usb_pd = power_role == TYPEC_SINK,
			.accessory = TYPEC_ACCESSORY_NONE,
			.pd_revision = 0x0300,
		};

		pdic->partner = typec_register_partner(pdic->port, &desc);
		if (IS_ERR(pdic->partner)) {
			dev_warn(&pdic->client->dev,
				 "failed to register Type-C partner: %ld\n",
				 PTR_ERR(pdic->partner));
			pdic->partner = NULL;
		}

		pdic->attached = true;
		pdic->power_role = power_role;
		pdic->data_role = data_role;
		typec_set_pwr_opmode(pdic->port, TYPEC_PWR_MODE_USB);
		dev_info(&pdic->client->dev, "attached as %s, state %u\n",
			 is_source ? "source" : "sink", pdic->pd_state);
		if (pdic->psy)
			power_supply_changed(pdic->psy);
	}

	typec_set_pwr_role(pdic->port, power_role);
	typec_set_data_role(pdic->port, data_role);
	s2mm005_update_orientation(pdic);
}

static void s2mm005_register_partner_pd(struct s2mm005 *pdic,
					const u32 *pdos, int count, u16 revision)
{
	struct usb_power_delivery_capabilities_desc caps = {
		.role = TYPEC_SOURCE,
	};
	struct usb_power_delivery_desc desc = {
		.revision = revision,
	};
	int ret;

	if (!pdic->partner || pdic->partner_pd)
		return;

	memcpy(caps.pdo, pdos, count * sizeof(u32));

	pdic->partner_pd =
		typec_partner_usb_power_delivery_register(pdic->partner,
							  &desc);
	if (IS_ERR(pdic->partner_pd)) {
		pdic->partner_pd = NULL;
		return;
	}

	pdic->source_caps =
		usb_power_delivery_register_capabilities(pdic->partner_pd,
							 &caps);
	if (IS_ERR(pdic->source_caps))
		pdic->source_caps = NULL;

	ret = typec_partner_set_usb_power_delivery(pdic->partner,
						   pdic->partner_pd);
	if (ret) {
		if (pdic->source_caps) {
			usb_power_delivery_unregister_capabilities(pdic->source_caps);
			pdic->source_caps = NULL;
		}
		usb_power_delivery_unregister(pdic->partner_pd);
		pdic->partner_pd = NULL;
	}
}

static void s2mm005_update_pd(struct s2mm005 *pdic)
{
	u8 src_buf[4 + PDO_MAX_OBJECTS * sizeof(u32)];
	u8 sink_buf[4 + PDO_MAX_OBJECTS * sizeof(u32)];
	u8 rdo_buf[4];
	u32 pdos[PDO_MAX_OBJECTS] = { };
	u32 rdo, pos, sink_max_mv = S2MM005_MAX_CHARGE_MV;
	u16 header, revision;
	int count, i, best = 0;
	u32 best_mv = 0;
	bool issued;
	int ret;

	ret = s2mm005_read(pdic, S2MM005_REG_SRC_CAPS, src_buf,
			   sizeof(src_buf));
	if (ret)
		return;

	header = get_unaligned_le16(src_buf);
	if (pd_header_type(header) != PD_DATA_SOURCE_CAP)
		return;

	count = pd_header_cnt(header);
	if (count < 1 || count > PDO_MAX_OBJECTS)
		return;

	revision = pd_header_rev(header) == PD_REV30 ? 0x0300 : 0x0200;
	for (i = 0; i < count; i++)
		pdos[i] = get_unaligned_le32(src_buf + 4 + i * sizeof(u32));

	s2mm005_register_partner_pd(pdic, pdos, count, revision);

	ret = s2mm005_read(pdic, S2MM005_REG_SINK_CAPS, sink_buf,
			   sizeof(sink_buf));
	if (!ret) {
		u16 sink_header = get_unaligned_le16(sink_buf);
		int sink_count = pd_header_cnt(sink_header);
		u32 max_mv = 0;

		if (pd_header_type(sink_header) == PD_DATA_SINK_CAP &&
		    sink_count > 0 && sink_count <= PDO_MAX_OBJECTS) {
			for (i = 0; i < sink_count; i++) {
				u32 pdo = get_unaligned_le32(sink_buf + 4 +
							     i * sizeof(u32));
				u32 mv;

				if (pdo_type(pdo) != PDO_TYPE_FIXED)
					continue;
				mv = pdo_fixed_voltage(pdo);
				if (mv > max_mv)
					max_mv = mv;
			}
			if (max_mv) {
				if (max_mv > S2MM005_MAX_CHARGE_MV)
					max_mv = S2MM005_MAX_CHARGE_MV;
				sink_max_mv = max_mv;
			}
		}
	}

	for (i = 0; i < count; i++) {
		u32 mv;

		if (pdo_type(pdos[i]) != PDO_TYPE_FIXED)
			continue;
		mv = pdo_fixed_voltage(pdos[i]);
		if (mv && mv <= sink_max_mv && mv > best_mv) {
			best_mv = mv;
			best = i + 1;
		}
	}

	ret = s2mm005_read(pdic, S2MM005_REG_ACTIVE_RDO, rdo_buf,
			   sizeof(rdo_buf));
	if (ret)
		return;
	rdo = get_unaligned_le32(rdo_buf);
	pos = (rdo >> RDO_OBJ_POS_SHIFT) & RDO_OBJ_POS_MASK;

	issued = s2mm005_ensure_consumer(pdic);

	if (pdic->pd_ack_at && time_after_eq(jiffies, pdic->pd_ack_at)) {
		s2mm005_ack(pdic);
		pdic->pd_ack_at = 0;
	}

	if (pos >= 1 && pos <= count &&
	    pdo_type(pdos[pos - 1]) == PDO_TYPE_FIXED) {
		u32 mv = pdo_fixed_voltage(pdos[pos - 1]);
		u32 ma = ((rdo >> RDO_FIXED_OP_CURR_SHIFT) &
			  RDO_CURR_MASK) * 10;

		if (!ma)
			ma = pdo_max_current(pdos[pos - 1]);
		s2mm005_report_power(pdic, mv, ma);
		typec_set_pwr_opmode(pdic->port, TYPEC_PWR_MODE_PD);
	} else {
		s2mm005_report_power(pdic, 0, 0);
		typec_set_pwr_opmode(pdic->port, TYPEC_PWR_MODE_USB);
	}

	if (best && pos == best)
		pdic->requested_pdo = 0;

	if (issued || time_before(jiffies, pdic->pd_ready_at))
		return;

	if (best && best != pos &&
	    (pdic->requested_pdo != best ||
	     time_after(jiffies, pdic->pd_request_at +
				msecs_to_jiffies(S2MM005_PDO_RETRY_MS)))) {
		u8 select[3] = { S2MM005_MODE_INTERFACE,
				 S2MM005_PDO_SELECT, best };
		u8 renego[3] = { S2MM005_MODE_INTERFACE,
				 S2MM005_PD_NEXT_STATE,
				 S2MM005_STATE_SNK_WAIT_CAPS };

		dev_info(&pdic->client->dev,
			 "requesting PDO %d (%u mV, was PDO %u)\n",
			 best, best_mv, pos);
		if (s2mm005_command(pdic, select, sizeof(select)) ||
		    s2mm005_command(pdic, renego, sizeof(renego))) {
			dev_warn_ratelimited(&pdic->client->dev,
					     "failed to request PDO %d\n",
					     best);
			return;
		}
		pdic->requested_pdo = best;
		pdic->pd_request_at = jiffies;
		pdic->pd_ack_at = jiffies +
				  msecs_to_jiffies(S2MM005_PDO_ACK_MS);
	}
}

static void s2mm005_update_dp(struct s2mm005 *pdic)
{
	u8 modes[12];
	u8 conf[8];
	u8 enter[8];
	u8 buf[12];
	u8 pins;
	int pin, ret;
	u32 status;

	ret = s2mm005_read(pdic, S2MM005_REG_DISCOVER_MODES, modes,
			   sizeof(modes));
	if (ret)
		return;

	if (modes[4] != S2MM005_VDM_ACK_DISCOVER_MODES ||
	    get_unaligned_le16(modes + 6) != USB_TYPEC_DP_SID) {
		s2mm005_reset_dp(pdic);
		return;
	}

	/* Discover Modes answers carry pin assignments in bytes 9 and 10. */
	pins = modes[9] | modes[10];
	if (pins & BIT(DP_PIN_ASSIGN_D)) {
		pin = DP_PIN_ASSIGN_D;
	} else if (pins & BIT(DP_PIN_ASSIGN_C)) {
		pin = DP_PIN_ASSIGN_C;
	} else {
		s2mm005_reset_dp(pdic);
		return;
	}

	ret = s2mm005_read(pdic, S2MM005_REG_DP_CONFIGURE, conf,
			   sizeof(conf));
	if (ret)
		return;

	if (conf[4] == S2MM005_VDM_ACK_DP_CONFIGURE &&
	    conf[6] == 0x01 && conf[7] == 0xff) {
		if (!pdic->dp_configured) {
			pdic->dp_configured = true;
			pdic->dp_mux_active = true;
			pdic->dp_tries = 0;
			dev_info(&pdic->client->dev,
				 "DisplayPort alt mode configured with pin %c\n",
				 'A' + pin);
		}
		pdic->dp_pin_assign = pin;

		if (s2mm005_read(pdic, S2MM005_REG_ATTENTION, buf,
				 sizeof(buf)) == 0 && buf[4] == S2MM005_VDM_ATTENTION) {
			status = get_unaligned_le32(buf + 8);
		} else {
			ret = s2mm005_read(pdic, S2MM005_REG_DP_STATUS, buf,
					   sizeof(buf));
			if (ret)
				return;
			status = get_unaligned_le32(buf + 8);
		}

		pdic->dp_status = status;
		if (pdic->dp_hpd != !!(status & DP_STATUS_HPD_STATE)) {
			pdic->dp_hpd = !!(status & DP_STATUS_HPD_STATE);
			if (pdic->dp_hpd)
				dev_info(&pdic->client->dev,
					 "DisplayPort pin assignment %c: monitor connected (HPD high)\n",
					 'A' + pin);
			else
				dev_info(&pdic->client->dev,
					 "DisplayPort pin assignment %c: no monitor (HPD low)\n",
					 'A' + pin);
		}
		return;
	}

	if (time_before(jiffies, pdic->dp_next_at))
		return;

	if (pdic->dp_tries >= S2MM005_DP_MAX_TRIES)
		return;

	ret = s2mm005_read(pdic, S2MM005_REG_DP_STATUS, buf, sizeof(buf));
	if (ret)
		return;
	if (buf[4] == S2MM005_VDM_ACK_DP_STATUS &&
	    buf[6] == 0x01 && buf[7] == 0xff) {
		status = get_unaligned_le32(buf + 8);
		pdic->dp_status = status;
		if (status & 3) {
			u8 cmd[] = { S2MM005_MODE_INTERFACE,
				     S2MM005_DP_ALT_MODE_REQ,
				     BIT(pin) };

			pdic->dp_mux_active = true;
			pdic->dp_pin_assign = pin;
			/* Switch the lanes before the partner asserts HPD. */
			s2mm005_update_mux(pdic);
			pdic->dp_tries++;
			pdic->dp_next_at = jiffies +
				msecs_to_jiffies(S2MM005_DP_STEP_MS);
			dev_info(&pdic->client->dev,
				 "configuring DisplayPort pin assignment %c\n",
				 'A' + pin);
			if (s2mm005_command(pdic, cmd, sizeof(cmd)))
				dev_warn_ratelimited(&pdic->client->dev,
						     "failed to configure DisplayPort\n");
			return;
		}
		return;
	}

	ret = s2mm005_read(pdic, S2MM005_REG_ENTER_MODE, enter,
			   sizeof(enter));
	if (ret)
		return;
	if (enter[4] == S2MM005_VDM_ACK_ENTER_MODE)
		return;

	{
		u8 cmd[] = { S2MM005_MODE_INTERFACE,
			     S2MM005_DP_ALT_MODE_ENTER };

		pdic->dp_tries++;
		pdic->dp_next_at = jiffies +
			msecs_to_jiffies(S2MM005_DP_STEP_MS);
		dev_info(&pdic->client->dev,
			 "DisplayPort partner found, entering DisplayPort mode\n");
		if (s2mm005_command(pdic, cmd, sizeof(cmd)))
			dev_warn_ratelimited(&pdic->client->dev,
					     "failed to enter DisplayPort mode\n");
	}
}

static void s2mm005_poll(struct s2mm005 *pdic)
{
	struct device *dev = &pdic->client->dev;
	u8 func[4];
	u8 state, flags;
	bool attached, is_source, is_dfp;
	int ret;

	ret = s2mm005_read(pdic, S2MM005_REG_FUNC_STATE, func, sizeof(func));
	if (ret) {
		/*
		 * Leave everything as it is: treating a NAKed transfer as
		 * "nothing attached" would cut 5 V to a working device.
		 */
		dev_dbg_ratelimited(dev, "failed to read controller state: %d\n",
				    ret);
		return;
	}

	state = func[0];
	flags = func[3];
	attached = flags & S2MM005_FUNC_ATTACHED;
	is_source = flags & S2MM005_FUNC_IS_SOURCE;
	is_dfp = flags & S2MM005_FUNC_IS_DFP;
	pdic->pd_state = state;

	s2mm005_handle_attach(pdic, attached, is_source, is_dfp);

	if (pdic->vbus_gpio) {
		bool want_on = false;

		if (attached && is_source && state < S2MM005_STATE_SRC_MAX) {
			pdic->vbus_hold = true;
			pdic->vbus_hold_start = 0;
			want_on = true;
		} else if (pdic->vbus_on && pdic->vbus_hold &&
			   state != S2MM005_STATE_SNK_READY) {
			if (!pdic->vbus_hold_start)
				pdic->vbus_hold_start = jiffies;
			if (time_before(jiffies, pdic->vbus_hold_start +
					msecs_to_jiffies(S2MM005_SETTLE_MS))) {
				want_on = true;
			} else {
				pdic->vbus_hold = false;
				pdic->vbus_hold_start = 0;
			}
		} else {
			pdic->vbus_hold = false;
			pdic->vbus_hold_start = 0;
		}

		if (want_on != pdic->vbus_on) {
			gpiod_set_value_cansleep(pdic->vbus_gpio, want_on);
			pdic->vbus_on = want_on;
			dev_info(dev, "5 V source output %s\n",
				 want_on ? "on" : "off");
		}
	}

	if (attached && !is_source && state != S2MM005_STATE_SNK_READY) {
		/*
		 * Plain 5 V charger or a port that has not settled in
		 * SNK_Ready yet. Wait before closing the consumer path so a
		 * short re-detection does not flap VBUS.
		 */
		if (!pdic->nopd_wait) {
			pdic->nopd_wait = true;
			pdic->nopd_start = jiffies;
		}
		if (time_after_eq(jiffies, pdic->nopd_start +
				  msecs_to_jiffies(S2MM005_SETTLE_MS))) {
			s2mm005_ensure_consumer(pdic);
			s2mm005_report_power(pdic, S2MM005_VSAFE5V_MV, 500);
			typec_set_pwr_opmode(pdic->port, TYPEC_PWR_MODE_USB);
		}
		pdic->requested_pdo = 0;
	} else if (attached && !is_source &&
		   state == S2MM005_STATE_SNK_READY) {
		pdic->nopd_wait = false;
		pdic->nopd_start = 0;
		s2mm005_update_pd(pdic);
	} else {
		pdic->nopd_wait = false;
		pdic->nopd_start = 0;
		if (!attached)
			pdic->requested_pdo = 0;
	}

	if (pdic->dp_altmode && attached)
		s2mm005_update_dp(pdic);

	s2mm005_update_mux(pdic);

	if (pdic->pd_ack_at && time_after_eq(jiffies, pdic->pd_ack_at)) {
		s2mm005_ack(pdic);
		pdic->pd_ack_at = 0;
	}
}

static void s2mm005_work(struct work_struct *work)
{
	struct s2mm005 *pdic = container_of(to_delayed_work(work),
					    struct s2mm005, work);

	mutex_lock(&pdic->lock);
	if (!pdic->suspended) {
		s2mm005_poll(pdic);
		schedule_delayed_work(&pdic->work,
				      msecs_to_jiffies(S2MM005_POLL_MS));
	}
	mutex_unlock(&pdic->lock);
}

static int s2mm005_get_property(struct power_supply *psy,
				enum power_supply_property prop,
				union power_supply_propval *val)
{
	struct s2mm005 *pdic = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&pdic->lock);
	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = pdic->attached &&
			      pdic->power_role == TYPEC_SINK;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = pdic->voltage_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = pdic->current_ua;
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&pdic->lock);

	return ret;
}

static enum power_supply_property s2mm005_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int s2mm005_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_config = { };
	struct typec_capability typec_cap = {
		.type = TYPEC_PORT_DRP,
		.data = TYPEC_PORT_DRD,
		.revision = USB_TYPEC_REV_2_0,
		.pd_revision = 0x0300,
		.svdm_version = SVDM_VER_2_0,
		.prefer_role = TYPEC_NO_PREFERRED_ROLE,
		.orientation_aware = true,
		.usb_capability = USB_CAPABILITY_USB2 | USB_CAPABILITY_USB3,
		.no_mode_control = true,
	};
	struct usb_power_delivery_desc pd_desc = {
		.revision = 0x0300,
	};
	struct s2mm005 *pdic;
	u8 func[4];
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "adapter lacks I2C transfers\n");

	pdic = devm_kzalloc(dev, sizeof(*pdic), GFP_KERNEL);
	if (!pdic)
		return -ENOMEM;

	pdic->client = client;
	mutex_init(&pdic->lock);
	INIT_DELAYED_WORK(&pdic->work, s2mm005_work);
	pdic->mux_mode = ~0UL;
	pdic->dp_hpd = -1;
	pdic->dp_alt.svid = USB_TYPEC_DP_SID;
	pdic->dp_alt.mode = USB_TYPEC_DP_MODE;
	pdic->dp_alt.active = 1;
	i2c_set_clientdata(client, pdic);

	/* Verify that the controller answers before registering anything. */
	ret = s2mm005_read(pdic, S2MM005_REG_FUNC_STATE, func, sizeof(func));
	if (ret)
		return dev_err_probe(dev, ret,
				     "S2MM005 does not respond over I2C\n");

	pdic->vbus_gpio = devm_gpiod_get_optional(dev, "vbus", GPIOD_ASIS);
	if (IS_ERR(pdic->vbus_gpio))
		return dev_err_probe(dev, PTR_ERR(pdic->vbus_gpio),
				     "failed to get VBUS GPIO\n");
	if (pdic->vbus_gpio) {
		int val = gpiod_get_value_cansleep(pdic->vbus_gpio);

		if (val < 0)
			val = 0;
		ret = gpiod_direction_output(pdic->vbus_gpio, val);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to configure VBUS GPIO\n");
		pdic->vbus_on = val;
	}

	pdic->orientation_gpio = devm_gpiod_get_optional(dev, "orientation",
							 GPIOD_IN);
	if (IS_ERR(pdic->orientation_gpio))
		return dev_err_probe(dev, PTR_ERR(pdic->orientation_gpio),
				     "failed to get orientation GPIO\n");

	ret = device_property_read_u32(dev, "samsung,muic-address",
				       &pdic->muic_addr);
	if (ret)
		pdic->muic_addr = 0;
	else if (pdic->muic_addr > 0x7f)
		return dev_err_probe(dev, -EINVAL,
				     "invalid MUIC I2C address\n");

	pdic->dp_altmode = device_property_read_bool(dev,
						     "samsung,dp-altmode");

	pdic->connector = of_get_child_by_name(dev->of_node, "connector");
	if (!pdic->connector)
		return dev_err_probe(dev, -EINVAL, "missing Type-C connector\n");

	typec_cap.orientation_aware = !!pdic->orientation_gpio;
	typec_cap.fwnode = of_fwnode_handle(pdic->connector);
	typec_cap.driver_data = pdic;

	pdic->port = typec_register_port(dev, &typec_cap);
	if (IS_ERR(pdic->port)) {
		ret = PTR_ERR(pdic->port);
		goto err_connector;
	}

	pdic->mux = fwnode_typec_mux_get(typec_cap.fwnode);
	if (IS_ERR(pdic->mux)) {
		ret = PTR_ERR(pdic->mux);
		pdic->mux = NULL;
		goto err_port;
	}

	pdic->pd = usb_power_delivery_register(dev, &pd_desc);
	if (IS_ERR(pdic->pd)) {
		ret = PTR_ERR(pdic->pd);
		goto err_mux;
	}

	ret = typec_port_set_usb_power_delivery(pdic->port, pdic->pd);
	if (ret)
		goto err_pd;

	pdic->psy_desc.name = devm_kasprintf(dev, GFP_KERNEL, "%s-usb",
					     dev_name(dev));
	if (!pdic->psy_desc.name) {
		ret = -ENOMEM;
		goto err_pd;
	}
	pdic->psy_desc.type = POWER_SUPPLY_TYPE_USB_PD;
	pdic->psy_desc.properties = s2mm005_properties;
	pdic->psy_desc.num_properties = ARRAY_SIZE(s2mm005_properties);
	pdic->psy_desc.get_property = s2mm005_get_property;
	psy_config.drv_data = pdic;
	psy_config.fwnode = dev_fwnode(dev);

	pdic->psy = devm_power_supply_register(dev, &pdic->psy_desc,
					       &psy_config);
	if (IS_ERR(pdic->psy)) {
		ret = PTR_ERR(pdic->psy);
		goto err_pd;
	}

	schedule_delayed_work(&pdic->work, 0);
	return 0;

err_pd:
	typec_port_set_usb_power_delivery(pdic->port, NULL);
	usb_power_delivery_unregister(pdic->pd);
err_mux:
	typec_mux_put(pdic->mux);
err_port:
	typec_unregister_port(pdic->port);
err_connector:
	of_node_put(pdic->connector);
	return dev_err_probe(dev, ret, "failed to register S2MM005\n");
}

static void s2mm005_remove(struct i2c_client *client)
{
	struct s2mm005 *pdic = i2c_get_clientdata(client);

	mutex_lock(&pdic->lock);
	pdic->suspended = true;
	mutex_unlock(&pdic->lock);
	cancel_delayed_work_sync(&pdic->work);

	mutex_lock(&pdic->lock);
	s2mm005_detach(pdic);
	mutex_unlock(&pdic->lock);

	typec_mux_put(pdic->mux);
	typec_port_set_usb_power_delivery(pdic->port, NULL);
	usb_power_delivery_unregister(pdic->pd);
	typec_unregister_port(pdic->port);
	of_node_put(pdic->connector);
	mutex_destroy(&pdic->lock);
}

static int s2mm005_suspend(struct device *dev)
{
	struct s2mm005 *pdic = dev_get_drvdata(dev);

	mutex_lock(&pdic->lock);
	pdic->suspended = true;
	mutex_unlock(&pdic->lock);
	cancel_delayed_work_sync(&pdic->work);

	return 0;
}

static int s2mm005_resume(struct device *dev)
{
	struct s2mm005 *pdic = dev_get_drvdata(dev);

	mutex_lock(&pdic->lock);
	pdic->suspended = false;
	mutex_unlock(&pdic->lock);
	schedule_delayed_work(&pdic->work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mm005_pm_ops, s2mm005_suspend,
				s2mm005_resume);

static const struct of_device_id s2mm005_of_match[] = {
	{ .compatible = "samsung,s2mm005" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mm005_of_match);

static const struct i2c_device_id s2mm005_id_table[] = {
	{ "s2mm005" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mm005_id_table);

static struct i2c_driver s2mm005_driver = {
	.driver = {
		.name = "s2mm005",
		.of_match_table = s2mm005_of_match,
		.pm = pm_sleep_ptr(&s2mm005_pm_ops),
	},
	.probe = s2mm005_probe,
	.remove = s2mm005_remove,
	.id_table = s2mm005_id_table,
};
module_i2c_driver(s2mm005_driver);

MODULE_DESCRIPTION("Samsung S2MM005 USB Type-C and Power Delivery driver");
MODULE_LICENSE("GPL");

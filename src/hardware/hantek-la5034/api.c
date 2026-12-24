/*
 * This file is part of the libsigrok project.
 *
 * Hantek LA5034 — 34-channel, 500 MS/s, 2 KSample logic analyzer.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <config.h>
#include <string.h>
#include <libftdi1/ftdi.h>
#include <libusb.h>
#include "protocol.h"

static int la5034_receive_data(int fd, int revents, void *cb_data);

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_LOGIC_ANALYZER,
};

static const uint32_t devopts[] = {
	SR_CONF_CONTINUOUS | SR_CONF_GET,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_CAPTURE_RATIO | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_TRIGGER_MATCH | SR_CONF_LIST,
	SR_CONF_TRIGGER_PATTERN | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_VOLTAGE_THRESHOLD | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_EXTERNAL_CLOCK | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_EXTERNAL_CLOCK_SOURCE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
};

/*
 * State mode. The samplerate stays whatever the user set: the device cannot
 * report an external rate and neither can we, so it is their declared
 * nominal, used for the time axis and for the fill wait. With an irregular
 * clock that axis is unboundedly wrong - sample-indexed reasoning stays
 * valid, time-indexed reasoning does not.
 */
static const char *ext_clock_sources[] = { "ACLK", "BCLK" };

/*
 * The hardware also has Range and Duration terms and an OR/AND combine
 * between its two banks. sigrok's trigger model has no way to express any of
 * them — it offers per-channel matches ANDed within a stage — so they are
 * deliberately not advertised here. They remain reachable through
 * tools/la5034.py in the research repository.
 *
 * SR_TRIGGER_EDGE is listed even though the device's own either-edge slope is
 * broken; the driver synthesises it from two banks. See la5034_convert_trigger().
 */
static const int32_t trigger_matches[] = {
	SR_TRIGGER_ZERO,
	SR_TRIGGER_ONE,
	SR_TRIGGER_RISING,
	SR_TRIGGER_FALLING,
	SR_TRIGGER_EDGE,
};

/* The logic-family presets the vendor software offers, in volts. */
static const double thresholds[][2] = {
	{ -1.00, -1.00 }, { 0.98, 0.98 }, { 1.17, 1.17 }, { 1.50, 1.50 },
	{ 1.65, 1.65 }, { 1.70, 1.70 }, { 1.75, 1.75 }, { 2.00, 2.00 },
	{ 2.50, 2.50 }, { 2.60, 2.60 },
};

static struct sr_dev_driver hantek_la5034_driver_info;

static struct sr_dev_inst *create_device(struct libusb_device *usbdev)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	unsigned int i;

	sdi = g_malloc0(sizeof(*sdi));
	sdi->status = SR_ST_INACTIVE;
	sdi->vendor = g_strdup("Hantek");
	sdi->model = g_strdup("LA5034");
	sdi->connection_id = g_strdup_printf("%d.%d",
		libusb_get_bus_number(usbdev), libusb_get_device_address(usbdev));

	devc = g_malloc0(sizeof(*devc));
	devc->usb_bus = libusb_get_bus_number(usbdev);
	devc->usb_addr = libusb_get_device_address(usbdev);
	devc->cur_samplerate = la5034_samplerates[10];	/* 781.25 kHz */
	devc->rate_idx = 10;
	devc->limit_samples = LA5034_NUM_SAMPLES;
	devc->capture_ratio = 25;
	devc->threshold_a = 1.5f;
	devc->threshold_b = 1.5f;
	devc->dump = g_malloc0(LA5034_DUMP_BYTES);
	devc->mirror = g_malloc0(LA5034_DUMP_BYTES);
	devc->logic = g_malloc0(LA5034_NUM_SAMPLES * LA5034_SAMPLE_BYTES);
	sdi->priv = devc;

	/* Channel index IS bit index — the pods are bit-interleaved. */
	for (i = 0; i < LA5034_NUM_CHANNELS; i++)
		sr_channel_new(sdi, i, SR_CHANNEL_LOGIC, TRUE,
			la5034_channel_names[i]);

	return sdi;
}

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct ftdi_context *ftdic;
	struct ftdi_device_list *devlist, *cur;
	struct libusb_device_descriptor desc;
	GSList *devices = NULL;
	struct sr_dev_inst *sdi;
	int ret;

	(void)options;

	ftdic = ftdi_new();
	if (!ftdic)
		return NULL;

	ret = ftdi_usb_find_all(ftdic, &devlist, LA5034_VID, LA5034_PID);
	if (ret < 0) {
		sr_err("Failed to list FTDI devices: %s.",
			ftdi_get_error_string(ftdic));
		ftdi_free(ftdic);
		return NULL;
	}

	for (cur = devlist; cur; cur = cur->next) {
		if (libusb_get_device_descriptor(cur->dev, &desc) != 0)
			continue;
		/*
		 * The LA5034 ships an unprogrammed FTDI EEPROM, so it reports
		 * stock descriptors and cannot be identified by name. bcdDevice
		 * 0x0400 (FT232BM) plus an absent serial number is the best
		 * discriminator available — a heuristic, not proof. On a bench
		 * with other bare FT232 parts, select with the conn= option.
		 */
		if (desc.bcdDevice != LA5034_BCD_FT232BM)
			continue;
		if (desc.iSerialNumber != 0)
			continue;

		sdi = create_device(cur->dev);
		devices = g_slist_append(devices, sdi);
	}

	ftdi_list_free(&devlist);
	ftdi_free(ftdic);

	return std_scan_complete(di, devices);
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	int ret;

	devc->ftdic = ftdi_new();
	if (!devc->ftdic)
		return SR_ERR;

	/* Open the exact device scan() matched. ftdi_usb_open() by VID:PID
	 * would take the first FT232 on the bus, which on a bench with other
	 * FTDI parts is routinely the wrong one — and the failure mode is an
	 * opaque "no echo" on the first register write. */
	ret = ftdi_usb_open_bus_addr(devc->ftdic, devc->usb_bus, devc->usb_addr);
	if (ret < 0) {
		sr_err("Failed to open device at %u.%u: %s.",
			devc->usb_bus, devc->usb_addr,
			ftdi_get_error_string(devc->ftdic));
		ftdi_free(devc->ftdic);
		devc->ftdic = NULL;
		return SR_ERR;
	}

	/* Reset and flush, as the vendor's D2XX open does. Note we must NOT
	 * reconfigure the USB configuration: doing so resets the endpoints and
	 * the first command never gets its echo back. */
	ftdi_usb_reset(devc->ftdic);
	ftdi_tcioflush(devc->ftdic);

	/*
	 * Latency timer. Every exchange here is a 10-byte request and a short
	 * reply, so the cost is entirely round-trip latency and the FTDI
	 * latency timer IS that latency: measured round trip is almost exactly
	 * twice the timer (16 ms -> 31.7, 8 -> 15.98, 4 -> 7.98, 2 -> 3.98,
	 * 1 -> 1.98). The chip default of 16 ms made a full configure take
	 * 2.5 s; at 1 ms it takes 164 ms, and a whole capture 204 ms.
	 */
	ftdi_set_latency_timer(devc->ftdic, 1);

	return SR_OK;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;

	if (devc->ftdic) {
		ftdi_usb_close(devc->ftdic);
		ftdi_free(devc->ftdic);
		devc->ftdic = NULL;
	}

	return SR_OK;
}

static void clear_helper(struct dev_context *devc)
{
	g_free(devc->dump);
	g_free(devc->mirror);
	g_free(devc->logic);
}

static int dev_clear(const struct sr_dev_driver *di)
{
	return std_dev_clear_with_callback(di, (std_dev_clear_callback)clear_helper);
}

static int config_get(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;

	(void)cg;

	if (!sdi)
		return SR_ERR_ARG;
	devc = sdi->priv;

	switch (key) {
	case SR_CONF_SAMPLERATE:
		*data = g_variant_new_uint64(devc->cur_samplerate);
		break;
	case SR_CONF_LIMIT_SAMPLES:
		*data = g_variant_new_uint64(devc->limit_samples);
		break;
	case SR_CONF_CAPTURE_RATIO:
		*data = g_variant_new_uint64(devc->capture_ratio);
		break;
	case SR_CONF_TRIGGER_PATTERN:
		*data = g_variant_new_string(devc->triggerpattern);
		break;
	case SR_CONF_VOLTAGE_THRESHOLD:
		*data = std_gvar_tuple_double(devc->threshold_a, devc->threshold_b);
		break;
	case SR_CONF_CONTINUOUS:
		/* One-shot only: the device has a fixed 2 KSample buffer. */
		*data = g_variant_new_boolean(FALSE);
		break;
	case SR_CONF_EXTERNAL_CLOCK:
		*data = g_variant_new_boolean(devc->ext_clock);
		break;
	case SR_CONF_EXTERNAL_CLOCK_SOURCE:
		*data = g_variant_new_string(ext_clock_sources[devc->ext_clock_src]);
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t rate;
	double lo, hi;
	size_t i, best;

	(void)cg;

	if (!sdi)
		return SR_ERR_ARG;
	devc = sdi->priv;

	switch (key) {
	case SR_CONF_SAMPLERATE:
		rate = g_variant_get_uint64(data);
		/* Snap to the nearest rate we can deliver DENSELY. Indices that
		 * only run duplicated are skipped rather than silently handing
		 * back half-resolution data. */
		best = 0;
		for (i = 1; i < la5034_num_samplerates; i++) {
			uint64_t a, b;
			if (!la5034_rate_is_dense(i))
				continue;
			a = la5034_samplerates[i] > rate ?
				la5034_samplerates[i] - rate : rate - la5034_samplerates[i];
			b = la5034_samplerates[best] > rate ?
				la5034_samplerates[best] - rate : rate - la5034_samplerates[best];
			if (a < b)
				best = i;
		}
		devc->rate_idx = best;
		devc->cur_samplerate = la5034_samplerates[best];
		break;
	case SR_CONF_LIMIT_SAMPLES:
		devc->limit_samples = g_variant_get_uint64(data);
		if (devc->limit_samples > LA5034_NUM_SAMPLES)
			devc->limit_samples = LA5034_NUM_SAMPLES;
		break;
	case SR_CONF_TRIGGER_PATTERN: {
		/*
		 * The device's Range, Duration and bank-OR terms have no
		 * representation in sigrok's per-channel trigger model, so
		 * this string is the only way to reach them. Grammar and
		 * parser: trigger_spec.h, cross-checked against the Python
		 * reference in tools/pvhelper/spec.py over a shared vector
		 * file.
		 *
		 * Validate on SET so the user is told at once, rather than at
		 * acquisition time when the message is harder to connect to
		 * what they typed.
		 */
		const char *pat = g_variant_get_string(data, NULL);
		struct la_spec sp;
		char e[LA_SPEC_ERRLEN];

		if (!pat) pat = "";
		if (strlen(pat) >= sizeof(devc->triggerpattern)) {
			sr_err("triggerpattern too long (max %zu).",
			       sizeof(devc->triggerpattern) - 1);
			return SR_ERR_ARG;
		}
		if (*pat && la_spec_parse(pat, &sp, e, sizeof(e)) != 0) {
			sr_err("triggerpattern: %s", e);
			return SR_ERR_ARG;
		}
		strcpy(devc->triggerpattern, pat);
		break;
	}
	case SR_CONF_CAPTURE_RATIO:
		devc->capture_ratio = g_variant_get_uint64(data);
		/* The vendor's own pre-trigger field wraps at 0, so clamp. */
		if (devc->capture_ratio < 1)
			devc->capture_ratio = 1;
		if (devc->capture_ratio > 100)
			devc->capture_ratio = 100;
		break;
	case SR_CONF_VOLTAGE_THRESHOLD:
		g_variant_get(data, "(dd)", &lo, &hi);
		devc->threshold_a = lo;
		devc->threshold_b = hi;
		break;
	case SR_CONF_EXTERNAL_CLOCK:
		devc->ext_clock = g_variant_get_boolean(data);
		break;
	case SR_CONF_EXTERNAL_CLOCK_SOURCE: {
		const char *v = g_variant_get_string(data, NULL);
		int idx = std_str_idx(data, ARRAY_AND_SIZE(ext_clock_sources));
		if (idx < 0) {
			sr_err("Unknown external clock source '%s'.", v);
			return SR_ERR_ARG;
		}
		devc->ext_clock_src = idx;
		break;
	}
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	switch (key) {
	case SR_CONF_SCAN_OPTIONS:
	case SR_CONF_DEVICE_OPTIONS:
		return STD_CONFIG_LIST(key, data, sdi, cg, scanopts, drvopts, devopts);
	case SR_CONF_SAMPLERATE: {
		uint64_t dense[ARRAY_SIZE(la5034_samplerates)];
		size_t i, n = 0;

		for (i = 0; i < la5034_num_samplerates; i++) {
			if (la5034_rate_is_dense(i))
				dense[n++] = la5034_samplerates[i];
		}
		*data = std_gvar_samplerates(dense, n);
		break;
	}
	case SR_CONF_TRIGGER_MATCH:
		*data = std_gvar_array_i32(ARRAY_AND_SIZE(trigger_matches));
		break;
	case SR_CONF_LIMIT_SAMPLES:
		*data = std_gvar_tuple_u64(1, LA5034_NUM_SAMPLES);
		break;
	case SR_CONF_VOLTAGE_THRESHOLD:
		*data = std_gvar_thresholds(ARRAY_AND_SIZE(thresholds));
		break;
	case SR_CONF_EXTERNAL_CLOCK_SOURCE:
		*data = g_variant_new_strv(ARRAY_AND_SIZE(ext_clock_sources));
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	int ret;


	/* Resolve the session trigger first: it populates the bank slots and
	 * the combine bit that la5034_configure() then writes out, and it
	 * decides whether the capture is forced or genuinely triggered. */
	if ((ret = la5034_convert_trigger(sdi)) != SR_OK)
		return ret;

	/*
	 * Trigger + external clock is SUPPORTED. An earlier revision refused
	 * it, on a test that was confounded three ways: the first "impossible"
	 * channel (B7) had 216 transitions and was never static; the second
	 * (ACLK) is bit 0, a clock input; and the driver had the busy poll
	 * disabled for ext_clock, so it latched on a timer and returned a
	 * capture whatever happened. With the poll restored, an armed trigger
	 * on a static data line correctly times out instead.
	 */
	if (la5034_configure(devc) != SR_OK) {
		sr_err("Failed to configure the device.");
		return SR_ERR;
	}

	std_session_send_df_header(sdi);

	if (la5034_arm(devc) != SR_OK) {
		sr_err("Failed to arm the device.");
		std_session_send_df_end(sdi);
		return SR_ERR;
	}

	/*
	 * Return now and let the session drive us. A capture may legitimately
	 * wait forever for its trigger, and there is deliberately no timeout:
	 * no other driver in libsigrok bounds a trigger wait, because waiting
	 * is what a trigger is for. dev_acquisition_stop() is what ends it.
	 */
	sr_session_source_add(sdi->session, -1, 0, 20,
		la5034_receive_data, (void *)sdi);

	return SR_OK;
}

static void la5034_send_data(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	struct sr_datafeed_packet packet;
	struct sr_datafeed_logic logic;
	uint64_t n;
	unsigned int rate_a, lead;
	int trig;

	/*
	 * DISCARD the corrupt leading samples. Slot 1 is wrong in EVERY
	 * triggered capture at 0x25 = 0 and 2 - measured 12/12 at both,
	 * against 0/12 at all sixteen other rates tested, on driven channels
	 * only with the lines held static for 20 ms before the trigger. It is
	 * absent under a forced capture, which is no comfort: a forced
	 * capture has no trigger and no time reference, so that is the path
	 * nobody measures with.
	 *
	 * Drop BOTH samples of the first packet, not just slot 1. Dropping
	 * one would leave a one-sample time gap inside the data; dropping the
	 * pair simply starts the stream two periods later, internally
	 * continuous. Nothing is substituted - sigrok carries no per-sample
	 * quality flag, and fabricating a value would hide a hardware defect
	 * inside the capture.
	 *
	 * Targeted rather than unconditional: the artifact is confirmed at
	 * exactly these two rate codes and excluded at the rest, so there is
	 * no reason to spend samples elsewhere. 0x25 = 2 is not currently
	 * reachable from the rate table, but the test is written on rate_a so
	 * it stays correct if 400 MHz is ever offered.
	 */
	rate_a = (devc->rate_idx <= 1) ? (unsigned int)devc->rate_idx
				       : (unsigned int)devc->rate_idx + 1;
	lead = (rate_a == 0 || rate_a == 2) ? 2 : 0;

	n = devc->limit_samples;
	if (n > LA5034_NUM_SAMPLES - lead)
		n = LA5034_NUM_SAMPLES - lead;

	packet.type = SR_DF_LOGIC;
	packet.payload = &logic;
	logic.unitsize = LA5034_SAMPLE_BYTES;

	/*
	 * Send the pre-trigger part, then SR_DF_TRIGGER, then the rest, so
	 * PulseView puts its trigger marker where the event actually is. The
	 * position comes from the capture ratio, which is measured accurate:
	 * the trigger-to-event offset held constant at +5 slots from slot 101
	 * to slot 1942 across the whole sweep.
	 */
	/* The trigger index shifts with the discarded lead. */
	trig = (devc->trigger_at > (int)lead) ? devc->trigger_at - (int)lead : 0;

	if (devc->use_trigger && trig > 0 && trig < (int)n) {
		logic.length = trig * LA5034_SAMPLE_BYTES;
		logic.data = devc->logic + lead * LA5034_SAMPLE_BYTES;
		sr_session_send(sdi, &packet);

		std_session_send_df_trigger(sdi);

		logic.length = (n - trig) * LA5034_SAMPLE_BYTES;
		logic.data = devc->logic +
			(lead + (unsigned int)trig) * LA5034_SAMPLE_BYTES;
		sr_session_send(sdi, &packet);
	} else {
		logic.length = n * LA5034_SAMPLE_BYTES;
		logic.data = devc->logic + lead * LA5034_SAMPLE_BYTES;
		sr_session_send(sdi, &packet);
	}

}

/*
 * Session callback. One BB poll per tick; while BUSY is set the sequencer
 * is still running - kingst-la2016 calls this state "sampling, waiting for
 * trigger" - so just come back next tick. No bound, ever.
 */
static int la5034_receive_data(int fd, int revents, void *cb_data)
{
	const struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc;
	gboolean busy;

	(void)fd;
	(void)revents;

	if (!sdi || !(devc = sdi->priv))
		return TRUE;

	if (!devc->go_sent) {
		if (g_get_monotonic_time() - devc->arm_time
				< (int64_t)devc->go_delay_us)
			return TRUE;
		if (la5034_go(devc) != SR_OK) {
			sr_err("Failed to start the capture.");
			sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);
		}
		return TRUE;
	}

	if (la5034_busy(devc, &busy) != SR_OK) {
		sr_err("Lost contact with the device while capturing.");
		sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);
		return TRUE;
	}
	if (busy) {
		if (!devc->waiting_logged) {
			sr_dbg("Sampling, waiting for trigger.");
			devc->waiting_logged = TRUE;
		}
		return TRUE;
	}

	if (la5034_fetch(devc) != SR_OK) {
		sr_err("Capture readout failed.");
		sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);
		return TRUE;
	}

	la5034_send_data(sdi);
	sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);

	return TRUE;
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	if (!sdi || !(devc = sdi->priv))
		return SR_ERR_ARG;

	/*
	 * Freeze the device - acquisition enable is reg 15 bit 12. This is the
	 * real abort the old no-op never performed, and it is what makes an
	 * unbounded trigger wait safe to offer.
	 */
	la5034_write_reg(devc, LA5034_REG_CTRL, devc->ctrl_base);
	sr_session_source_remove(sdi->session, -1);
	std_session_send_df_end(sdi);

	return SR_OK;
}

static struct sr_dev_driver hantek_la5034_driver_info = {
	.name = "hantek-la5034",
	.longname = "Hantek LA5034",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(hantek_la5034_driver_info);

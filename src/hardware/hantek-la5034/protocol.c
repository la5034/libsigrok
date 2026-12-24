/*
 * This file is part of the libsigrok project.
 *
 * Hantek LA5034 — wire protocol.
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
#include <inttypes.h>
#include <libftdi1/ftdi.h>
#include "protocol.h"

/*
 * 18 sample rates. Index 0 and 1 are off the ladder; from index 2 down it is
 * 800 MHz / 2^index. The vendor GUI rounds its labels badly below index 6 —
 * its "12 MS/s" is really 12.5 MHz and "800 KS/s" is 781.25 kHz — so these are
 * the true values, not the vendor's.
 */
SR_PRIV const uint64_t la5034_samplerates[LA5034_NUM_RATES] = {
	SR_MHZ(500), SR_MHZ(250), SR_MHZ(200), SR_MHZ(100),
	SR_MHZ(50), SR_MHZ(25),
	12500000, 6250000, 3125000, 1562500,
	781250, 390625, 195313, 97656, 48828, 24414, 12207, 6104,
};
SR_PRIV const size_t la5034_num_samplerates = ARRAY_SIZE(la5034_samplerates);

/*
 * Every index is now measured dense, index 1 included: its escape is
 * 0x26 = 2, found by sweeping after an earlier revision withheld the rate
 * on the strength of a single guessed value that failed.
 *
 * Index 1 was advertised as 246 MHz. That was measured while the driver
 * put index 1 on the WRONG clock source: with 0x4C's mode field at 2 it
 * runs 214.1 +-3.5 MS/s, and the 246 figure came from that regime. On
 * mode 1 - the source this rate actually needs - it is 250.6 +-0.2 MS/s
 * against a branch-free reference, so 250 is correct and the 1.6%
 * "offset" was an artefact of the misconfiguration.
 */
SR_PRIV gboolean la5034_rate_is_dense(size_t idx)
{
	(void)idx;
	return TRUE;		/* every index has a measured dense 0x26 */
}

/*
 * Channel order IS bit order. The two pods are bit-interleaved: pod A on even
 * bits, pod B on odd bits — measured on the bench, not assumed.
 *   bit 0 = ACLK, bit 1 = BCLK, bit 2 = A0, bit 3 = B0, ... bit 32/33 = A15/B15
 */
SR_PRIV const char *la5034_channel_names[] = {
	"ACLK", "BCLK",
	"A0", "B0", "A1", "B1", "A2", "B2", "A3", "B3",
	"A4", "B4", "A5", "B5", "A6", "B6", "A7", "B7",
	"A8", "B8", "A9", "B9", "A10", "B10", "A11", "B11",
	"A12", "B12", "A13", "B13", "A14", "B14", "A15", "B15",
};

/* Discard anything still queued, locally and on the endpoint.
 *
 * The protocol never pipelines: one command, one response. Anything pending
 * when a new command starts is residue from the previous exchange — in
 * practice the tail of a dump the host did not drain. Left in place it is
 * returned as the next command's acknowledgement and everything desynchronises
 * from there. */
static void la5034_drain(struct dev_context *devc)
{
	uint8_t pkt[LA5034_FTDI_PKT];
	int ret;

	for (;;) {
		ret = ftdi_read_data(devc->ftdic, pkt, sizeof(pkt));
		if (ret <= 0)
			return;
	}
}

/* Read n payload bytes. libftdi already strips the FTDI status header. */
static int la5034_read(struct dev_context *devc, uint8_t *buf, size_t n,
		unsigned int timeout_ms)
{
	gint64 deadline;
	size_t got = 0;
	int ret;

	deadline = g_get_monotonic_time() + timeout_ms * 1000;
	while (got < n) {
		ret = ftdi_read_data(devc->ftdic, buf + got, n - got);
		if (ret < 0)
			return SR_ERR_IO;
		got += ret;
		if (got < n && g_get_monotonic_time() > deadline)
			return SR_ERR_TIMEOUT;
	}

	return SR_OK;
}

SR_PRIV int la5034_cmd(struct dev_context *devc, uint8_t op, uint8_t a,
		uint8_t b, uint8_t *reply, size_t reply_len)
{
	uint8_t frame[LA5034_FRAME_LEN];
	uint8_t echo;
	int ret;

	la5034_drain(devc);

	memset(frame, 0, sizeof(frame));
	frame[0] = op;
	frame[1] = a;
	frame[2] = b;

	ret = ftdi_write_data(devc->ftdic, frame, sizeof(frame));
	if (ret != (int)sizeof(frame)) {
		sr_err("Short write for opcode 0x%02x.", op);
		return SR_ERR_IO;
	}

	if (!reply_len)
		return SR_OK;

	/* The device acknowledges by echoing the opcode as the first byte. */
	ret = la5034_read(devc, reply, reply_len, 2000);
	if (ret != SR_OK)
		return ret;

	echo = reply[0];
	if (echo != op) {
		/*
		 * Resynchronisation. The device can leave exactly ONE stale
		 * byte ahead of a reply, and the vendor library tolerates the
		 * same thing: it reads past a leading byte and accepts the
		 * echo sitting behind it (notes/protocol-acquisition.md:137).
		 *
		 * We drain before every command, but a byte already in flight
		 * when the drain runs arrives after it. Without this path that
		 * one stray byte desynchronises every command that follows,
		 * and since a configure opens with register 0x00 the whole
		 * device then looks dead - scan still works, because that only
		 * reads descriptors.
		 */
		sr_dbg("Resync for 0x%02x: dropping stale 0x%02x.", op, echo);
		memmove(reply, reply + 1, reply_len - 1);
		ret = la5034_read(devc, reply + reply_len - 1, 1, 2000);
		if (ret != SR_OK)
			return ret;
		echo = reply[0];
		if (echo != op) {
			sr_dbg("Bad echo for 0x%02x: got 0x%02x.", op, echo);
			return SR_ERR_IO;
		}
	}

	return SR_OK;
}

SR_PRIV int la5034_write_reg(struct dev_context *devc, uint8_t addr, uint8_t val)
{
	uint8_t reply;

	return la5034_cmd(devc, LA5034_OP_REG, addr, val, &reply, 1);
}

/*
 * Threshold DAC. Measured on the wire across eight logic-family presets:
 *   code = trunc(94 + V * 250/23)      ~92 mV per LSB
 * The slope is a hardware constant; the intercept may carry this unit's
 * calibration, since the application pre-corrects using the FTDI EEPROM words
 * before calling into the vendor library.
 */
SR_PRIV uint8_t la5034_threshold_code(float volts)
{
	int code;

	code = (int)(94.0f + volts * (250.0f / 23.0f));
	if (code < 0)
		code = 0;
	if (code > 255)
		code = 255;

	return (uint8_t)code;
}

/* Slot byte address = (bank * 8 + j) * 5, least significant byte first. The
 * slots live inside the 80-byte register file, so writing a trigger costs
 * nothing beyond the configure pass that happens anyway. */
static void la5034_set_slot(struct dev_context *devc, int bank, int j,
		uint64_t value40)
{
	int base = (bank * 8 + j) * 5, n;

	for (n = 0; n < 5; n++)
		devc->regs[base + n] = (value40 >> (8 * n)) & 0xFF;
}

static void la5034_clear_bank(struct dev_context *devc, int bank)
{
	int j;

	for (j = 0; j < LA5034_TRIG_SLOTS; j++)
		la5034_set_slot(devc, bank, j, 0);
}

/*
 * Equal term: fire when the masked channels hold `value`.
 *
 * Slot 2 carries term enables and they are INVERTED — a set bit DISABLES
 * that term. Here Range (35) and Duration (36) are disabled and Equal (37)
 * is left enabled.
 *
 * tools/la5034.py scatters a compact value onto the mask bits; no scatter is
 * needed here because sigrok hands us one match per channel, so bit n of
 * `value` is already channel n.
 */
static void la5034_term_equal(struct dev_context *devc, int bank,
		uint64_t mask, uint64_t value)
{
	const uint64_t ch = ((uint64_t)1 << LA5034_NUM_CHANNELS) - 1;

	la5034_set_slot(devc, bank, 0, value & ch);
	la5034_set_slot(devc, bank, 1, mask & ch);
	la5034_set_slot(devc, bank, 2, ((uint64_t)1 << 35) | ((uint64_t)1 << 36));
	la5034_set_slot(devc, bank, 3, (uint64_t)LA5034_EDGE_NONE << 38);
	la5034_set_slot(devc, bank, 4, 0);
	la5034_set_slot(devc, bank, 5, 0);
	la5034_set_slot(devc, bank, 6, 0);
}

/* Edge term on a single channel. Slot 0 bits 34-39 select the channel; all
 * three masked terms are disabled so only the edge remains. */
static void la5034_term_edge(struct dev_context *devc, int bank,
		int channel, int slope)
{
	la5034_set_slot(devc, bank, 0, (uint64_t)(channel & 0x3F) << 34);
	la5034_set_slot(devc, bank, 1, 0);
	la5034_set_slot(devc, bank, 2, ((uint64_t)1 << 35) | ((uint64_t)1 << 36)
			| ((uint64_t)1 << 37));
	la5034_set_slot(devc, bank, 3, (uint64_t)(slope & 3) << 38);
	la5034_set_slot(devc, bank, 4, 0);
	la5034_set_slot(devc, bank, 5, 0);
	la5034_set_slot(devc, bank, 6, 0);
}

/* Software PDEP: expand a compact group value onto the set bits of mask.
 * Done in 64-bit C, so unlike the vendor's x86 version it stays correct for
 * channels 32 and 33 - that is the scatter bug documented in
 * sdk_dll_analysis.md, which silently INVERTS those channels. */
static uint64_t la5034_scatter(uint64_t value, uint64_t mask)
{
	uint64_t out = 0, src = value;
	int ch;

	for (ch = 0; ch < LA5034_NUM_CHANNELS; ch++) {
		if ((mask >> ch) & 1) {
			if (src & 1) out |= (uint64_t)1 << ch;
			src >>= 1;
		}
	}
	return out;
}

/* Range term. mode: 0 ==Max, 1 ==Min or ==Max, 2 not-in-range, 3 in-range. */
static void la5034_term_range(struct dev_context *devc, int bank, uint64_t mask,
		uint64_t vmin, uint64_t vmax, int mode)
{
	const uint64_t ch = ((uint64_t)1 << LA5034_NUM_CHANNELS) - 1;

	la5034_set_slot(devc, bank, 0, 0);
	la5034_set_slot(devc, bank, 1, (uint64_t)(mode & 7) << 34);
	la5034_set_slot(devc, bank, 2, ((uint64_t)1 << 36) | ((uint64_t)1 << 37)
			| (la5034_scatter(vmax, mask) & ch));
	la5034_set_slot(devc, bank, 3, ((uint64_t)3 << 38)
			| (la5034_scatter(vmin, mask) & ch));
	la5034_set_slot(devc, bank, 4, mask & ch);
	la5034_set_slot(devc, bank, 5, 0);
	la5034_set_slot(devc, bank, 6, 0);
}

/*
 * Duration term: masked channels equal `value` for >= min_samples.
 *
 * EARLY-FIRE: it trips the moment the counter crosses, so "shorter than N"
 * is not expressible. Slot 4 MUST carry the channel mask - the counter
 * watches the bus defined there, and with slot 4 zeroed the term arms but
 * never matches, which looks exactly like it not working.
 */
static void la5034_term_duration(struct dev_context *devc, int bank,
		uint64_t mask, uint64_t value, uint32_t min_samples)
{
	const uint64_t ch = ((uint64_t)1 << LA5034_NUM_CHANNELS) - 1;

	la5034_set_slot(devc, bank, 0, la5034_scatter(value, mask) & ch);
	la5034_set_slot(devc, bank, 1, (mask & ch) | ((uint64_t)1 << 37));
	la5034_set_slot(devc, bank, 2, (uint64_t)1 << 37);
	la5034_set_slot(devc, bank, 3, (uint64_t)3 << 38);
	la5034_set_slot(devc, bank, 4, mask & ch);
	la5034_set_slot(devc, bank, 5, 0xFFFFFF);
	la5034_set_slot(devc, bank, 6, min_samples);
}

static void la5034_program_term(struct dev_context *devc, int bank,
		const struct la_term *t)
{
	switch (t->kind) {
	case LA_TERM_EDGE:
		la5034_term_edge(devc, bank, t->chan, t->slope);
		break;
	case LA_TERM_EQUAL:
		/* the spec grammar gives a COMPACT group value, so scatter it;
		 * la5034_term_equal() takes an already-placed value because
		 * sigrok's own path hands one match per channel */
		la5034_term_equal(devc, bank, t->mask,
				la5034_scatter(t->value, t->mask));
		break;
	case LA_TERM_RANGE:
		la5034_term_range(devc, bank, t->mask, t->vmin, t->vmax,
				t->range_mode);
		break;
	case LA_TERM_DURATION:
		la5034_term_duration(devc, bank, t->mask, t->value, t->dur_min);
		break;
	}
}

/*
 * Program a parsed `triggerpattern` spec into the banks.
 *
 * This is the route to the terms sigrok's own trigger model cannot express
 * - Range, Duration, and an OR between banks - which is the whole reason
 * the config key exists.
 */
SR_PRIV int la5034_program_spec(struct dev_context *devc, const struct la_spec *sp)
{
	unsigned i;

	la5034_clear_bank(devc, LA5034_BANK_A);
	la5034_clear_bank(devc, LA5034_BANK_B);
	devc->bank_en = 1 << LA5034_BANK_A;
	devc->combine_and = FALSE;

	if (sp->n_terms == 1 && sp->terms[0].kind == LA_TERM_EDGE &&
			sp->terms[0].slope == LA_EDGE_EITHER) {
		/* slope 2 is broken in hardware - it fires even on a line that
		 * never moves - so synthesise either-edge as rising OR falling
		 * across both banks, never by writing slope 2. */
		la5034_term_edge(devc, LA5034_BANK_A, sp->terms[0].chan,
				LA5034_EDGE_RISING);
		la5034_term_edge(devc, LA5034_BANK_B, sp->terms[0].chan,
				LA5034_EDGE_FALLING);
		devc->bank_en = (1 << LA5034_BANK_A) | (1 << LA5034_BANK_B);
		devc->combine_and = FALSE;
		return SR_OK;
	}
	for (i = 0; i < sp->n_terms; i++)
		la5034_program_term(devc, i == 0 ? LA5034_BANK_A : LA5034_BANK_B, &sp->terms[i]);
	if (sp->n_terms == 2) {
		devc->bank_en = (1 << LA5034_BANK_A) | (1 << LA5034_BANK_B);
		devc->combine_and = (sp->combine == LA_COMBINE_AND);
	}
	return SR_OK;
}

/*
 * Translate the session's trigger into bank terms.
 *
 * The device has exactly two banks and one term apiece, combined by 0x4C
 * bit 5 (0 = OR, 1 = AND). That budget is what decides which sigrok triggers
 * are accepted:
 *
 *   levels only            -> bank A Equal, one term covers every channel
 *   one rising/falling     -> bank A Edge
 *   one either-edge        -> bank A rising OR bank B Edge falling
 *   one slope + levels     -> bank A Edge AND bank B Equal
 *   either-edge + levels   -> rejected, would need three banks
 *   more than one edge     -> rejected, one edge term per bank
 *   more than one stage    -> rejected, there is no sequencer
 *
 * Either-edge is built from two banks because the hardware's own slope 2
 * is broken: it fires unconditionally, including on a line that never moves
 * (measured 4/4 static). The two-bank form is measured good, 5/5 moving and
 * 0/5 static under both bank assignments.
 */
SR_PRIV int la5034_convert_trigger(const struct sr_dev_inst *sdi)
{
	{
		struct dev_context *d = sdi->priv;
		if (d->triggerpattern[0]) {
			struct la_spec sp;
			char e[LA_SPEC_ERRLEN];
			int ret;
			if (la_spec_parse(d->triggerpattern, &sp, e, sizeof(e)) != 0) {
				sr_err("triggerpattern: %s", e);
				return SR_ERR_ARG;
			}
			/* Explicit precedence. PulseView still shows its own
			 * per-channel trigger UI and a user can set both; a
			 * silent conflict between two trigger sources would be
			 * a nasty thing to chase. */
			if (sr_session_trigger_get(sdi->session))
				sr_warn("triggerpattern is set, so the per-channel "
					"trigger is ignored.");
			/*
			 * program_spec() only fills the banks. use_trigger and
			 * trigger_at are this function's job, and this path
			 * returns before the per-channel path sets them below.
			 * Without them la5034_arm() takes !use_trigger and
			 * writes FORCE_A, so every triggerpattern capture
			 * completed instantly with the terms correctly armed
			 * in the banks and nothing waiting on them - and
			 * trigger_at stayed 0, so no trigger marker was
			 * emitted and the pre-trigger region was never located.
			 */
			ret = la5034_program_spec(d, &sp);
			if (ret == SR_OK) {
				d->use_trigger = TRUE;
				d->trigger_at = LA5034_NUM_SAMPLES *
						d->capture_ratio / 100;
			}
			return ret;
		}
	}

	struct dev_context *devc = sdi->priv;
	struct sr_trigger *trigger;
	struct sr_trigger_stage *stage;
	struct sr_trigger_match *match;
	GSList *l, *m;
	uint64_t bit, level_mask = 0, level_value = 0;
	int idx, edge_channel = -1, edge_match = 0;
	int n_edges = 0, n_levels = 0;

	devc->use_trigger = FALSE;
	/*
	 * Bank A enabled by default, NOT zero.
	 *
	 * 0x27 bits 0/1 are the trigger bank A/B enables, and the force bit
	 * (0x0E bit 2) is BANK A's force - so forcing does nothing unless
	 * bank A is enabled. Writing 0x27 = 0 here made every untriggered
	 * capture fail with "trigger did not fire", because the force had no
	 * bank to act on. The Python reference driver writes 0x27 = 0x01
	 * unconditionally for exactly this reason. The trigger paths below
	 * assign their own value and override this.
	 */
	devc->bank_en = 1 << LA5034_BANK_A;
	devc->combine_and = FALSE;
	devc->trigger_at = 0;
	la5034_clear_bank(devc, LA5034_BANK_A);
	la5034_clear_bank(devc, LA5034_BANK_B);

	if (!(trigger = sr_session_trigger_get(sdi->session)))
		return SR_OK;		/* no trigger: the capture is forced */

	if (g_slist_length(trigger->stages) > 1) {
		sr_err("This device has no trigger sequencer; one stage only.");
		return SR_ERR_NA;
	}

	for (l = trigger->stages; l; l = l->next) {
		stage = l->data;
		for (m = stage->matches; m; m = m->next) {
			match = m->data;
			if (!match->channel || !match->channel->enabled)
				continue;
			idx = match->channel->index;
			if (idx < 0 || idx >= LA5034_NUM_CHANNELS)
				continue;
			bit = (uint64_t)1 << idx;

			switch (match->match) {
			case SR_TRIGGER_ZERO:
				level_mask |= bit;
				n_levels++;
				break;
			case SR_TRIGGER_ONE:
				level_mask |= bit;
				level_value |= bit;
				n_levels++;
				break;
			case SR_TRIGGER_RISING:
			case SR_TRIGGER_FALLING:
			case SR_TRIGGER_EDGE:
				edge_channel = idx;
				edge_match = match->match;
				n_edges++;
				break;
			default:
				sr_err("Unsupported trigger match %d.",
					match->match);
				return SR_ERR_NA;
			}
		}
	}

	if (!n_edges && !n_levels)
		return SR_OK;		/* nothing usable: fall back to force */

	if (n_edges > 1) {
		sr_err("Only one edge trigger is supported; the device has a "
			"single edge term per bank.");
		return SR_ERR_NA;
	}

	if (!n_edges) {
		/* Levels only — one Equal term covers all of them at once. */
		la5034_term_equal(devc, LA5034_BANK_A, level_mask, level_value);
		devc->bank_en = 1 << LA5034_BANK_A;
	} else if (edge_match == SR_TRIGGER_EDGE) {
		if (n_levels) {
			sr_err("Either-edge combined with level matches needs "
				"three trigger banks; the device has two.");
			return SR_ERR_NA;
		}
		la5034_term_edge(devc, LA5034_BANK_A, edge_channel,
			LA5034_EDGE_RISING);
		la5034_term_edge(devc, LA5034_BANK_B, edge_channel,
			LA5034_EDGE_FALLING);
		devc->bank_en = (1 << LA5034_BANK_A) | (1 << LA5034_BANK_B);
		devc->combine_and = FALSE;		/* OR */
	} else {
		int slope = (edge_match == SR_TRIGGER_RISING) ?
			LA5034_EDGE_RISING : LA5034_EDGE_FALLING;

		la5034_term_edge(devc, LA5034_BANK_A, edge_channel, slope);
		devc->bank_en = 1 << LA5034_BANK_A;

		if (n_levels) {
			la5034_term_equal(devc, LA5034_BANK_B,
				level_mask, level_value);
			devc->bank_en |= 1 << LA5034_BANK_B;
			devc->combine_and = TRUE;
			/* The OR combine is bench-measured; AND is not. It is
			 * offered because "edge on CLK while CS is low" is the
			 * commonest real trigger, but say so rather than let a
			 * silent misfire look like a device fault. */
			sr_warn("Edge-plus-level uses the banks' AND combine, "
				"which is not bench-verified on this device.");
		}
	}

	devc->use_trigger = TRUE;
	devc->trigger_at = LA5034_NUM_SAMPLES * devc->capture_ratio / 100;

	return SR_OK;
}

SR_PRIV int la5034_configure(struct dev_context *devc)
{
	unsigned int post_pairs, clock_mode;
	int i, rate = devc->rate_idx;

	/*
	 * Clear only what this function owns. Bank A slots 0-6 are bytes
	 * 0x00-0x22 and bank B slots 0-6 are bytes 0x28-0x4A; those belong to
	 * la5034_convert_trigger(), which runs first and clears them itself.
	 * A blanket memset here would quietly wipe the trigger that was just
	 * programmed — the two functions own disjoint ranges on purpose.
	 */
	memset(&devc->regs[0x23], 0, 0x28 - 0x23);	/* slot 7 of bank A */
	memset(&devc->regs[0x4B], 0, LA5034_NUM_REGS - 0x4B);	/* and of B */

	devc->regs[LA5034_REG_THRESH_A] = la5034_threshold_code(devc->threshold_a);
	devc->regs[LA5034_REG_THRESH_B] = la5034_threshold_code(devc->threshold_b);

	/*
	 * Rate fields. 0x25 selects the rate; 0x26 is a DENSITY control, not a
	 * second divisor. The capture duplicates — word i carries (S_i, S_i+1),
	 * so consecutive words share an endpoint and 2048 slots hold ~1025
	 * distinct samples — exactly when 0x26 lands in {0x25 - 1, 0x25}.
	 * Measured exhaustively by sweeping 0x26 across 0..255.
	 *
	 * The vendor's LASetSampleRate lands in that set at EVERY rate through
	 * all three of its code paths, which is why its captures show every
	 * edge up to two slots wide. Writing a 0x26 outside the set recovers
	 * the full 2048: measured DENSE (modal run length 1, mean 1.01, ~2030
	 * distinct consecutive values against an LFSR stimulus) at every index
	 * from 2 down, and at index 0 with 0x26 = 2 (495.3 MHz, sigma 0.01
	 * slots over 12 captures).
	 *
	 * Index 1 is the exception and is withheld from the advertised rate
	 * list by la5034_rate_is_dense(). It sits off the 800MHz/2^(a-1)
	 * ladder and no dense 0x26 has been found for it; 0x26 = 3 was
	 * measured BAD, swinging 200.4 -> 99.2 MHz between clock modes. The
	 * duplicating value is kept here so the register state stays coherent
	 * if the index is ever reached, but it is not offered to the user.
	 */
	/*
	 * Dense escape, looked up - NOT computed. See tools/dense_escapes.tsv
	 * for the measured table and tools/test_dense_table.py which checks
	 * this copy against it.
	 *
	 * 0x26 decides whether a capture holds 2048 distinct samples or 1025.
	 * There is no reliable rule: |0x26-0x25| <= 1 predicts the duplicating
	 * set at most rates and fails at 0x25 = 3 and 4, where the unstable
	 * cell sits next to a rock-solid one.
	 *
	 * Criterion: in a duplicated stream every sample is emitted twice, so
	 * every run has EVEN length. A dense escape must show ODD runs in
	 * EVERY capture; a cell that ever reads 0 % odd duplicates sometimes.
	 * Two cells are UNSTABLE and are never selected - 0x25=3 with 0x26=0
	 * (0.0-25.3 % odd) and 0x25=4 with 0x26=1 (0.0-24.1 %) - dense on
	 * some repeats and duplicated on others at identical registers. This
	 * driver used 0x25=3 / 0x26=0 until it was measured, so 200 MHz
	 * duplicated on an unpredictable share of captures.
	 */
	static const uint8_t la5034_dense_escape[] = {
		2, 2, 0, 1, 0, 0, 0, 0, 0, 0,
		0, 0, 0, 0, 0, 0, 0, 0, 0,
	};
	unsigned int rate_a = (rate <= 1) ? (unsigned int)rate
					  : (unsigned int)rate + 1;

	if (devc->ext_clock) {
		/* 0x25 names the source; 0x26 = 0 is dense, giving 1:1.
		 * See LA5034_RATE_EXT_ACLK in protocol.h for the measurement
		 * and its control. The samplerate the user set is NOT written
		 * to the device - it is only their declared nominal, used for
		 * the time axis and for the fill wait in la5034_capture(). */
		devc->regs[LA5034_REG_RATE_A] = devc->ext_clock_src
			? LA5034_RATE_EXT_BCLK : LA5034_RATE_EXT_ACLK;
		devc->regs[LA5034_REG_RATE_B] = 0;
	} else {
		devc->regs[LA5034_REG_RATE_A] = rate_a;
		devc->regs[LA5034_REG_RATE_B] =
			(rate_a < ARRAY_SIZE(la5034_dense_escape))
			? la5034_dense_escape[rate_a] : 0;
	}

	/* Which trigger banks are evaluated, resolved by convert_trigger(). */
	devc->regs[LA5034_REG_BANK_EN] = devc->bank_en;

	/* Post-trigger count, in pairs, from the capture ratio. */
	post_pairs = (unsigned int)((100 - devc->capture_ratio) * 20.48) >> 1;
	/*
	 * The two OFF-LADDER rates each need a different clock source, and
	 * the wrong one is unstable rather than merely offset. Measured
	 * against a branch-free 8 MHz reference, with the ladder rates as
	 * controls:
	 *
	 *   idx 0   mode 1: 444.1 +-177.2 MS/s    mode 2: 499.0 +-0.2
	 *   idx 1   mode 1: 250.6 +-  0.2         mode 2: 214.1 +-3.5
	 *   idx 2   mode 1: 198.4 +-  0.9         mode 2: 198.2 +-0.1  control
	 *   idx 3   mode 1:  99.1 +-  0.0         mode 2:  99.0 +-0.0  control
	 *
	 * The ladder rates are indifferent, so this belongs to the two
	 * synthesizers rather than to the mode field at large. This driver
	 * used mode 2 everywhere, which is right at index 0 and wrong at
	 * index 1.
	 */
	clock_mode = (devc->rate_idx == 1) ? 1 : LA5034_CLOCK_MODE;
	devc->regs[LA5034_REG_POST_LO] = post_pairs & 0xFF;
	devc->ctrl_base = ((post_pairs >> 8) & 0x03) | (clock_mode << 2);
	if (devc->combine_and)
		devc->ctrl_base |= LA5034_CTRL_AND;
	devc->regs[LA5034_REG_CTRL] = devc->ctrl_base;

	/* Full register image, for diagnosis: sigrok-cli -l 5 */
	{
		char line[3 * 16 + 1];
		int r, c, n;
		sr_dbg("--- register image: ext_clock=%d src=%d use_trigger=%d "
		       "bank_en=0x%02x rate_idx=%d samplerate=%" PRIu64,
		       devc->ext_clock, devc->ext_clock_src, devc->use_trigger,
		       devc->bank_en, devc->rate_idx, devc->cur_samplerate);
		for (r = 0; r < LA5034_NUM_REGS; r += 16) {
			n = 0;
			for (c = 0; c < 16 && r + c < LA5034_NUM_REGS; c++)
				n += sprintf(line + n, "%02x ", devc->regs[r + c]);
			sr_dbg("  %02x: %s", r, line);
		}
	}

	for (i = 0; i < LA5034_NUM_REGS; i++) {
		if (la5034_write_reg(devc, i, devc->regs[i]) != SR_OK) {
			sr_err("Failed writing register 0x%02x.", i);
			return SR_ERR;
		}
	}

	return SR_OK;
}

/*
 * One capture: arm, force or wait, poll until not-busy, then dump.
 *
 * The force write is what the vendor does in Auto run mode, and it is how an
 * untriggered capture completes at all. It is mutually exclusive with a real
 * trigger: forcing would fire the capture immediately and the configured
 * condition would never be tested.
 *
 * reply[6] is BUSY, and BUSY means "still waiting for the trigger" — measured
 * against a static line, where an armed edge trigger holds BUSY = 1 for the
 * full poll and a moving line clears it. Polling does NOT disturb the armed
 * state (193 polls during the wait changes nothing), so the loop is free to
 * run as fast as it likes.
 */
/*
 * ACQUISITION IS ASYNCHRONOUS. It used to block inside
 * dev_acquisition_start() and give up on a trigger after 3000 polls, i.e.
 * 30 s. A survey of all 88 drivers in this tree found that string only
 * here: no other driver bounds a trigger wait, because waiting is the
 * point - a trigger exists to catch a rare event. The bound was really a
 * workaround for having no way to cancel.
 *
 * The shape below follows the sibling driver hantek-4032l (usb_source_add
 * + return immediately + a dev_acquisition_stop that really stops), and
 * reports the wait the way kingst-la2016 does, whose run-state register
 * has "bit 2: 0 = waiting for trigger, 1 = trigger seen". Our equivalent
 * of that bit is BUSY, byte 6 of the BB reply.
 *
 *   la5034_arm()    arm, force if untriggered, note when F0 is due
 *   la5034_go()     issue F0 once that delay has elapsed
 *   la5034_busy()   one BB poll; TRUE while the sequencer is running
 *   la5034_fetch()  freeze, dump, verify the mirror, deinterleave
 */
SR_PRIV int la5034_arm(struct dev_context *devc)
{
	uint8_t reply[7];

	if (la5034_write_reg(devc, LA5034_REG_CTRL,
			devc->ctrl_base | LA5034_CTRL_ARM) != SR_OK)
		return SR_ERR;
	if (la5034_cmd(devc, LA5034_OP_ARM, 0, 0, reply, 1) != SR_OK)
		return SR_ERR;
	if (!devc->use_trigger) {
		if (la5034_write_reg(devc, LA5034_REG_FORCE_A,
				LA5034_FORCE_VALUE) != SR_OK)
			return SR_ERR;
	}
	/*
	 * Let the acquisition window elapse BEFORE F0 where the capture is
	 * not gated by a trigger condition, exactly as the blocking version
	 * did - F0 arriving early truncates such a capture.
	 */
	devc->go_delay_us = 0;
	if ((!devc->use_trigger || devc->ext_clock) && devc->cur_samplerate)
		devc->go_delay_us = (LA5034_NUM_SAMPLES * G_USEC_PER_SEC)
				/ devc->cur_samplerate + 10000;
	devc->arm_time = g_get_monotonic_time();
	devc->go_sent = FALSE;
	devc->waiting_logged = FALSE;

	return SR_OK;
}

SR_PRIV int la5034_go(struct dev_context *devc)
{
	uint8_t reply[7];

	if (la5034_cmd(devc, LA5034_OP_GO, 0, 0, reply, 1) != SR_OK)
		return SR_ERR;
	devc->go_sent = TRUE;

	return SR_OK;
}

SR_PRIV int la5034_busy(struct dev_context *devc, gboolean *busy)
{
	uint8_t reply[7];

	if (la5034_cmd(devc, LA5034_OP_LIVE, 0, 0, reply, 7) != SR_OK)
		return SR_ERR;
	*busy = (reply[6] != 0);

	return SR_OK;
}

SR_PRIV int la5034_fetch(struct dev_context *devc)
{
	int i, ret;

	if (la5034_write_reg(devc, LA5034_REG_CTRL, devc->ctrl_base) != SR_OK)
		return SR_ERR;

	/*
	 * Dump. Read the whole thing in one go — the vendor's 1024 reads of 10
	 * bytes is gratuitous and pathological against a 16 ms latency timer.
	 */
	la5034_drain(devc);
	{
		uint8_t frame[LA5034_FRAME_LEN];
		memset(frame, 0, sizeof(frame));
		frame[0] = LA5034_OP_DUMP;
		if (ftdi_write_data(devc->ftdic, frame, sizeof(frame))
				!= (int)sizeof(frame))
			return SR_ERR_IO;
	}
	ret = la5034_read(devc, devc->dump, LA5034_DUMP_BYTES, 15000);
	if (ret != SR_OK) {
		sr_err("Short read on capture dump.");
		return ret;
	}

	/*
	 * THE DEVICE SENDS THE BUFFER TWICE. One OP_DUMP streams exactly
	 * 2 x LA5034_DUMP_BYTES - two byte-identical copies - every time,
	 * regardless of trigger position, on every dump. Measured by reading
	 * until the endpoint runs dry: identical SHA-256, distinct-word count
	 * and transition count for both halves.
	 *
	 * Reading only the first copy leaves the second queued, where the
	 * NEXT command's drain swallows it. That costs ~550 ms per
	 * acquisition, charged to an unrelated call, and leaves a stale-reply
	 * hazard: LA5034_DUMP_BYTES is an exact multiple of the 10-byte
	 * frame, so the residue never shifts framing - it returns a byte of
	 * the PREVIOUS reply instead, which looks like a desync that
	 * "recovers" at shift 0 because there was never a misalignment.
	 *
	 * Consume it here, where it belongs. The time is paid either way, and
	 * comparing the copies is a free end-to-end integrity check on a
	 * protocol that carries no checksum.
	 */
	ret = la5034_read(devc, devc->mirror, LA5034_DUMP_BYTES, 15000);
	if (ret != SR_OK) {
		sr_err("Short read on the mirrored copy of the dump.");
		return ret;
	}
	/*
	 * The comparison is only valid because this driver always stops
	 * acquisition before dumping. It is ONE memory read twice, not two
	 * banks: dumping during a LIVE acquisition makes the halves differ
	 * by 774-1844 bytes, because they are streamed ~65 ms apart from a
	 * memory still being written. If a rolling read is ever added here,
	 * this check must be skipped for it.
	 */
	if (memcmp(devc->dump, devc->mirror, LA5034_DUMP_BYTES) != 0) {
		sr_err("Dump mirror mismatch - the readout was corrupted. "
		       "(Only valid with acquisition stopped, which it is here.)");
		return SR_ERR_IO;
	}

	/*
	 * Deinterleave. Each 10-byte group holds TWO samples interleaved by
	 * byte parity: even bytes are one sample (LSB first), odd bytes the
	 * other. Channel n is bit n of the resulting 40-bit word.
	 */
	for (i = 0; i < LA5034_NUM_SAMPLES / 2; i++) {
		const uint8_t *in = devc->dump + i * 10;
		uint8_t *s0 = devc->logic + (i * 2) * LA5034_SAMPLE_BYTES;
		uint8_t *s1 = s0 + LA5034_SAMPLE_BYTES;
		int k;

		/* ODD bytes are the chronologically first sample. Measured
		 * against a jitter-free square wave: odd-first gives 1
		 * single-sample run in 2048, even-first gives 246 - a spurious
		 * spike flanking every edge. The error hides on slow signals,
		 * where swapping adjacent samples changes no bit value. */
		for (k = 0; k < LA5034_SAMPLE_BYTES; k++) {
			s0[k] = in[k * 2 + 1];
			s1[k] = in[k * 2];
		}
	}

	return SR_OK;
}

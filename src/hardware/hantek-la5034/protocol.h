/*
 * This file is part of the libsigrok project.
 *
 * Hantek LA5034 — 34-channel logic analyzer.
 *
 * Protocol reverse-engineered and verified against real hardware; see
 * PROTOCOL.md in the LA5034 research repository for the evidence behind
 * every constant in this file.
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

#ifndef LIBSIGROK_HARDWARE_HANTEK_LA5034_PROTOCOL_H
#define LIBSIGROK_HARDWARE_HANTEK_LA5034_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "trigger_spec.h"

#define LOG_PREFIX "hantek-la5034"

/*
 * The device is an FT232BM used as an opaque bulk byte pipe — the vendor
 * software never sets a baud rate, framing or bit mode. Its FTDI EEPROM is
 * unprogrammed, so it reports stock descriptors and is NOT self-identifying:
 * any bare FT232 looks the same. bcdDevice 0x0400 plus an absent serial is
 * the best available discriminator, and it is a heuristic, not proof.
 */
#define LA5034_VID		0x0403
#define LA5034_PID		0x6001
#define LA5034_BCD_FT232BM	0x0400

/* Every command is exactly 10 bytes; bytes 3..9 are ignored padding. */
#define LA5034_FRAME_LEN	10

/* Opcodes — this is the complete set; there are no others. */
#define LA5034_OP_REG		0xAA	/* aa <addr> <val>, 1-byte echo       */
#define LA5034_OP_LIVE		0xBB	/* one live sample, 7-byte reply      */
#define LA5034_OP_DUMP		0xCC	/* dump buffer: streams 2 x 10240 B!  */
#define LA5034_OP_ARM		0xDD	/* arm step, 1-byte echo              */
#define LA5034_OP_CFG		0xEE	/* bracket; functionally a no-op      */
#define LA5034_OP_GO		0xF0	/* start acquisition, 1-byte echo     */

/*
 * Register file: 16 registers of 40 bits, written one byte at a time,
 * byte address = reg * 5 + n, least significant byte first.
 */
#define LA5034_NUM_REGS		80
#define LA5034_REG_THRESH_A	0x23
#define LA5034_REG_THRESH_B	0x24
#define LA5034_REG_RATE_A	0x25
#define LA5034_REG_RATE_B	0x26
#define LA5034_REG_BANK_EN	0x27	/* bit 0 = bank A, bit 1 = bank B     */
#define LA5034_REG_POST_LO	0x4B
/*
 * External clocking ("state mode"). 0x25 names the SOURCE, 19 = ACLK and
 * 20 = BCLK, and 0x26 stays a density control exactly as on the ladder.
 *
 * 0x26 MATTERS A GREAT DEAL HERE - MEASURED. With a counter advancing +1
 * per external clock cycle:
 *
 *   0x25/0x26   distinct counter values   dominant steps     ratio
 *     20 / 20          68 of 128          +0 x899, +2 x496    2:1
 *     20 /  0         128 of 128          +1 x1985            1:1
 *
 * The matched pair that the vendor writes stores one sample per TWO clock
 * cycles, so it throws away half the bus states. A dense 0x26 is 1:1 and
 * keeps all 2048. Controlled: moving the clock to the other pin with the
 * selected line held LOW collapses the capture to 5 distinct values, so
 * 0x26 = 0 is not an internal-rate fallback.
 *
 * The cost is that the fill gauge in the research tooling needs the
 * matched pair (it hides a prefill in the static clock line), so this
 * driver cannot use that gauge. It does not need to: see la5034_capture().
 */
#define LA5034_RATE_EXT_ACLK	19
#define LA5034_RATE_EXT_BCLK	20

#define LA5034_REG_CTRL		0x4C	/* post hi 0-1, clock 2-3, arm 4,
					 * A/B combine 5 (0 = OR, 1 = AND)    */
#define LA5034_CTRL_ARM		0x10
#define LA5034_CTRL_AND		0x20
#define LA5034_REG_FORCE_A	0x0E	/* bit 2 = bank A force trigger       */
#define LA5034_FORCE_VALUE	0x3C

/*
 * Clock source, 0x4C bits 2-3. Only 1 and 2 are real: 0 leaves no internal
 * source selected and fabricates data (2-18 transitions per channel from a
 * STATIC input, 21-29 distinct words where there should be one), and 3 is
 * acquisition off — it records zero transitions from a live 500 kHz signal.
 *
 * Of the two real ones, mode 2 is the only trustworthy one. Over 12 captures
 * of each identical configuration, measured as the reference square's period
 * in slots:
 *      0x25=0  mode 1: spread 41.05 slots, sigma 17.58   mode 2: sigma 0.01
 *      0x25=2  mode 1: spread  3.65,       sigma  1.10   mode 2: sigma 0.01
 *      0x25=1,3,4,5    both modes identical, sigma 0.01
 * The vendor selects mode 1 for rate index 0 — the device's TOP rate, and
 * the one place mode 1 will not repeat. We use mode 2 unconditionally.
 */
#define LA5034_CLOCK_MODE	2

/*
 * Trigger banks. Two banks of eight 40-bit slots; slots 0..6 define the term
 * and slot 7 holds unrelated fields. Slot byte address = (bank * 8 + j) * 5,
 * so the whole trigger definition lives inside the same 80-byte register file
 * the configure pass already writes — programming a trigger costs no extra
 * round trips.
 *
 * Term types the hardware offers: Equal (masked level), Edge, Range and
 * Duration. sigrok's trigger model can express the first two; it has no
 * representation for Range, for Duration, or for the banks' OR-combine as a
 * user-visible choice, so those capabilities are unreachable through this
 * driver by design, not by omission. They remain available via tools/la5034.py.
 */
#define LA5034_TRIG_SLOTS	7
#define LA5034_BANK_A		0
#define LA5034_BANK_B		1

/* slot 3 bits 38-39. Slope 2 ("either") is BROKEN in hardware — it fires
 * unconditionally on a static line, measured 4/4 — so it is never written.
 * Either-edge is built instead from rising in bank A OR falling in bank B,
 * measured 5/5 on a moving line and 0/5 static under both bank assignments. */
#define LA5034_EDGE_RISING	0
#define LA5034_EDGE_FALLING	1
#define LA5034_EDGE_NONE	3

/* Fixed 2 KSample buffer, returned as 5 bytes (40 bits) per sample. */
#define LA5034_NUM_SAMPLES	2048
#define LA5034_SAMPLE_BYTES	5
#define LA5034_DUMP_BYTES	(LA5034_NUM_SAMPLES * LA5034_SAMPLE_BYTES)

#define LA5034_NUM_CHANNELS	34

/* FTDI prepends two modem-status bytes to every 64-byte IN packet. */
#define LA5034_FTDI_PKT		64
#define LA5034_FTDI_HDR		2

struct dev_context {
	struct ftdi_context *ftdic;

	/* Both this device and any other bare FT232 share VID:PID 0403:6001,
	 * so the open MUST target the exact bus/address that scan() matched.
	 * Opening by VID:PID alone grabs whichever enumerates first. */
	uint8_t usb_bus;
	uint8_t usb_addr;

	uint64_t cur_samplerate;
	int rate_idx;
	gboolean ext_clock;	/* clock from a pin instead of the ladder  */
	/* Asynchronous acquisition state, driven by the session source. */
	gboolean go_sent;	/* F0 issued yet?                          */
	gboolean waiting_logged;
	int64_t arm_time;	/* g_get_monotonic_time() at the arm       */
	uint64_t go_delay_us;	/* how long to wait before F0             */
	int ext_clock_src;	/* 0 = ACLK, 1 = BCLK                      */
	uint64_t limit_samples;
	uint64_t capture_ratio;
	float threshold_a;
	float threshold_b;

	uint8_t regs[LA5034_NUM_REGS];
	uint8_t ctrl_base;

	/* Trigger, resolved from the session's sr_trigger at acquisition
	 * start. When no trigger is set the capture is forced instead; the
	 * force write and a real trigger are mutually exclusive. */
	gboolean use_trigger;
	uint8_t bank_en;	/* value for LA5034_REG_BANK_EN            */
	gboolean combine_and;	/* FALSE = banks OR'd, TRUE = AND'd        */
	char triggerpattern[LA_SPEC_MAX_TEXT];	/* spec, "" = unset */
	uint64_t trigger_at;	/* sample index the trigger sits at        */

	uint8_t *dump;		/* LA5034_DUMP_BYTES raw from the device */
	uint8_t *mirror;	/* the device's second, identical copy    */
	uint8_t *logic;		/* deinterleaved, 5 bytes per sample     */
};

/* 18 rates; index IS the rate code's ladder position. */
#define LA5034_NUM_RATES	18

SR_PRIV extern const uint64_t la5034_samplerates[LA5034_NUM_RATES];
SR_PRIV extern const size_t la5034_num_samplerates;
SR_PRIV extern const char *la5034_channel_names[];

SR_PRIV int la5034_cmd(struct dev_context *devc, uint8_t op, uint8_t a,
		uint8_t b, uint8_t *reply, size_t reply_len);
SR_PRIV int la5034_write_reg(struct dev_context *devc, uint8_t addr, uint8_t val);
SR_PRIV uint8_t la5034_threshold_code(float volts);
SR_PRIV gboolean la5034_rate_is_dense(size_t idx);
SR_PRIV int la5034_convert_trigger(const struct sr_dev_inst *sdi);
struct la_spec;
SR_PRIV int la5034_program_spec(struct dev_context *devc, const struct la_spec *sp);
SR_PRIV int la5034_configure(struct dev_context *devc);
SR_PRIV int la5034_arm(struct dev_context *devc);
SR_PRIV int la5034_go(struct dev_context *devc);
SR_PRIV int la5034_busy(struct dev_context *devc, gboolean *busy);
SR_PRIV int la5034_fetch(struct dev_context *devc);

#endif

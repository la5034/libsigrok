/*
 * LA5034 trigger spec language: text -> validated IR.
 *
 * A SECOND implementation of tools/pvhelper/spec.py. The Python one is the
 * reference and is unit-tested; this one exists because the sigrok driver is
 * C and cannot call it, and `triggerpattern` has to work with no helper
 * running at all.
 *
 * Two implementations of one grammar diverge unless they are checked against
 * each other, so trigger_spec_test.c dumps the IR in a line format that the
 * Python side emits identically, and the two are diffed over a shared vector
 * file. Change the grammar in one and that diff fails.
 *
 * Grammar (see pulseview_helper_design.md):
 *   spec     := term [ ("&"|"|") term ]        at most TWO terms: two banks
 *   term     := edge | equal | range | duration
 *   edge     := CHAN "=" ("r"|"f"|"e")
 *   equal    := group "=" value
 *   range    := "range" group "=" value ".." value [ "-" mode ]
 *   duration := "dur"   group "=" value "," ">=" N
 *   group    := CHAN | CHAN "-" CHAN | CHAN ("+" CHAN)+
 *   mode     := "in" | "out" | "min"
 *
 * USE '-', NOT ':'.  The parser accepts either as a separator (see the
 * slice_find() pairs in parse_range() and the group parser), and earlier
 * revisions of this comment showed ':' first.  That form CANNOT REACH THIS
 * DRIVER through sigrok-cli:
 *
 *     --config 'triggerpattern=range:B2+B4=0x0..0x3:out'
 *         -> sigrok-cli: "Unknown device option 'B2+B4'."
 *
 * sigrok-cli's parse_generic_arg() does g_strsplit(arg, ":", 0) with no escape
 * mechanism, so every colon inside the VALUE splits it into further key=value
 * options before libsigrok is called.  The failure surfaces as a sigrok-cli
 * error naming part of the spec, which reads like a driver fault and is not
 * one.  The '-' form is immune and is what the documentation and examples use.
 *
 * ':' is still accepted so that callers which do not go through sigrok-cli's
 * --config parsing (PulseView, direct libsigrok users) keep working.
 */
#ifndef LA5034_TRIGGER_SPEC_H
#define LA5034_TRIGGER_SPEC_H

#include <stdint.h>
#include <stddef.h>

#define LA_SPEC_MAX_TERMS	2
#define LA_SPEC_ERRLEN		192

/*
 * Longest legal spec, derived rather than guessed:
 *
 *   all 34 channel names in a '+' group  ACLK+BCLK+A0+B0+...+A15+B15
 *                                        = 117 chars
 *   longest single term is a range       "range " + group
 *                                        + "=0x3ffffffff..0x3ffffffff"
 *                                        + "-out"   = 152 chars
 *   two of those, joined by " & "        = 307 chars
 *
 * 256 was too small and would have rejected a legal maximal spec. 512
 * leaves room for the whitespace a human will actually type.
 */
#define LA_SPEC_MAX_TEXT	512
#define LA_SPEC_NUM_CHANNELS	34

enum la_term_kind { LA_TERM_EDGE, LA_TERM_EQUAL, LA_TERM_RANGE, LA_TERM_DURATION };

/* slope 2 ("either") is BROKEN in hardware and is never emitted to the
 * device; the driver synthesises it from two banks. */
enum { LA_EDGE_RISING = 0, LA_EDGE_FALLING = 1, LA_EDGE_EITHER = 2 };

/* as set_trigger_range() takes them: 0 ==Max, 1 ==Min or ==Max,
 * 2 not-in-range, 3 in-range */
enum { LA_RANGE_MAX = 0, LA_RANGE_MIN = 1, LA_RANGE_OUT = 2, LA_RANGE_IN = 3 };

enum { LA_COMBINE_NONE = -1, LA_COMBINE_AND = 0, LA_COMBINE_OR = 1 };

struct la_term {
	enum la_term_kind kind;
	int chan;		/* EDGE: channel bit index */
	int slope;		/* EDGE: LA_EDGE_* */
	uint64_t mask;		/* EQUAL/RANGE/DURATION: channel mask */
	uint64_t value;		/* EQUAL */
	uint64_t vmin, vmax;	/* RANGE */
	int range_mode;		/* RANGE: LA_RANGE_* */
	uint32_t dur_min;	/* DURATION: samples */
};

struct la_spec {
	struct la_term terms[LA_SPEC_MAX_TERMS];
	unsigned n_terms;
	int combine;		/* LA_COMBINE_* */
};

/* 0 on success; -1 with a message in err[] (never NULL-terminated short). */
int la_spec_parse(const char *text, struct la_spec *out, char *err, size_t errlen);

/* 'ACLK'/'BCLK'/'A0'..'A15'/'B0'..'B15' -> bit index, or -1 */
int la_spec_channel_bit(const char *name);
/* bit index -> name, written into buf (>= 6 bytes) */
const char *la_spec_bit_channel(int bit, char *buf, size_t buflen);

#endif

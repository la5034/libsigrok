/*
 * LA5034 trigger spec parser. See trigger_spec.h.
 *
 * Deliberately a faithful port of tools/pvhelper/spec.py, including its
 * error cases, because the two are diffed against each other over a
 * shared vector file. Where this looks over-literal, that is why.
 */
#include "trigger_spec.h"

#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>

#define ERR(...) do { if (err && errlen) snprintf(err, errlen, __VA_ARGS__); return -1; } while (0)

struct slice { const char *p; size_t n; };

static struct slice trim(const char *p, size_t n)
{
	struct slice s;
	while (n && isspace((unsigned char)*p)) { p++; n--; }
	while (n && isspace((unsigned char)p[n - 1])) n--;
	s.p = p; s.n = n;
	return s;
}

static int slice_ieq(struct slice s, const char *lit)
{
	size_t i, n = strlen(lit);
	if (s.n != n) return 0;
	for (i = 0; i < n; i++)
		if (tolower((unsigned char)s.p[i]) != tolower((unsigned char)lit[i]))
			return 0;
	return 1;
}

static int slice_istarts(struct slice s, const char *lit)
{
	size_t i, n = strlen(lit);
	if (s.n < n) return 0;
	for (i = 0; i < n; i++)
		if (tolower((unsigned char)s.p[i]) != tolower((unsigned char)lit[i]))
			return 0;
	return 1;
}

/* last occurrence of c, or -1 */
static long slice_rfind(struct slice s, char c)
{
	long i;
	for (i = (long)s.n - 1; i >= 0; i--)
		if (s.p[i] == c) return i;
	return -1;
}

static long slice_find(struct slice s, char c)
{
	size_t i;
	for (i = 0; i < s.n; i++)
		if (s.p[i] == c) return (long)i;
	return -1;
}

static long slice_find2(struct slice s, const char *two)
{
	size_t i;
	if (s.n < 2) return -1;
	for (i = 0; i + 1 < s.n; i++)
		if (s.p[i] == two[0] && s.p[i + 1] == two[1]) return (long)i;
	return -1;
}

static int popcount64(uint64_t v)
{
	int n = 0;
	while (v) { n += (int)(v & 1); v >>= 1; }
	return n;
}

int la_spec_channel_bit(const char *name)
{
	struct slice s = trim(name, strlen(name));
	char pod;
	long idx;
	size_t i;

	if (slice_ieq(s, "ACLK")) return 0;
	if (slice_ieq(s, "BCLK")) return 1;
	if (s.n < 2) return -1;
	pod = (char)toupper((unsigned char)s.p[0]);
	if (pod != 'A' && pod != 'B') return -1;
	idx = 0;
	for (i = 1; i < s.n; i++) {
		if (!isdigit((unsigned char)s.p[i])) return -1;
		idx = idx * 10 + (s.p[i] - '0');
		if (idx > 99) return -1;
	}
	if (s.n == 1 || idx < 0 || idx > 15) return -1;
	return (int)(2 * idx + (pod == 'A' ? 2 : 3));
}

const char *la_spec_bit_channel(int bit, char *buf, size_t buflen)
{
	if (bit == 0) { snprintf(buf, buflen, "ACLK"); return buf; }
	if (bit == 1) { snprintf(buf, buflen, "BCLK"); return buf; }
	snprintf(buf, buflen, "%c%d", (bit % 2 == 0) ? 'A' : 'B', (bit - 2) / 2);
	return buf;
}

/* slice -> channel bit, -1 if not a channel */
static int chan_of(struct slice s)
{
	char tmp[16];
	struct slice t = trim(s.p, s.n);
	if (t.n == 0 || t.n >= sizeof(tmp)) return -1;
	memcpy(tmp, t.p, t.n); tmp[t.n] = 0;
	return la_spec_channel_bit(tmp);
}

/* 0x.. / 0b.. / decimal, matching the Python _VALUE_RE exactly */
static int parse_value(struct slice s, uint64_t *out, char *err, size_t errlen)
{
	struct slice t = trim(s.p, s.n);
	size_t i; uint64_t v = 0; int base = 10, any = 0;

	if (t.n == 0) ERR("not a number: ''");
	if (t.n > 2 && t.p[0] == '0' && (t.p[1] == 'x' || t.p[1] == 'X')) { base = 16; i = 2; }
	else if (t.n > 2 && t.p[0] == '0' && (t.p[1] == 'b' || t.p[1] == 'B')) { base = 2; i = 2; }
	else i = 0;

	for (; i < t.n; i++) {
		int d;
		char c = t.p[i];
		if (isdigit((unsigned char)c)) d = c - '0';
		else if (base == 16 && isxdigit((unsigned char)c))
			d = tolower((unsigned char)c) - 'a' + 10;
		else ERR("not a number: '%.*s'", (int)t.n, t.p);
		if (d >= base) ERR("not a number: '%.*s'", (int)t.n, t.p);
		if (v > (UINT64_MAX - (uint64_t)d) / (uint64_t)base)
			ERR("number out of range: '%.*s'", (int)t.n, t.p);
		v = v * (uint64_t)base + (uint64_t)d;
		any = 1;
	}
	if (!any) ERR("not a number: '%.*s'", (int)t.n, t.p);
	*out = v;
	return 0;
}

/*
 * 'A7:A0' | 'A3+A4' | 'A5' -> mask.
 *
 * Value bit 0 is the LOWEST-numbered channel bit in the group, which is
 * what the hardware scatter does. A ':' span of the SAME parity steps by
 * 2 (one pod); mixed parity steps by 1 (interleaved, both pods).
 */
static int parse_group(struct slice text, uint64_t *mask, char *err, size_t errlen)
{
	struct slice t = trim(text.p, text.n);
	uint64_t m = 0;
	long pos;

	if (t.n == 0) ERR("empty channel group");

	if (slice_find(t, '+') >= 0) {
		size_t start = 0, i;
		for (i = 0; i <= t.n; i++) {
			if (i == t.n || t.p[i] == '+') {
				struct slice part = { t.p + start, i - start };
				int b = chan_of(part);
				struct slice q = trim(part.p, part.n);
				if (b < 0) ERR("not a channel: '%.*s'", (int)q.n, q.p);
				if (m & ((uint64_t)1 << b))
					ERR("channel %.*s appears twice in a group", (int)q.n, q.p);
				m |= (uint64_t)1 << b;
				start = i + 1;
			}
		}
	} else if ((pos = slice_find(t, ':')) >= 0 ||
		   (pos = slice_find(t, '-')) >= 0) {
		struct slice a = { t.p, (size_t)pos };
		struct slice b = { t.p + pos + 1, t.n - (size_t)pos - 1 };
		int ba = chan_of(a), bb = chan_of(b), lo, hi, step, x;
		struct slice qa = trim(a.p, a.n), qb = trim(b.p, b.n);
		if (ba < 0) ERR("not a channel: '%.*s'", (int)qa.n, qa.p);
		if (bb < 0) ERR("not a channel: '%.*s'", (int)qb.n, qb.p);
		lo = ba < bb ? ba : bb;
		hi = ba < bb ? bb : ba;
		step = ((ba % 2) == (bb % 2)) ? 2 : 1;
		for (x = lo; x <= hi; x += step)
			m |= (uint64_t)1 << x;
	} else {
		int b = chan_of(t);
		if (b < 0) ERR("not a channel: '%.*s'", (int)t.n, t.p);
		m = (uint64_t)1 << b;
	}
	*mask = m;
	return 0;
}

static int check_fits(uint64_t value, uint64_t mask, const char *what,
		      char *err, size_t errlen)
{
	int width = popcount64(mask);
	if (width < 64 && (value >> width))
		ERR("%s %#llx does not fit a %d-channel group",
		    what, (unsigned long long)value, width);
	return 0;
}

static int parse_edge_or_equal(struct slice t, struct la_term *out,
			       char *err, size_t errlen)
{
	long eq = slice_find(t, '=');
	struct slice lhs, rhs;

	if (eq < 0) ERR("term is missing '=': '%.*s'", (int)t.n, t.p);
	lhs = trim(t.p, (size_t)eq);
	rhs = trim(t.p + eq + 1, t.n - (size_t)eq - 1);

	if (slice_ieq(rhs, "r") || slice_ieq(rhs, "f") || slice_ieq(rhs, "e")) {
		int b;
		if (slice_find(lhs, ':') >= 0 || slice_find(lhs, '+') >= 0)
			ERR("an edge term takes a single channel, not a group: '%.*s'",
			    (int)lhs.n, lhs.p);
		b = chan_of(lhs);
		if (b < 0) ERR("not a channel: '%.*s'", (int)lhs.n, lhs.p);
		out->kind = LA_TERM_EDGE;
		out->chan = b;
		out->slope = slice_ieq(rhs, "r") ? LA_EDGE_RISING
			   : slice_ieq(rhs, "f") ? LA_EDGE_FALLING : LA_EDGE_EITHER;
		return 0;
	}
	out->kind = LA_TERM_EQUAL;
	if (parse_group(lhs, &out->mask, err, errlen)) return -1;
	if (parse_value(rhs, &out->value, err, errlen)) return -1;
	if (check_fits(out->value, out->mask, "value", err, errlen)) return -1;
	return 0;
}

static int parse_range(struct slice t, struct la_term *out, char *err, size_t errlen)
{
	struct slice head = t;
	int mode = LA_RANGE_IN;
	long colon, eq, dots;
	struct slice lhs, rhs, los, his;

	colon = slice_rfind(t, ':');
	if (colon < 0) colon = slice_rfind(t, '-');
	if (colon >= 0) {
		struct slice m = trim(t.p + colon + 1, t.n - (size_t)colon - 1);
		int found = 1;
		if      (slice_ieq(m, "in"))  mode = LA_RANGE_IN;
		else if (slice_ieq(m, "out")) mode = LA_RANGE_OUT;
		else if (slice_ieq(m, "min")) mode = LA_RANGE_MIN;
		else if (slice_ieq(m, "max")) mode = LA_RANGE_MAX;
		else found = 0;
		/* ':' is also the group span separator, so only strip a
		 * trailing token that actually names a mode */
		if (found) { head.p = t.p; head.n = (size_t)colon; }
	}
	eq = slice_find(head, '=');
	if (eq < 0) ERR("range term is missing '=': '%.*s'", (int)t.n, t.p);
	lhs = trim(head.p, (size_t)eq);
	rhs = trim(head.p + eq + 1, head.n - (size_t)eq - 1);

	out->kind = LA_TERM_RANGE;
	out->range_mode = mode;
	if (parse_group(lhs, &out->mask, err, errlen)) return -1;

	dots = slice_find2(rhs, "..");
	if (dots < 0) ERR("range needs 'min..max': '%.*s'", (int)rhs.n, rhs.p);
	los.p = rhs.p; los.n = (size_t)dots;
	his.p = rhs.p + dots + 2; his.n = rhs.n - (size_t)dots - 2;
	if (parse_value(los, &out->vmin, err, errlen)) return -1;
	if (parse_value(his, &out->vmax, err, errlen)) return -1;
	if (check_fits(out->vmin, out->mask, "range minimum", err, errlen)) return -1;
	if (check_fits(out->vmax, out->mask, "range maximum", err, errlen)) return -1;
	if (out->vmin > out->vmax)
		ERR("range minimum %#llx is above maximum %#llx",
		    (unsigned long long)out->vmin, (unsigned long long)out->vmax);
	return 0;
}

static int parse_duration(struct slice t, struct la_term *out, char *err, size_t errlen)
{
	long comma = slice_find(t, ','), eq;
	struct slice cond, dur, lhs, rhs;
	uint64_t n;

	if (comma < 0) ERR("duration needs ',>=N': '%.*s'", (int)t.n, t.p);
	cond.p = t.p; cond.n = (size_t)comma;
	dur = trim(t.p + comma + 1, t.n - (size_t)comma - 1);

	eq = slice_find(cond, '=');
	if (eq < 0) ERR("duration term is missing '=': '%.*s'", (int)t.n, t.p);
	lhs = trim(cond.p, (size_t)eq);
	rhs = trim(cond.p + eq + 1, cond.n - (size_t)eq - 1);

	out->kind = LA_TERM_DURATION;
	if (parse_group(lhs, &out->mask, err, errlen)) return -1;
	if (parse_value(rhs, &out->value, err, errlen)) return -1;
	if (check_fits(out->value, out->mask, "value", err, errlen)) return -1;

	/* an optional 'samples' suffix, as the Python side allows */
	if (dur.n >= 7) {
		struct slice tail = { dur.p + dur.n - 7, 7 };
		if (slice_ieq(tail, "samples")) { dur.n -= 7; dur = trim(dur.p, dur.n); }
	}
	if (!slice_istarts(dur, ">="))
		ERR("duration must be '>=N' -- the counter is early-fire, so "
		    "'shorter than N' cannot be expressed");
	{
		struct slice num = { dur.p + 2, dur.n - 2 };
		if (parse_value(num, &n, err, errlen)) return -1;
	}
	if (n < 1) ERR("duration must be at least 1 sample");
	if (n > 0xFFFFFF) ERR("duration %llu exceeds the 24-bit counter",
			      (unsigned long long)n);
	out->dur_min = (uint32_t)n;
	return 0;
}

static int parse_term(struct slice t, struct la_term *out, char *err, size_t errlen)
{
	struct slice s = trim(t.p, t.n);
	if (s.n == 0) ERR("empty term");
	/*
	 * The prefix may be terminated by ':' OR by whitespace, and a span
	 * by ':' OR '-'. sigrok-cli splits its -c options on ':' - even
	 * inside quotes - so a colon makes "range:A7:A0=.." unreachable from
	 * the command line entirely. The colon forms stay valid because
	 * PulseView's text box has no such problem and the design document
	 * specifies them.
	 */
	if (slice_istarts(s, "range") && s.n > 5 &&
			(s.p[5] == ':' || isspace((unsigned char)s.p[5]))) {
		struct slice r = { s.p + 6, s.n - 6 };
		return parse_range(r, out, err, errlen);
	}
	if (slice_istarts(s, "dur") && s.n > 3 &&
			(s.p[3] == ':' || isspace((unsigned char)s.p[3]))) {
		struct slice d = { s.p + 4, s.n - 4 };
		return parse_duration(d, out, err, errlen);
	}
	return parse_edge_or_equal(s, out, err, errlen);
}

int la_spec_parse(const char *text, struct la_spec *out, char *err, size_t errlen)
{
	struct slice s;
	struct slice parts[LA_SPEC_MAX_TERMS + 2];
	char ops[LA_SPEC_MAX_TERMS + 2];
	unsigned nparts = 0, nops = 0, i;
	size_t start = 0, k;

	if (err && errlen) err[0] = 0;
	memset(out, 0, sizeof(*out));
	out->combine = LA_COMBINE_NONE;

	if (!text) ERR("empty spec");
	s = trim(text, strlen(text));
	if (s.n == 0) ERR("empty spec");

	/* split on & and | - the grammar has no nesting, so a flat scan is
	 * the whole of it */
	for (k = 0; k <= s.n; k++) {
		if (k == s.n || s.p[k] == '&' || s.p[k] == '|') {
			if (nparts >= LA_SPEC_MAX_TERMS + 2)
				ERR("too many terms, but the device has only two "
				    "trigger banks and one term fits in each");
			parts[nparts].p = s.p + start;
			parts[nparts].n = k - start;
			nparts++;
			if (k < s.n) {
				if (nops >= LA_SPEC_MAX_TERMS + 2)
					ERR("too many operators");
				ops[nops++] = s.p[k];
			}
			start = k + 1;
		}
	}
	if (nparts > LA_SPEC_MAX_TERMS)
		ERR("%u terms, but the device has only two trigger banks and "
		    "one term fits in each", nparts);
	for (i = 1; i < nops; i++)
		if (ops[i] != ops[0]) ERR("cannot mix & and | in one spec");

	for (i = 0; i < nparts; i++)
		if (parse_term(parts[i], &out->terms[i], err, errlen)) return -1;
	out->n_terms = nparts;
	if (nops) out->combine = (ops[0] == '&') ? LA_COMBINE_AND : LA_COMBINE_OR;

	/* validate */
	if (out->n_terms == 2 && out->combine == LA_COMBINE_NONE)
		ERR("two terms need '&' or '|' between them");
	for (i = 0; i < out->n_terms; i++) {
		if (out->terms[i].kind == LA_TERM_EDGE &&
		    out->terms[i].slope == LA_EDGE_EITHER && out->n_terms > 1)
			ERR("an either-edge term uses BOTH banks (slope 2 is broken "
			    "in hardware, so it is synthesised as rising OR falling) "
			    "and cannot be combined with another term");
	}
	return 0;
}

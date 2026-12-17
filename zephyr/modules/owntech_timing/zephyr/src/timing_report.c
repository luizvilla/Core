/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file timing_report.c
 * @brief The timing report's JSON text (see timing_report.h). No printf:
 *        integers only, the same text on the Spin and on the host.
 */

#include <string.h>

#include "owntech_timing.h"
#include "timing_report.h"

/* Keeps the characters of the window [offset, offset + size - 1). */
struct writer {
	char *out;
	uint32_t offset;
	uint32_t size;
	uint32_t pos;
	uint32_t kept;
};

static void put(struct writer *w, char ch)
{
	if (w->pos >= w->offset && w->kept + 1U < w->size) {
		w->out[w->kept++] = ch;
	}
	w->pos++;
}

static void puts_raw(struct writer *w, const char *s)
{
	while (*s) {
		put(w, *s++);
	}
}

/* A JSON string: quotes, backslashes and control characters escaped. */
static void put_string(struct writer *w, const char *s)
{
	static const char hex[] = "0123456789abcdef";

	put(w, '"');
	for (; s && *s; s++) {
		unsigned char ch = (unsigned char)*s;

		if (ch == '"' || ch == '\\') {
			put(w, '\\');
			put(w, (char)ch);
		} else if (ch < 0x20U) {
			puts_raw(w, "\\u00");
			put(w, hex[ch >> 4]);
			put(w, hex[ch & 0xFU]);
		} else {
			put(w, (char)ch);
		}
	}
	put(w, '"');
}

static int format_u64(char *buf, uint64_t v)
{
	char tmp[24];
	int n = 0;

	do {
		tmp[n++] = (char)('0' + (int)(v % 10U));
		v /= 10U;
	} while (v != 0U);
	for (int i = 0; i < n; i++) {
		buf[i] = tmp[n - 1 - i];
	}
	buf[n] = '\0';
	return n;
}

int ot_format_us(char *buf, uint64_t cycles, uint32_t divisor, uint32_t cpu_hz)
{
	if (divisor == 0U || cpu_hz == 0U) {
		cycles = 0U;
		divisor = 1U;
		cpu_hz = 1U;
	}
	/* ns = cycles / divisor * 1e9 / cpu_hz, without overflowing 64 bits
	 * for any sum of 32-bit periods. */
	uint64_t q = cycles / divisor;
	uint64_t r = cycles % divisor;
	uint64_t scaled = q * 1000000000ULL + (r * 1000000000ULL + divisor / 2U) / divisor;
	uint64_t ns = (scaled + cpu_hz / 2U) / cpu_hz;
	int n = format_u64(buf, ns / 1000U);
	uint32_t frac = (uint32_t)(ns % 1000U);

	buf[n++] = '.';
	buf[n++] = (char)('0' + frac / 100U);
	buf[n++] = (char)('0' + (frac / 10U) % 10U);
	buf[n++] = (char)('0' + frac % 10U);
	buf[n] = '\0';
	return n;
}

static void put_us(struct writer *w, uint64_t cycles, uint32_t divisor, uint32_t cpu_hz)
{
	char buf[32];

	ot_format_us(buf, cycles, divisor, cpu_hz);
	puts_raw(w, buf);
}

static void put_uint(struct writer *w, uint64_t v)
{
	char buf[24];

	format_u64(buf, v);
	puts_raw(w, buf);
}

static const char *const group_names[] = {"task_api", "sensors", "user", "pwm"};

static void put_section(struct writer *w, const struct ot_report_in *in, const struct ot_state *s,
			uint32_t id, int *first)
{
	const struct ot_section_stat *st = &s->sec[id];
	uint8_t g = in->ctx->groups[id];

	if (!*first) {
		put(w, ',');
	}
	*first = 0;
	puts_raw(w, "{\"name\":");
	put_string(w, in->ctx->names[id]);
	puts_raw(w, ",\"group\":");
	put_string(w, g < 4U ? group_names[g] : "user");
	puts_raw(w, ",\"mean_us\":");
	put_us(w, st->sum, s->periods, in->cpu_hz);
	puts_raw(w, ",\"worst_us\":");
	put_us(w, st->worst, 1U, in->cpu_hz);
	puts_raw(w, ",\"count\":");
	put_uint(w, st->count);
	put(w, '}');
}

static void put_state(struct writer *w, const struct ot_report_in *in, const struct ot_state *s)
{
	uint32_t sections = in->ctx->sections;
	int first = 1;

	if (sections > OT_MAX_SECTIONS) {
		sections = OT_MAX_SECTIONS;
	}
	put_string(w, s->name);
	puts_raw(w, ":{\"periods\":");
	put_uint(w, s->periods);
	puts_raw(w, ",\"lost\":");
	put_uint(w, s->lost);
	puts_raw(w, ",\"gap_max_us\":");
	put_us(w, s->gap_max, 1U, in->cpu_hz);
	puts_raw(w, ",\"total\":{\"mean_us\":");
	put_us(w, s->total_sum, s->periods, in->cpu_hz);
	puts_raw(w, ",\"worst_us\":");
	put_us(w, s->total_worst, 1U, in->cpu_hz);
	puts_raw(w, "},\"sections\":[");
	for (uint32_t id = 0U; id < OWNTECH_TIMING_PWM; id++) {
		put_section(w, in, s, id, &first);
	}
	for (uint32_t id = OWNTECH_TIMING_FIRST_USER; id < sections; id++) {
		if (s->sec[id].count != 0U) {
			put_section(w, in, s, id, &first);
		}
	}
	put_section(w, in, s, OWNTECH_TIMING_PWM, &first);
	puts_raw(w, "]}");
}

uint32_t ot_report_render(const struct ot_report_in *in, uint32_t offset, char *out, uint32_t size)
{
	struct writer w = {out, offset, size, 0U, 0U};

	puts_raw(&w, "{\"layout\":");
	put_uint(&w, OT_REPORT_LAYOUT);
	puts_raw(&w, ",\"period_us\":");
	put_us(&w, (uint64_t)in->period_ns * in->cpu_hz, 1000000000U, in->cpu_hz);
	puts_raw(&w, ",\"cpu_mhz\":");
	put_uint(&w, (in->cpu_hz + 500000U) / 1000000U);
	puts_raw(&w, ",\"probe_cost_us\":");
	put_us(&w, in->probe_cost_millicycles, 1000U, in->cpu_hz);
	puts_raw(&w, ",\"states\":{");
	for (uint32_t i = 0U; i < in->state_count; i++) {
		if (i) {
			put(&w, ',');
		}
		put_state(&w, in, &in->states[i]);
	}
	puts_raw(&w, "}}");
	if (size) {
		out[w.kept] = '\0';
	}
	return w.pos;
}

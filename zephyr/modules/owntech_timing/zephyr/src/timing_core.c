/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file timing_core.c
 * @brief The timing probes' bookkeeping (see timing_core.h).
 */

#include <string.h>

#include "owntech_timing.h"
#include "timing_core.h"

void ot_init(struct ot_ctx *c)
{
	memset(c, 0, sizeof(*c));
	c->names[OWNTECH_TIMING_SAFETY] = "safety check";
	c->groups[OWNTECH_TIMING_SAFETY] = OT_GROUP_TASK_API;
	c->names[OWNTECH_TIMING_DISPATCH] = "ADC dispatch";
	c->groups[OWNTECH_TIMING_DISPATCH] = OT_GROUP_TASK_API;
	c->names[OWNTECH_TIMING_SENSORS] = "sensor reads";
	c->groups[OWNTECH_TIMING_SENSORS] = OT_GROUP_SENSORS;
	c->names[OWNTECH_TIMING_TASK] = "critical task";
	c->groups[OWNTECH_TIMING_TASK] = OT_GROUP_USER;
	c->names[OWNTECH_TIMING_PWM] = "PWM writes";
	c->groups[OWNTECH_TIMING_PWM] = OT_GROUP_PWM;
	c->sections = OWNTECH_TIMING_FIRST_USER;
}

uint8_t ot_register(struct ot_ctx *c, const char *name, uint8_t group)
{
	uint32_t id = __atomic_fetch_add(&c->sections, 1U, __ATOMIC_RELAXED);

	if (id >= OT_MAX_SECTIONS) {
		__atomic_store_n(&c->sections, OT_MAX_SECTIONS, __ATOMIC_RELAXED);
		return 0xFF;
	}
	c->groups[id] = group;
	c->names[id] = name;
	return (uint8_t)id;
}

uint8_t ot_enter(struct ot_ctx *c, uint8_t id, uint32_t now)
{
	if (!c->in_run || id >= OT_MAX_SECTIONS || c->depth >= OT_MAX_DEPTH) {
		return 0U;
	}
	if (c->depth > 0U && c->frame[c->depth - 1U].id == id) {
		return 0U;
	}
	struct ot_frame *f = &c->frame[c->depth++];

	f->id = id;
	f->inner = 0U;
	f->start = now;
	return 1U;
}

void ot_exit(struct ot_ctx *c, uint32_t now)
{
	if (c->depth == 0U) {
		return;
	}
	struct ot_frame *f = &c->frame[--c->depth];
	uint32_t whole = now - f->start;
	uint32_t own = whole - f->inner;

	c->period_sum[f->id] += own;
	c->period_count[f->id]++;
	c->touched |= 1UL << f->id;
	if (c->depth > 0U) {
		c->frame[c->depth - 1U].inner += whole;
	}
}

void ot_run_begin(struct ot_ctx *c, uint32_t start)
{
	if (c->armed && !c->measuring) {
		c->measuring = 1U;
	}
	if (c->have_prev && c->measuring) {
		struct ot_state *s = c->target;
		uint32_t gap = start - c->prev_start;
		uint32_t p = c->period_cycles;

		if (gap > s->gap_max) {
			s->gap_max = gap;
		}
		if (p != 0U && gap > p + p / 2U) {
			s->lost += (gap + p / 2U) / p - 1U;
		}
	}
	c->prev_start = start;
	c->have_prev = 1U;
	c->depth = 0U;
	c->in_run = 1U;
}

void ot_run_end(struct ot_ctx *c, uint32_t start, uint32_t end)
{
	/* A frame left open (a probe in a function that never returned to
	 * its block) counts up to here. */
	while (c->depth > 0U) {
		ot_exit(c, end);
	}
	c->in_run = 0U;

	uint32_t touched = c->touched;

	if (c->measuring) {
		struct ot_state *s = c->target;

		for (uint32_t id = 0U; touched != 0U; id++, touched >>= 1) {
			if ((touched & 1U) == 0U) {
				continue;
			}
			struct ot_section_stat *st = &s->sec[id];
			uint32_t v = c->period_sum[id];

			st->sum += v;
			if (v > st->worst) {
				st->worst = v;
			}
			st->count += c->period_count[id];
		}
		uint32_t d = end - start;

		s->total_sum += d;
		if (d > s->total_worst) {
			s->total_worst = d;
		}
		if (++s->periods >= c->want) {
			c->measuring = 0U;
			c->armed = 0U;
			c->finished = 1U;
		}
		touched = c->touched;
	}
	for (uint32_t id = 0U; touched != 0U; id++, touched >>= 1) {
		if (touched & 1U) {
			c->period_sum[id] = 0U;
			c->period_count[id] = 0U;
		}
	}
	c->touched = 0U;
}

void ot_arm(struct ot_ctx *c, struct ot_state *target, uint32_t periods)
{
	char name[OT_STATE_NAME];

	memcpy(name, target->name, sizeof(name));
	memset(target, 0, sizeof(*target));
	memcpy(target->name, name, sizeof(name));
	c->target = target;
	c->want = periods ? periods : 1U;
	c->finished = 0U;
	__asm__ volatile("" ::: "memory");
	c->armed = 1U;
}

/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file load_window.c
 * @brief The load arithmetic, without hardware access (host-tested by
 *        tests/l0/timing_report).
 */

#include <string.h>

#include "owntech_load.h"

void owntech_load_reset(struct owntech_load *l, uint32_t period_cycles)
{
	memset(l, 0, sizeof(*l));
	l->period_cycles = period_cycles;
}

/* Runs in the critical task: a few loads, stores and compares. */
void owntech_load_record(struct owntech_load *l, uint32_t start, uint32_t end)
{
	struct owntech_load_window *w = &l->window[l->active & 1U];

	if (l->have_prev) {
		uint32_t gap = start - l->prev_start;
		uint32_t p = l->period_cycles;

		if (gap > w->gap_max) {
			w->gap_max = gap;
		}
		/* A run that comes more than a period and a half after the
		 * previous one: the periods in between had no run. */
		if (p != 0U && gap > p + p / 2U) {
			l->lost += (gap + p / 2U) / p - 1U;
		}
	}
	l->prev_start = start;
	l->have_prev = 1U;

	uint32_t d = end - start;

	if (d > w->max) {
		w->max = d;
	}
	w->sum += d;
	w->runs++;
}

/* Runs in a thread, which the critical task may interrupt anywhere: the
 * window left behind is complete once `active` has changed. */
void owntech_load_take(struct owntech_load *l, struct owntech_load_snapshot *s)
{
	uint32_t old = l->active & 1U;
	struct owntech_load_window *next = &l->window[old ^ 1U];

	memset(next, 0, sizeof(*next));
	__asm__ volatile("" ::: "memory");
	l->active = old ^ 1U;
	__asm__ volatile("" ::: "memory");

	const struct owntech_load_window *w = &l->window[old];

	s->runs = w->runs;
	s->max = w->max;
	s->mean = w->runs ? (uint32_t)((w->sum + w->runs / 2U) / w->runs) : 0U;
	s->gap_max = w->gap_max;
	s->lost = l->lost;
	s->period_cycles = l->period_cycles;
}

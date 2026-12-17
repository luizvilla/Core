/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file owntech_timing.c
 * @brief The timing probes on the Spin (TIMING image only): the probe
 *        functions, the critical task's hooks and the probe cost.
 */

#include <zephyr/kernel.h>

#include "owntech_load.h"
#include "owntech_timing.h"
#include "owntech_timing_internal.h"
#include "timing_core.h"

struct ot_ctx owntech_timing_ctx;

static int timing_init(void)
{
	ot_init(&owntech_timing_ctx);
	owntech_cycles_enable();
	return 0;
}
SYS_INIT(timing_init, PRE_KERNEL_1, 0);

uint8_t owntech_timing_enter(uint8_t section)
{
	return ot_enter(&owntech_timing_ctx, section, OWNTECH_CYCLES());
}

uint8_t owntech_timing_enter_named(struct owntech_timing_section *section)
{
	struct ot_ctx *c = &owntech_timing_ctx;

	if (!c->in_run) {
		return 0U;
	}
	if (section->id == 0U) {
		/* First run: registered from the critical task only, so in the
		 * order the sections first run. A full table gives 0xFF: the
		 * section then counts as the code around it. */
		section->id = ot_register(c, section->name, OT_GROUP_USER);
	}
	return ot_enter(c, section->id, OWNTECH_CYCLES());
}

void owntech_timing_exit(void)
{
	ot_exit(&owntech_timing_ctx, OWNTECH_CYCLES());
}

void owntech_timing_cleanup(uint8_t *opened)
{
	if (*opened) {
		owntech_timing_exit();
	}
}

void owntech_timing_task_started(uint32_t period_ns)
{
	uint64_t cycles = ((uint64_t)period_ns * owntech_load_cpu_hz() + 500000000ULL) / 1000000000ULL;

	owntech_timing_ctx.period_cycles = (uint32_t)cycles;
	owntech_timing_ctx.have_prev = 0U;
}

void owntech_timing_run_begin(uint32_t start)
{
	ot_run_begin(&owntech_timing_ctx, start);
}

void owntech_timing_run_end(uint32_t start, uint32_t end)
{
	ot_run_end(&owntech_timing_ctx, start, end);
}

/* The cost of one probe, open and close, through the same functions as a
 * probe in the critical task, on a context of its own. The best of several
 * tries: the critical task interrupts some of them. */
uint32_t owntech_timing_probe_cost_millicycles(void)
{
	static struct ot_ctx scratch;
	const uint32_t pairs = 32U;
	uint32_t best = UINT32_MAX;

	ot_init(&scratch);
	scratch.in_run = 1U;
	for (int t = 0; t < 16; t++) {
		uint32_t c0 = OWNTECH_CYCLES();

		for (uint32_t i = 0U; i < pairs; i++) {
			ot_enter(&scratch, OWNTECH_TIMING_SAFETY, OWNTECH_CYCLES());
			ot_exit(&scratch, OWNTECH_CYCLES());
		}
		uint32_t d = OWNTECH_CYCLES() - c0;

		if (d < best) {
			best = d;
		}
	}
	return (uint32_t)(((uint64_t)best * 1000U) / pairs);
}

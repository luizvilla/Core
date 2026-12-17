/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file timing_report.h
 * @brief The timing report as JSON text (layout 1), rendered on demand:
 *        a reader asks for the characters from an offset, and the
 *        renderer keeps only those. No buffer holds the whole report.
 *
 * @code
 * {"layout":1,"period_us":100.000,"cpu_mhz":170,"probe_cost_us":0.071,
 *  "states":{"idle":{"periods":10000,"lost":0,"gap_max_us":100.012,
 *    "total":{"mean_us":21.402,"worst_us":24.118},
 *    "sections":[{"name":"safety check","group":"task_api","mean_us":3.120,"worst_us":3.300,"count":20000},
 *                ...]}}}
 * @endcode
 *
 * Times in microseconds with three decimals. Per section: mean_us is its
 * time per period averaged over the periods, worst_us its worst period,
 * count the times it ran (frames). Sections in bar order: safety check,
 * ADC dispatch, sensor reads, critical task, the OWN_TIMING sections that
 * ran in this state (in order of first run), PWM writes. The five
 * built-in ones are always there, with count 0 when they did not run.
 */

#ifndef OWNTECH_TIMING_REPORT_H_
#define OWNTECH_TIMING_REPORT_H_

#include <stdint.h>

#include "timing_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OT_REPORT_LAYOUT 1U

struct ot_report_in {
	const struct ot_ctx *ctx;            /**< section names and groups */
	const struct ot_state *states;
	uint32_t state_count;
	uint32_t period_ns;                  /**< the critical task's period */
	uint32_t cpu_hz;
	uint32_t probe_cost_millicycles;     /**< one probe (open and close), cycles x 1000 */
};

/**
 * @brief Renders the report, keeping the characters [offset, offset + size - 1).
 * @param out   receives them, NUL-terminated (may be NULL with size 0)
 * @return the whole report's length
 */
uint32_t ot_report_render(const struct ot_report_in *in, uint32_t offset, char *out, uint32_t size);

/**
 * @brief Writes cycles / divisor as microseconds with three decimals,
 *        rounded to the nearest nanosecond ("12.345"). @return its length.
 */
int ot_format_us(char *buf, uint64_t cycles, uint32_t divisor, uint32_t cpu_hz);

#ifdef __cplusplus
}
#endif

#endif /* OWNTECH_TIMING_REPORT_H_ */

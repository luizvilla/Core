/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file timing_core.h
 * @brief The timing probes' bookkeeping, without hardware access: the
 *        firmware passes the cycle counter in, the host tests a fake one
 *        (tests/l0/timing_report).
 *
 * Frames nest: a probe that opens inside another one pauses it. On close, a
 * frame adds its own time (its whole time minus its inner frames') to its
 * section for this period, and its whole time to its parent's inner time.
 * So the sections never overlap, and with the gaps between the probes they
 * add up to the run.
 *
 * Per period, each section sums its frames. A measurement keeps, per
 * section, the sum over the periods, the worst period and the frames'
 * count. A frame of the section already open on top (a probed call inside
 * another probed call of the same section) opens nothing.
 */

#ifndef OWNTECH_TIMING_CORE_H_
#define OWNTECH_TIMING_CORE_H_

#include <stdint.h>

#ifndef CONFIG_OWNTECH_TIMING_MAX_SECTIONS
#define CONFIG_OWNTECH_TIMING_MAX_SECTIONS 16
#endif
#ifndef CONFIG_OWNTECH_TIMING_MAX_STATES
#define CONFIG_OWNTECH_TIMING_MAX_STATES 6
#endif

#define OT_MAX_SECTIONS CONFIG_OWNTECH_TIMING_MAX_SECTIONS
#define OT_MAX_STATES CONFIG_OWNTECH_TIMING_MAX_STATES
#define OT_MAX_DEPTH 8
#define OT_STATE_NAME 32

#ifdef __cplusplus
extern "C" {
#endif

/** Groups of the report, by section. */
enum ot_group { OT_GROUP_TASK_API = 0, OT_GROUP_SENSORS, OT_GROUP_USER, OT_GROUP_PWM };

struct ot_section_stat {
	uint64_t sum;     /**< cycles over the measured periods */
	uint32_t worst;   /**< worst period, cycles */
	uint32_t count;   /**< frames */
};

/** One measured state of the firmware. */
struct ot_state {
	char name[OT_STATE_NAME];
	uint32_t periods;        /**< measured */
	uint32_t lost;           /**< periods with no run */
	uint32_t gap_max;        /**< cycles between two run starts */
	uint64_t total_sum;      /**< cycles of the runs */
	uint32_t total_worst;
	struct ot_section_stat sec[OT_MAX_SECTIONS];
};

struct ot_frame {
	uint32_t start;
	uint32_t inner;
	uint8_t id;
};

struct ot_ctx {
	/* Sections: the five built-in ones, then OWN_TIMING's in order of first run. */
	const char *names[OT_MAX_SECTIONS];
	uint8_t groups[OT_MAX_SECTIONS];
	volatile uint32_t sections;

	/* The run in progress */
	uint8_t in_run;
	uint8_t depth;
	struct ot_frame frame[OT_MAX_DEPTH];
	uint32_t period_sum[OT_MAX_SECTIONS];
	uint32_t period_count[OT_MAX_SECTIONS];
	uint32_t touched;

	/* Between runs */
	uint32_t period_cycles;
	uint32_t prev_start;
	uint8_t have_prev;

	/* The measurement: armed by a thread, run by the critical task */
	struct ot_state *target;
	uint32_t want;
	volatile uint8_t armed;
	volatile uint8_t measuring;
	volatile uint8_t finished;
};

/** @brief Empty context with the five built-in sections. */
void ot_init(struct ot_ctx *c);

/** @return the section's id, or 0xFF when the table is full. Safe from any context. */
uint8_t ot_register(struct ot_ctx *c, const char *name, uint8_t group);

uint8_t ot_enter(struct ot_ctx *c, uint8_t id, uint32_t now);
void ot_exit(struct ot_ctx *c, uint32_t now);

/** @brief A run of the critical task starts (gap, lost periods, start of a measurement). */
void ot_run_begin(struct ot_ctx *c, uint32_t start);
/** @brief The run ends: the period's sums go into the measurement, if one runs. */
void ot_run_end(struct ot_ctx *c, uint32_t start, uint32_t end);

/** @brief From a thread: measure `periods` runs into `target` (cleared here). */
void ot_arm(struct ot_ctx *c, struct ot_state *target, uint32_t periods);

#ifdef __cplusplus
}
#endif

#endif /* OWNTECH_TIMING_CORE_H_ */

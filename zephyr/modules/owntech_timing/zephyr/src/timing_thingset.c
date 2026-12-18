/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file timing_thingset.c
 * @brief The timing report over ThingSet (TIMING image only).
 *
 *   =Timing {"wStateName":"idle","wPeriods":10000}
 *   !Timing/xMeasure                 0 measuring; -1 a measurement runs; -2 no critical task
 *                                    runs; -3 no room for another state
 *   ?Timing/rStatus                  "idle" | "measuring" | "done"
 *   =Timing {"wReportOffset":0}  then ?Timing/rReportChunk   200 characters from the offset
 *   ?Timing/rReportLength
 *
 * The host first writes the application's own objects to put the firmware
 * in a state, names it in wStateName and calls xMeasure: the next wPeriods
 * runs of the critical task are measured into that state (a state measured
 * again is replaced). Further states add to the report. With wStateName
 * empty, xMeasure clears every state.
 *
 * The report is served only when no measurement runs: while "measuring",
 * rReportChunk is empty and rReportLength is 0. Reading never disturbs a
 * measurement; the report is rendered from the results on each read
 * (timing_report.c), so no buffer holds it whole.
 *
 * Ids 0x8200-0x8208, in the range the data_objects.yaml generator
 * reserves for Core.
 */

#include <string.h>

#include <thingset.h>
#include <thingset/sdk.h>

#include "owntech_load.h"
#include "owntech_timing_internal.h"
#include "timing_core.h"
#include "timing_report.h"

#define ID_TIMING             0x8200
#define ID_TIMING_LAYOUT      0x8201
#define ID_TIMING_STATUS      0x8202
#define ID_TIMING_STATE_NAME  0x8203
#define ID_TIMING_PERIODS     0x8204
#define ID_TIMING_MEASURE     0x8205
#define ID_TIMING_OFFSET      0x8206
#define ID_TIMING_CHUNK       0x8207
#define ID_TIMING_LENGTH      0x8208

#define CHUNK 200U

extern struct ot_ctx owntech_timing_ctx;

static uint32_t layout = OT_REPORT_LAYOUT;
static char status[12] = "idle";
static char state_name[OT_STATE_NAME] = "";
static uint32_t periods = 10000U;
static uint32_t report_offset;
static char report_chunk[CHUNK + 1U];
static uint32_t report_length;

static struct ot_state states[OT_MAX_STATES];
static uint32_t state_count;
static uint32_t period_ns;
static uint32_t probe_cost;

static void refresh(void)
{
	struct ot_ctx *c = &owntech_timing_ctx;

	if (c->armed || c->measuring) {
		strcpy(status, "measuring");
		report_chunk[0] = '\0';
		report_length = 0U;
		return;
	}
	strcpy(status, state_count ? "done" : "idle");

	struct ot_report_in in = {
		.ctx = c,
		.states = states,
		.state_count = state_count,
		.period_ns = period_ns,
		.cpu_hz = owntech_load_cpu_hz(),
		.probe_cost_millicycles = probe_cost,
	};

	report_length = ot_report_render(&in, report_offset, report_chunk, sizeof(report_chunk));
}

/* ThingSet copies a written string without clearing the rest of the buffer: "RUN" written over "IDLE" read
 * "RUNE". The name is cleared before each write to the group; OwnStudio names a state in the same write as
 * wPeriods, and the name is copied into the state at xMeasure, so a later write (wReportOffset) loses nothing. */
static void timing_group_cb(enum thingset_callback_reason reason)
{
	if (reason == THINGSET_CALLBACK_PRE_READ) {
		refresh();
	} else if (reason == THINGSET_CALLBACK_PRE_WRITE) {
		memset(state_name, 0, sizeof(state_name));
	}
}

static int32_t measure_fn(void)
{
	struct ot_ctx *c = &owntech_timing_ctx;

	if (c->armed || c->measuring) {
		return -1;
	}
	state_name[sizeof(state_name) - 1U] = '\0';
	if (state_name[0] == '\0') {
		state_count = 0U;
		memset(states, 0, sizeof(states));
		refresh();
		return 0;
	}
	if (!owntech_timing_task_running()) {
		return -2;
	}

	uint32_t i;

	for (i = 0U; i < state_count; i++) {
		if (strcmp(states[i].name, state_name) == 0) {
			break;
		}
	}
	if (i == state_count) {
		if (state_count >= OT_MAX_STATES) {
			return -3;
		}
		state_count++;
	}
	memcpy(states[i].name, state_name, sizeof(state_name));
	period_ns = owntech_timing_task_period_ns();
	probe_cost = owntech_timing_probe_cost_millicycles();
	ot_arm(c, &states[i], periods);
	refresh();
	return 0;
}

THINGSET_ADD_GROUP(TS_ID_ROOT, ID_TIMING, "Timing", &timing_group_cb);
THINGSET_ADD_ITEM_UINT32(ID_TIMING, ID_TIMING_LAYOUT, "rLayout", &layout, THINGSET_ANY_R, 0);
THINGSET_ADD_ITEM_STRING(ID_TIMING, ID_TIMING_STATUS, "rStatus", status, sizeof(status), THINGSET_ANY_R, 0);
THINGSET_ADD_ITEM_STRING(ID_TIMING, ID_TIMING_STATE_NAME, "wStateName", state_name, sizeof(state_name),
			 THINGSET_ANY_RW, 0);
THINGSET_ADD_ITEM_UINT32(ID_TIMING, ID_TIMING_PERIODS, "wPeriods", &periods, THINGSET_ANY_RW, 0);
THINGSET_ADD_FN_INT32(ID_TIMING, ID_TIMING_MEASURE, "xMeasure", &measure_fn, THINGSET_ANY_RW);
THINGSET_ADD_ITEM_UINT32(ID_TIMING, ID_TIMING_OFFSET, "wReportOffset", &report_offset, THINGSET_ANY_RW, 0);
THINGSET_ADD_ITEM_STRING(ID_TIMING, ID_TIMING_CHUNK, "rReportChunk", report_chunk, sizeof(report_chunk),
			 THINGSET_ANY_R, 0);
THINGSET_ADD_ITEM_UINT32(ID_TIMING, ID_TIMING_LENGTH, "rReportLength", &report_length, THINGSET_ANY_R, 0);

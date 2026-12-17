/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file test_timing_report.cpp
 * @brief L0-TLG: the load window, the timing probes' bookkeeping, OWN_TIMING
 *        and the timing report's JSON and chunks, on the host with a fake
 *        cycle counter (zephyr/modules/owntech_timing).
 *
 * Built with CONFIG_OWNTECH_TIMING_IMAGE, as the TIMING image; the probe
 * functions are the firmware's, with the counter replaced by fake_cycles.
 */

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "check.h"
#include "owntech_load.h"
#include "owntech_timing.h"
#include "timing_core.h"
#include "timing_report.h"

/* The firmware's probe functions (owntech_timing.c), on a fake counter. */
static uint32_t fake_cycles;
static ot_ctx ctx;

extern "C" uint8_t owntech_timing_enter(uint8_t section) { return ot_enter(&ctx, section, fake_cycles); }
extern "C" uint8_t owntech_timing_enter_named(owntech_timing_section *s)
{
    if (!ctx.in_run) return 0;
    if (s->id == 0) s->id = ot_register(&ctx, s->name, OT_GROUP_USER);
    return ot_enter(&ctx, s->id, fake_cycles);
}
extern "C" void owntech_timing_exit(void) { ot_exit(&ctx, fake_cycles); }
extern "C" void owntech_timing_cleanup(uint8_t *o) { if (*o) owntech_timing_exit(); }

/* A critical-task run as the task API makes it, cycles advanced by hand:
 * safety 10, dispatch 20, then the task: 5, a section "law" (7 of its own,
 * with 4 of sensor reads and 3 of PWM writes inside it), 6 more. */
static void run(uint32_t start, uint32_t extra_law)
{
    fake_cycles = start;
    ot_run_begin(&ctx, start);
    {
        OWNTECH_TIMING_PROBE(OWNTECH_TIMING_SAFETY);
        fake_cycles += 10;
    }
    {
        OWNTECH_TIMING_PROBE(OWNTECH_TIMING_DISPATCH);
        fake_cycles += 20;
    }
    {
        OWNTECH_TIMING_PROBE(OWNTECH_TIMING_TASK);
        fake_cycles += 5;
        {
            OWN_TIMING("law");
            fake_cycles += 3;
            {
                OWNTECH_TIMING_PROBE(OWNTECH_TIMING_SENSORS);
                fake_cycles += 2;
                {
                    OWNTECH_TIMING_PROBE(OWNTECH_TIMING_SENSORS);  /* nested, same section: no frame */
                    fake_cycles += 2;
                }
            }
            fake_cycles += 4 + extra_law;
            {
                OWNTECH_TIMING_PROBE(OWNTECH_TIMING_PWM);
                fake_cycles += 3;
            }
        }
        fake_cycles += 6;
    }
    fake_cycles += 1;  /* not probed */
    ot_run_end(&ctx, start, fake_cycles);
}

static std::string render_all(const ot_report_in &in)
{
    uint32_t len = ot_report_render(&in, 0, nullptr, 0);
    std::string s(len + 1, '\0');
    ot_report_render(&in, 0, &s[0], len + 1);
    s.resize(len);
    return s;
}

int main()
{
    {
        tc::Criterion c("L0-TLG-01", "load window: worst, mean and longest gap since the last read, lost periods counted");
        owntech_load l;
        owntech_load_reset(&l, 100);
        owntech_load_record(&l, 1000, 1030);
        owntech_load_record(&l, 1100, 1150);
        owntech_load_record(&l, 1200, 1210);
        struct owntech_load_snapshot s;
        owntech_load_take(&l, &s);
        c.check("3 runs", s.runs == 3);
        c.check("worst 50", s.max == 50);
        c.check("mean 30", s.mean == 30);
        c.check("gap 100", s.gap_max == 100);
        c.check("no period lost", s.lost == 0);
        owntech_load_record(&l, 1430, 1440);   /* 230 after: one period lost */
        owntech_load_record(&l, 1730, 1735);   /* 300 after: two lost */
        owntech_load_take(&l, &s);
        c.check("new window: 2 runs", s.runs == 2);
        c.check("new window: worst 10", s.max == 10);
        c.check("gap 300", s.gap_max == 300);
        c.check("3 lost in all", s.lost == 3);
        owntech_load_take(&l, &s);
        c.check("empty window reads 0", s.runs == 0 && s.max == 0 && s.mean == 0 && s.gap_max == 0);
        c.check("lost stays cumulative", s.lost == 3);
        owntech_load_record(&l, 0xFFFFFFF0U, 0x00000010U);  /* the counter wraps during the run */
        owntech_load_take(&l, &s);
        c.check("counter wrap: a run of 32 cycles reads 32", s.max == 32U);
    }

    ot_init(&ctx);
    ot_state st[2] = {};
    std::strcpy(st[0].name, "idle");
    std::strcpy(st[1].name, "power \"on\"");
    ctx.period_cycles = 1000;
    {
        tc::Criterion c("L0-TLG-02", "probes: own time per section, nested probes subtracted, nothing outside a run");
        fake_cycles = 0;
        c.check("outside a run, a probe opens nothing", owntech_timing_enter(OWNTECH_TIMING_SAFETY) == 0);
        ot_arm(&ctx, &st[0], 3);
        run(0, 0);
        run(1000, 0);
        run(2000, 10);
        c.check("finished after 3 periods", ctx.finished == 1 && ctx.armed == 0 && ctx.measuring == 0);
        const ot_state &s = st[0];
        c.check("3 periods", s.periods == 3);
        c.check("safety 10 per period", s.sec[OWNTECH_TIMING_SAFETY].sum == 30 && s.sec[OWNTECH_TIMING_SAFETY].worst == 10);
        c.check("dispatch 20", s.sec[OWNTECH_TIMING_DISPATCH].sum == 60);
        c.check("sensors 4, one frame per period", s.sec[OWNTECH_TIMING_SENSORS].sum == 12 && s.sec[OWNTECH_TIMING_SENSORS].count == 3);
        c.check("PWM 3", s.sec[OWNTECH_TIMING_PWM].sum == 9);
        c.check("task 11 of its own", s.sec[OWNTECH_TIMING_TASK].sum == 33);
        c.check("one user section registered", ctx.sections == OWNTECH_TIMING_FIRST_USER + 1);
        const ot_section_stat &law = s.sec[OWNTECH_TIMING_FIRST_USER];
        c.check("law: 7, 7, 17", law.sum == 31 && law.worst == 17 && law.count == 3);
        uint64_t parts = 0;
        for (unsigned i = 0; i < OT_MAX_SECTIONS; i++) parts += s.sec[i].sum;
        c.check("sections + not probed = total", s.total_sum == parts + 3 && s.total_worst == 66);
        c.check("gap 1000, nothing lost", s.gap_max == 1000 && s.lost == 0);
        run(3000, 0);
        c.check("after the end, the state does not change", st[0].periods == 3 && st[0].sec[0].sum == 30);
    }
    {
        tc::Criterion c("L0-TLG-03", "a second state: lost periods and its own sums; the first state kept");
        ot_arm(&ctx, &st[1], 2);
        run(4000, 0);
        run(6500, 0);   /* 2500 after: 2 periods lost (gap rounds to 3 periods) */
        c.check("2 periods", st[1].periods == 2);
        c.check("lost 2", st[1].lost == 2);
        c.check("gap 2500", st[1].gap_max == 2500);
        c.check("first state unchanged", st[0].periods == 3);
    }
    {
        tc::Criterion c("L0-TLG-04", "report: layout 1 JSON with every key; the chunks put together give it back");
        ot_report_in in = {&ctx, st, 2, 100000, 170000000, 12345};
        std::string all = render_all(in);
        std::FILE *f = std::fopen(getenv("TLG_JSON") ? getenv("TLG_JSON") : "/dev/null", "w");
        if (f) { std::fputs(all.c_str(), f); std::fclose(f); }
        c.check("starts {\"layout\":1,\"period_us\":100.000,\"cpu_mhz\":170,\"probe_cost_us\":0.073",
                all.rfind("{\"layout\":1,\"period_us\":100.000,\"cpu_mhz\":170,\"probe_cost_us\":0.073,\"states\":{", 0) == 0);
        c.check("state idle", all.find("\"idle\":{\"periods\":3,\"lost\":0,\"gap_max_us\":5.882,") != std::string::npos);
        c.check("total of idle: 178/3 cycles, worst 66", all.find("\"total\":{\"mean_us\":0.349,\"worst_us\":0.388}") != std::string::npos);
        c.check("safety first", all.find("\"sections\":[{\"name\":\"safety check\",\"group\":\"task_api\",\"mean_us\":0.059,\"worst_us\":0.059,\"count\":3}") != std::string::npos);
        c.check("user section, group user", all.find("{\"name\":\"law\",\"group\":\"user\",") != std::string::npos);
        c.check("PWM last", all.find("{\"name\":\"PWM writes\",\"group\":\"pwm\",") != std::string::npos
                             && all.find("]}", all.find("PWM writes")) != std::string::npos);
        c.check("state name escaped", all.find("\"power \\\"on\\\"\":{") != std::string::npos);
        c.check("ends }}", all.size() > 2 && all.compare(all.size() - 2, 2, "}}") == 0);
        std::string joined;
        char chunk[201];
        uint32_t off = 0, len = 0, reads = 0;
        do {
            len = ot_report_render(&in, off, chunk, sizeof chunk);
            joined += chunk;
            off += (uint32_t)std::strlen(chunk);
            reads++;
        } while (std::strlen(chunk) != 0 && reads < 1000);
        c.check("chunks of 200 give the report", joined == all);
        c.check("length is the report's", len == all.size());
        c.check("chunk past the end is empty", ot_report_render(&in, len + 5, chunk, sizeof chunk) == len && chunk[0] == 0);
        bool every = true;
        for (uint32_t o = 0; o < len; o += 37) {
            ot_report_render(&in, o, chunk, sizeof chunk);
            every &= all.compare(o, std::strlen(chunk), chunk) == 0 && std::strlen(chunk) == std::min<size_t>(200, len - o);
        }
        c.check("any offset gives the right 200 characters", every);
        std::printf("# report: %u characters, 2 states, %u chunks\n", (unsigned)len, (unsigned)reads - 1);
    }
    {
        tc::Criterion c("L0-TLG-05", "microseconds: cycles at 170 MHz, three decimals, rounded, no overflow");
        char b[40];
        ot_format_us(b, 170, 1, 170000000); c.check("170 cycles = 1.000", std::string(b) == "1.000");
        ot_format_us(b, 1, 1, 170000000); c.check("1 cycle = 0.006", std::string(b) == "0.006");
        ot_format_us(b, 17000, 1, 170000000); c.check("17000 = 100.000", std::string(b) == "100.000");
        ot_format_us(b, 425, 1000, 170000000); c.check("0.425 cycle = 0.003", std::string(b) == "0.003");
        ot_format_us(b, 17000ULL * 4000000000ULL, 4000000000U, 170000000); c.check("mean over 4e9 periods", std::string(b) == "100.000");
        ot_format_us(b, 5, 0, 170000000); c.check("no period: 0.000", std::string(b) == "0.000");
    }
    return tc::finish();
}

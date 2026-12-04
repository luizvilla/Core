/*
 * SPDX-License-Identifier: LGPL-2.1
 *
 * @file test_smoke.cpp
 * @brief L0-SMK: proves the test chain works (check.h, l0_build.sh, run_all.sh,
 *        make_record.py, review page, control center). Copy it to start a new
 *        L0 test; it tests no firmware code.
 */
#include <cmath>

#include "check.h"

int main()
{
    {
        tc::Criterion c("L0-SMK-01", "A host test reports its verdicts through the campaign chain");
        c.check(".a boolean check", true);
        c.near(".b value within tolerance", std::sqrt(2.0), 1.41421356, 1e-6);
        c.range(".c value within range", 0.5, 0.0, 1.0);
    }
    return tc::finish();
}

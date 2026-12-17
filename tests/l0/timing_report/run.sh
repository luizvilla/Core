#!/usr/bin/env bash
## SPDX-License-Identifier: LGPL-2.1
## Copyright (c) 2026-present LAAS-CNRS
##
## @file run.sh
## @brief L0-TLG: the load window, the timing probes, OWN_TIMING and the timing report (owntech_timing module).
##        No hardware.
##
## Builds test_timing_report.cpp with the module's pure C files on the host, as the TIMING image
## (CONFIG_OWNTECH_TIMING_IMAGE), and runs it. Then: the report parses as JSON (L0-TLG-06), and a file using
## OWN_TIMING built without CONFIG_OWNTECH_TIMING_IMAGE references no probe (L0-TLG-07).
## Standalone (--run outside a campaign), it writes a campaign of its own.
## @return 0 when every criterion passes.
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
if [ -z "${CORE_TEST_OUT:-}" ]; then
    sha=$(git -C "$repo" rev-parse --short=7 HEAD)
    [ -z "$(git -C "$repo" status --porcelain --untracked-files=no)" ] || sha="$sha-dirty"
    mkdir -p "$repo/tests/out"
    campaign=$(mktemp -d "$repo/tests/out/$(date +%F)_${sha}_$(date +%H%M%S)_XXXXXX")
    CORE_TEST_OUT="$campaign" bash "$0" "$@" 2>&1 | tee "$campaign/l0_timing_report.log"
    rc=${PIPESTATUS[0]}
    python3 "$repo/tests/common/make_record.py" --out "$campaign" --levels L0 "$campaign/l0_timing_report.log" >/dev/null
    py=python3; [ -x "$repo/.venv/bin/python" ] && py="$repo/.venv/bin/python"
    "$py" "$repo/tests/common/review_report.py" "$campaign"
    python3 "$repo/tests/common/control_center.py" --out "$repo/tests/out"
    exit "$rc"
fi
mod="$repo/zephyr/modules/owntech_timing/zephyr"
build="$CORE_TEST_OUT/l0_tlg"
mkdir -p "$build"
flags=(-Wall -Wextra -Werror -DCONFIG_OWNTECH_TIMING_IMAGE=1 -I"$mod/public_api" -I"$mod/src")
for f in load_window timing_core timing_report; do
    cc -std=c11 "${flags[@]}" -c "$mod/src/$f.c" -o "$build/$f.o" || exit 1
done
c++ -std=c++17 "${flags[@]}" -I"$repo/tests/common" "$here/test_timing_report.cpp" \
    "$build/load_window.o" "$build/timing_core.o" "$build/timing_report.o" -o "$build/test_timing_report" || exit 1
TLG_JSON="$build/report.json" "$build/test_timing_report"
rc=$?

if python3 -c 'import json,sys; r=json.load(open(sys.argv[1])); s=r["states"]; assert r["layout"]==1 and len(s)==2; assert all(set(x)=={"name","group","mean_us","worst_us","count"} for v in s.values() for x in v["sections"])' "$build/report.json"; then
    printf '@@\tL0-TLG-06\tPASS\tthe report parses as JSON, layout 1, two states, every section has its five keys\t\t\n'
else
    printf '@@\tL0-TLG-06\tFAIL\tthe report parses as JSON, layout 1, two states, every section has its five keys\t\tparse failed\n'; rc=1
fi

# Normal image: OWN_TIMING compiles to nothing.
printf '#include "owntech_timing.h"\nint f(int x) { OWN_TIMING("law"); return x + 1; }\n' > "$build/normal.cpp"
c++ -std=c++17 -Wall -Wextra -Werror -I"$mod/public_api" -c "$build/normal.cpp" -o "$build/normal.o" || exit 1
printf '#include "owntech_timing.h"\nint g(int x) { OWN_TIMING("law"); return x + 1; }\n' > "$build/normal_c.c"
cc -std=c11 -Wall -Wextra -Werror -I"$mod/public_api" -c "$build/normal_c.c" -o "$build/normal_c.o" || exit 1
printf '#include "owntech_timing.h"\nint h(int x) { OWN_TIMING("law"); return x + 1; }\n' > "$build/timing_c.c"
cc -std=c11 "${flags[@]}" -c "$build/timing_c.c" -o "$build/timing_c.o" || exit 1
refs=$(nm "$build/normal.o" "$build/normal_c.o" | grep -c owntech_timing)
crefs=$(nm -u "$build/timing_c.o" | grep -c 'owntech_timing_\(enter_named\|cleanup\)')
if [ "$refs" = 0 ] && [ "$crefs" = 2 ]; then
    printf '@@\tL0-TLG-07\tPASS\tOWN_TIMING: no symbol outside the TIMING image (C++ and C); in it, the C form opens and closes a frame\t\t\n'
else
    printf '@@\tL0-TLG-07\tFAIL\tOWN_TIMING: no symbol outside the TIMING image (C++ and C); in it, the C form opens and closes a frame\t\tnormal refs %s, C refs %s\n' "$refs" "$crefs"; rc=1
fi
exit $rc

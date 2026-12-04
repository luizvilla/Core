#!/usr/bin/env bash
## SPDX-License-Identifier: LGPL-2.1
## @file run.sh
## @brief L0-SMK: builds and runs the plumbing smoke test on the host.
## @see tests/l0/smoke/README.md
source "$(dirname "$0")/../../common/l0_build.sh"
l0_build test_smoke --strict "$REPO_ROOT/tests/l0/smoke/test_smoke.cpp"
"$L0_BIN/test_smoke"

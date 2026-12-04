#!/usr/bin/env bash
## SPDX-License-Identifier: LGPL-2.1
## @file setup.sh
## @brief Creates .venv (if missing) and installs the packages the review page needs.
## @par Usage
##   bash tests/setup.sh
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
[ -x "$repo/.venv/bin/python" ] || python3 -m venv "$repo/.venv"
"$repo/.venv/bin/pip" install -q -r "$repo/tests/requirements.txt"
echo "OK: $repo/.venv ready for the review page"

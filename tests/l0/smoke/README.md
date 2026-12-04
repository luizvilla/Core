# L0-SMK: plumbing smoke test

Checks that the test chain works end to end. It tests no firmware code: it
builds a host binary with [`check.h`](../../common/check.h), prints `@@` result
lines, and lets `run_all.sh` write the record, the review page and the control
center.

Run: `tests/run_all.sh --l0`.

To start a real L0 test, copy this folder, compile the source under test with
`--strict` (and third-party libraries with `--lib`) in `run.sh`, add the test
to `tests/catalogue.json` and its object code to `object_code()` in
`tests/run_all.sh`.

# Tests

Tests of this Core, using the framework ported from Core2. Every test is defined once in [`catalogue.json`](catalogue.json); results come only from campaigns under `tests/out/`, and `tests/out/control-center.html` shows where the validation stands.

## First time

```bash
bash tests/setup.sh        # .venv with numpy and matplotlib, for the review page
```

## Run

```bash
tests/run_all.sh --l0              # every L0 test on the host (no hardware)
tests/run_all.sh --l0 --target     # also on-target L0 tests: REFLASHES the Spin over the ST-Link
bash tests/common/target_preflight.sh   # what an on-target test needs, and how to fix what is missing
```

Each campaign writes `tests/out/<date>_<sha>_<time>_<id>/` with one log per test script, `record.md` (verdicts), `report.html` (the review page) and updates the control center.

**On-target tests** run on a bare Spin through an ST-Link. They reflash the board: flash env USB again before a bench session.

## Levels

| Level | Where it runs | Folder |
|---|---|---|
| L0 | Host binary, or a bare Spin over SWD | `tests/l0/<name>/run.sh` |
| L1 | Host simulation of the plant (not set up yet) | `tests/l1/run.sh` |
| L2 | The real board on the bench (not set up yet) | `tests/l2/` |

## Layout

| Path | Content |
|---|---|
| [`run_all.sh`](run_all.sh) | Campaign runner: every `tests/l0/*/run.sh`, then record, review page, control center |
| [`common/`](common/README.md) | Check helper, build helper, record writer, review page, control center, catalogue checker, on-target harness and preflight |
| [`firmware/`](firmware/) | Test firmware environments (`pio_tests.ini`, included by `platformio.ini`) and their apps; never for a power board on a bench |
| [`l0/smoke/`](l0/smoke/README.md) | L0-SMK: the test chain itself works (template for new L0 tests) |
| `catalogue.json` | Every test, defined once |
| `setup.sh`, `requirements.txt` | The `.venv` for the review page |
| `out/` | Campaigns and `control-center.html` (git-ignored) |

## Adding a test

1. Add it to `catalogue.json` (tab, criterion, conditions, source, status) and run `python3 tests/common/catalogue.py`.
2. Write it in `tests/l0/<name>/` with a `run.sh` and a `README.md` (copy `l0/smoke/`); add its object code to `object_code()` in `run_all.sh`. Each criterion prints one result line: `@@<TAB>ID<TAB>PASS|FAIL|INFO|BLOCKED<TAB>what<TAB>expected<TAB>measured`.
3. **Results reach the control center only from a campaign under `tests/out/`**: `run_all.sh`, or a `run.sh` that writes a campaign of its own. Never report results into a scratch folder.
4. A test whose result needs its conditions, a snapshot or a figure writes a **test-case folder** the review page recognises. On-target tests write `target_manifest.json`; a new figure kind gets its branch in `common/review_report.py`.
5. **Done means visible**: run it through a campaign, open `tests/out/control-center.html`, check the test shows its newest result and its link opens the rendered report.

## Not ported from Core2

The safety tests and their firmware, the SPOC bench drivers (`spoc/`, `spoc_preflight.sh`), the oscilloscope drivers (`scope.py` for the Tektronix MSO54, `rigol_mho.py` for the Rigol MHO984, `udev/`) and `design_report.py`. Copy them from Core2 when a test here needs them.

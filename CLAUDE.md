## Agent skills

### Issue tracker

Issues live in GitHub Issues on luizvilla/Core (always pass `-R luizvilla/Core`; this clone has several remotes). See `docs/agents/issue-tracker.md`.

### Triage labels

Default vocabulary: needs-triage, needs-info, ready-for-agent, ready-for-human, wontfix. See `docs/agents/triage-labels.md`.

### Domain docs

Single-context: one `GLOSSARY.md` and `docs/adr/` at the repo root. See `docs/agents/domain.md`.

## Tests

See `tests/README.md`. A test is done only when it shows in `tests/out/control-center.html` with its newest result and its rendered report: results come only from a campaign under `tests/out/` (`tests/run_all.sh`), never a scratch folder. On-target tests reflash the Spin over the ST-Link: run `bash tests/common/target_preflight.sh` first, hand sudo fixes (udev rules) to the user, and tell the user to flash env USB before a bench session.

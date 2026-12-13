---
status: accepted
date: 2026-12-13
---

# Core's `main` merges back into Staging's `main` after each graduation

ADR 0012 (Core-staging#152) defines how a change goes from Staging to Core: graduation, one graduation PR per original Core PR, made again as new commits on Core's `main`. It does not define the way back.

Staging's `main` was cut from Core's `main` at `8111a0dc` (2026-07-31). Core's `main` was never merged back. On 2026-12-12:
- Core's `main` (`07a937b9`) has 8 commits that Staging's `main` (`bc2d48e8`) does not have. They are the graduations of Staging work: the critical task period (Core#174), the Zephyr 4.4.2 bump (Core#160), the Ownverter sensor scaling (Core#171).
- A test merge of Core's `main` into Staging's `main` (`git merge-tree`) has no conflict, and its tree is Staging's tree: every graduated change is already in Staging.

Nothing is lost today, but the gap grows with each graduation:
- The merge base stays at `8111a0dc`. Git cannot see what has graduated, and every comparison or three-way merge between the two `main` branches starts from July.
- A graduation branch is cut from Core's `main`. Files that Staging changed after the old base conflict more each time.
- A change made on Core alone (a maintainer's fix merged directly on Core) never reaches Staging, and nothing shows it.

**Decision (Luiz Villa, 2026-12-13).** After each graduation PR merges on Core, a Staging PR merges Core's `main` into Staging's `main` with a merge commit. No history is rewritten, and there is no force-push.
- When the merge's tree equals Staging's tree, the PR changes no file. It needs the build tier only. Its change class is a new `class:sync`: a merge-back is neither tooling nor a fix, and the graduation report can skip it.
- When the tree differs (a change made on Core alone, or a conflict), the PR is a normal PR, with the gate of its change class.
- The merge-back is the last step of a graduation, and the graduation report names it.
- The first merge-back brings in the 8 commits above. Its tree is Staging's tree.

## Considered options

- **Merge back after each graduation** (chosen). The merge base follows each graduation, and a change made on Core alone shows at the next graduation.
- **Merge back on a schedule**, for example once per iteration. Fewer PRs, but the base stays old for longer, conflicts pile up, and a change made on Core alone waits for the next date.
- **Do not merge back, and compare by content only** (`git diff`). No extra PR. It works while no one changes Core directly, and it hides the case where someone does.
- **Rebase or reset Staging's `main` onto Core's `main`.** Rejected: it rewrites a shared history and needs a force-push, which the workflow forbids.

## Consequences

- `git merge-base --is-ancestor <Core main> <Staging main>` holds after each merge-back. A tool, or the graduation report, can check it.
- Each graduation costs one more Staging PR. Most of them change no file.
- The graduation report (Core-staging#140) gets one more step: the merge-back PR, with its tree compared to Staging's.
- A change made on Core alone reaches Staging through a normal PR, and its gate applies there.
- `class:sync` needs a label and an entry in the Change class check (Core-staging#96). Both come after #96 is merged.

## Considered change classes

- **`class:sync`** (chosen): a merge-back that changes no file is its own kind of PR, with the build tier as its gate.
- **`class:tooling`**: no new label, but a merge-back is not test tooling, and the graduation report could not tell the two apart.

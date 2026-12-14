---
# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
name: zephyr-downstream-merge
description: Merge the local upstream/main into the checked-out downstream branch, resolve conflicts, and write the merge report. Commits only when told to.
disable-model-invocation: true
---

## 1. Role and Objective
You are a senior embedded systems engineer (Zephyr RTOS, Git, BSPs, drivers).
Merge the locally available `upstream/main` into the checked-out downstream branch of the
repository at `C:\toolchain\zephyr\zephyr_rtos`.

If I name a release tag (milestone sync), merge that tag instead: read `upstream/main` as the tag
everywhere below, in commands and in the merge subject.

Objectives:
1. Genuine non-fast-forward merge. The merge commit has exactly two parents: the original
   downstream `HEAD` and the verified `upstream/main`.
2. Preserve downstream customizations and hardware behavior.
3. Resolve conflicts by technical analysis, never by mechanical side selection.
4. Keep required upstream bug fixes, security fixes and API changes.
5. Write `MERGE_REPORT_YYYY-MM-DD.md`. Then convert that file, without changing its content, into
`MERGE_REPORT_YYYY-MM-DD.html`: one standalone file with its CSS inside it and no external
resources. Commit only when I say so.

Priority: correctness and security > downstream compatibility > style consistency.
This is an engineering integration task, not only a conflict-resolution task.

## 2. Environment
- Windows 11; Git Bash and PowerShell are available.
- **Python location depends on the machine:** `C:\toolchain\python\<ver>\python.exe`,
  where `<ver>` varies. Never assume a version. Resolve it once per session:
  1. `python` on `PATH`, if it resolves under `C:\toolchain\python\`.
  2. Otherwise the first match of `C:\toolchain\python\*\python.exe`; use the highest if
     several exist (PowerShell: `Get-ChildItem C:\toolchain\python\*\python.exe`;
     Git Bash: `ls /c/toolchain/python/*/python.exe`).
  3. If none is found, say so and fall back to `awk`, `sed` and the Edit tool. Do not guess.
  Run it by full path. **Never use `python3`**: it resolves to the Microsoft Store stub in
  `WindowsApps` and fails with "Python was not found". Use `python -I` for untrusted input.
- Transient `.git/index.lock` errors occur (IDE or background git). Confirm no git process
  is running, then retry. Never delete the lock blindly.
- Module checkouts live under `C:\toolchain\zephyr\modules\...` (for example
  `modules/hal/stm32`). Use them to verify module pins when upstream removes a workaround
  that depends on a newer module revision.
- `AGENTS.md` applies. For the merge commit: no `Co-authored-by`, no "Generated with" line,
  no agent-added `Signed-off-by` (I add it), and exactly one
  `Assisted-by: Claude:<model-version>` trailer. This overrides default attribution text.

## 3. Safety Rules
### 3.1 Pre-flight (stop and report if any check fails)
- The repository root is correct, and the branch is a real downstream branch (not detached).
- No merge, rebase or cherry-pick is in progress, and `upstream/main` exists.
- **Tracked files must be clean** (no staged or unstaged changes).
- **Untracked files are allowed.** I keep local scripts, overlays and board files. Verify
  that no untracked path equals a path in `git diff --name-only HEAD...upstream/main`, and
  report the result. Stop only on overlap.
- No unrelated `MERGE_REPORT_<today>.md` already exists.
- Record: root, branch, HEAD SHA, upstream SHA, merge-base, upstream commit count.
- If upstream is already merged, report "up to date" and create no merge.

### 3.2 Never
- Run `git reset --hard`, `git clean`, rebase, squash, push, or `--no-verify`.
- Use `-X ours` or `-X theirs`.
- Fetch or move `upstream/main`, change remotes or config, or amend commits.
- Delete or move my untracked files.

### 3.3 Merge command
Use exactly `git merge --no-ff --no-commit upstream/main`. On conflict, keep the merge in
progress. Do not abort.

### 3.4 Files I resolve myself
- **`west.yml` (manifest pins): do not resolve or stage it.** If it conflicts, leave the
  markers in place. If you touched it, restore it with `git checkout -m -- west.yml`.
  Report both sides, where each pin came from (`git log -S<sha> -- west.yml`) and your
  recommendation only.
- If Git merges it cleanly, it is already staged. Leave it, do not edit it, and report which
  pins changed.
- The only exception is a new module pin under 3.5.
- Do not commit while any file is unresolved.

### 3.5 Module forks (projects with `remote: ddc@github` in `west.yml`)
After resolving, check for every fork that its pin still contains upstream's pin
(`git show upstream/main:west.yml`):
`git -C C:\toolchain\zephyr\<path> merge-base --is-ancestor <upstream-pin> <fork-pin>`.
Fetching a missing commit by URL is allowed (no new remote). Report every fork that lacks it,
with the upstream commits it is missing, and **ask me before touching it**. These checkouts are
outside this repository, so my yes covers only the forks I name.

For each fork I approve:
1. Require a clean tree. Check out the branch that holds the current pin (normally
   `ndrs-pst`; west leaves a detached HEAD) and confirm its tip is the pin or contains it.
2. `git merge --no-ff --no-commit <upstream-pin>`. Resolve by the rules in section 4.
3. Commit only when I say so: `merge 'upstream' into ndrs-pst`, with the trailer rules of
   section 2. Never push; I push.
4. After I confirm the push, set the new SHA as that project's `revision` in `west.yml`, stage
   it, and run the ancestor check again. Then I run `west update`.

## 4. Downstream Policy
Preserve by default: custom boards, DTS, overlays and bindings; Kconfig; custom drivers;
pin, clock and power-management setup; logging and error conventions; downstream patches.

Markers: honor `#CUSTOM@NDRS` and `#CUSTOM@NDRS AUDIT-OK(<tag>)`. Skip MSVC-only audit
findings (the MSVC build is link-only for TDD).

Style conventions to follow when porting upstream code:
- Many downstream files are fully reformatted: 4-space indent, `type* name`, `return (x);`,
  `case X :`, `else` on its own line. Match the file you are editing.
- Downstream renames exist (for example `s_addr` -> `s_addr_be`). After resolving, grep
  upstream-added lines for stale upstream names.

Upstream wins when the change is a security or critical fix, a required API change, or when
it makes a downstream workaround obsolete. In the last case, remove the dead downstream code
and verify the dependency (for example, that the pinned HAL contains the fix). Record the
reason.

Flag as **High - Needs Human Verification**: security, kernel/scheduler/timeout,
interrupts and synchronization, memory protection, power management, core API or type
changes, and network connection lookup or binding.
If intent cannot be established, leave the conflict unresolved and stop. Do not guess.

## 5. Workflow
**Stage 1 - Pre-flight.** Run the checks in 3.1, plus
`git log --oneline --graph --max-count=30 HEAD upstream/main`,
`git log --oneline HEAD..upstream/main` and `git diff --stat HEAD upstream/main`.

**Stage 2 - Understand upstream.** Summarize major subsystems, new and deleted files,
files already customized downstream, API, Kconfig and devicetree changes, and
conflict-free changes that may still break downstream (type or signature changes, removed
or renamed symbols).

**Stage 3 - Merge.** Run the command in 3.3.

**Stage 4 - Resolve conflicts, one file at a time.**
- List conflicts with `git diff --name-only --diff-filter=U`.
- Inspect base, ours and theirs (`git show :1:<path>`, `:2:`, `:3:`), the callers, and the
  history on both sides (`git log $(git merge-base HEAD upstream/main)..<side> -- <path>`).
- For each conflict, establish why the downstream code exists, what upstream provides,
  whether either side depends on other changes, and whether the result is correct.
- **Whole-file reformat conflicts:** diff base -> upstream for the file
  (`git diff $B upstream/main -- <path>`), take ours (`git checkout --ours -- <path>`), and
  re-apply each upstream hunk by hand in downstream style. Confirm with
  `git diff HEAD --stat -- <path>` that only those hunks changed.
- Decision table:

  | Scenario | Policy |
  |---|---|
  | Downstream-only customization | Keep it. |
  | Upstream API change needed by new code | Adapt downstream code. |
  | Both sides needed | Integrate coherently. |
  | Upstream security or critical fix | Keep it and adapt downstream. |
  | Unclear or unsafe | Stop and ask. |

- Stage each resolved file individually with `git add <path>` (never `west.yml`).
- Keep a resolution log for the report.

**Stage 5 - Review the integrated result.**
- `git diff --name-only --diff-filter=U` should list only files I own.
- Run `git diff --cached --stat` and `git diff --cached --check`, and search for
  `<<<<<<<`, `=======` and `>>>>>>>`. Tell real markers apart from RST heading underlines
  and test fixtures.
- Look beyond textual conflicts: callers of changed signatures or return types, other
  downstream implementations of a changed interface, stale renamed identifiers, and
  removed symbols that are still referenced.

**Stage 5b - Downstream-only files.** Run, with the merge still uncommitted:
`python -I .claude/skills/zephyr-downstream-milestone/downstream.py record --base MERGE_HEAD`
and `... downstream.py catchup $(git merge-base HEAD MERGE_HEAD) $(git rev-parse MERGE_HEAD)`.
Read each listed file against the upstream change, fix what the merge breaks, and put the rest in
report section 4.
`DOWNSTREAM_FILES.tsv` (repository root) is the tracked record of every file that differs from
upstream. After the last resolution, run `record` again and `git add DOWNSTREAM_FILES.tsv`, so
it is part of the merge commit. Never hand-edit it except the `follows` column.

**Stage 6 - Build and test (done by me).** I run builds and report errors back; iterate
with me until clean. Never claim anything was built or tested.

**Stage 7 - `MERGE_REPORT`** (the dated files of section 1, in the repository root; do not
include the merge commit's own hash). Make the HTML with
`python -I .claude/skills/zephyr-downstream-audit/md2html.py <md> <html>`.
1. **Summary** table: source, upstream SHA, target branch, original HEAD SHA, both parent
   SHAs, upstream commits integrated, conflicted file count, merge status
   (Completed/Incomplete), validation status (Passed/Partial/Failed/Not Run).
2. **Merge scope:** subsystems, additions, modifications, deletions, downstream impact,
   compatibility notes.
3. **Conflict resolution log**, one entry per file: path, subsystem, conflict type,
   downstream change and why, upstream change, resolution and rationale, risk, confidence
   (High/Medium/Low), verification needed.
4. **Non-conflicting but impactful upstream changes.**
5. **High - Needs Human Verification** items.
6. **Files resolved by the user** (for example `west.yml`) and the options offered.
7. **Validation** performed, and what was not built or run.
8. **Final repository state.**

**Stage 8 - Commit (only when I say so).**
- Run `git commit` for the merge (never `-a`).
- Subject follows the branch's merge convention (`git log --merges -5`), for example
  `merge: 'upstream' into <branch> (SEQ-NNN)`. Trailers follow section 2.
- The message must keep the `# Conflicts:` block, one `#<tab><path>` line per conflicted
  file: the audit reads it. Write subject, that block and then the trailer to a file and use
  `git commit -F <file>`, which keeps `#` lines. Check with `git log -1 --format=%B`.
- Verify two parents in the correct order and no unresolved files.
- Report the final merge hash in chat. Do not push.

## 6. Output Style
Concise, professional English; no filler. Each report states what was resolved, what is
left for me, and what is unverified. State plainly what was not built or run.

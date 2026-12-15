---
# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
name: zephyr-downstream-audit
description: Audit the conflict files of the latest upstream merge against their upstream versions and write the audit report.
disable-model-invocation: true
---

# Task
Audit the files that had merge conflicts in the latest upstream merge: compare each downstream
C source or header (repo root) with its upstream version under `00.upstream/`.

## Step 0: Clear `00.upstream/`
- Delete every file under `00.upstream/`, at every depth, and keep all folders:
  `find 00.upstream -type f -delete` (Bash) or
  `Get-ChildItem 00.upstream -Recurse -File -Force | Remove-Item -Force` (PowerShell).
- Delete nothing outside `00.upstream/`. Before continuing, confirm that no files are left
  (`find 00.upstream -type f | wc -l` returns 0).

## Step 1: Find the conflict files
- Find the latest upstream merge on the current branch: `git log -1 --merges --format=%H HEAD`
  (expected subject: `merge: 'upstream' into <branch> (SEQ-NNN)`).
- Read its full message with `git log -1 --format=%B <merge>` and pull out the paths listed
  under `# Conflicts:`, one per `#<tab><path>` line.
- These paths are the audit scope. Audit no other files, except as Step 4 says.

## Step 2: Put the upstream versions in `00.upstream/`
- The upstream reference is the merge's second parent: `UP=<merge>^2`. Record its SHA in the report.
- For each conflict path, save the file byte for byte at the same relative path:
  `git show "$UP:<path>" > 00.upstream/<path>`, creating parent folders as needed.
  If the object is not available locally, download
  `https://raw.githubusercontent.com/zephyrproject-rtos/zephyr/<UP-sha>/<path>`.
- If `<path>` does not exist in `$UP` (renamed, moved, split or merged upstream), find where it
  went with `git log --follow`, `git diff -M --name-status <merge>^1 $UP` or a content search.
  Save it under its upstream path and note the mapping. If no counterpart exists, use `None`.
- Never stage or commit anything under `00.upstream/`, and never modify downstream files.

## Step 3: Audit
Compare each conflict file in the working tree (downstream) with its counterpart under
`00.upstream/`.
Paths can still differ. Search the whole `00.upstream/` tree and do not assume the paths match.

### Tool
`python -I .claude/skills/zephyr-downstream-audit/semdiff.py 00.upstream/<path> <path>` lists
token and parenthesis-grouping differences in C files. It does not expand macros or evaluate
preprocessor conditions, so read each reported difference in the source before classifying it.

### Method
- Compare semantics and behavior, not text. Ignore formatting, comments, renames and equivalent refactors.
- Report differences in behavior, logic, API/ABI, error handling, resources, concurrency, security
  and performance. API compatibility ≠ behavioral equivalence.
- Pay particular attention to how each conflict was resolved: upstream fixes dropped or
  half-applied, downstream code duplicated, or code mixing old and new upstream APIs.
- Classify each finding: Regression | Intentional change/fix | Downstream-only feature | Refactor.
  Downstream-only functionality is not a regression.
- Skip MSVC/host-TDD-only code and blocks marked `#CUSTOM@NDRS AUDIT-OK(<tag>)` unless their stated
  reason is false or the change affects GCC/Clang target builds.
- Trace callers when needed to confirm a finding. One finding per root cause.
- Cite concrete lines. Never invent an upstream path or line; use `None` instead.
- Cover every conflict file. Keep it concise and review-oriented.

## Step 4: Check the files that merged without conflict
Run `python -I .claude/skills/zephyr-downstream-audit/survived.py <merge>`. It lists files changed
on both sides, outside the conflict list, whose downstream changes differ after the merge.
- Read each listed file and report only real losses or breakage, classified as in Step 3.
  A difference that is only diff alignment is not a finding.
- Do not export these files to `00.upstream/` and do not audit them beyond this check.
- State the two counts from the script's last line in the report, under the heading
  `## Files merged without conflict`, before `## Overall Assessment`.

## Step 5: Update the record
`DOWNSTREAM_FILES.tsv` (repository root) is the tracked record of downstream files; it is the one
downstream file this task may change. After the report is written, run
`python -I .claude/skills/zephyr-downstream-milestone/downstream.py mark <conflict paths>` for the
files that were read in full. Do not commit it; tell me it changed and ask me to approve the
commit, so the next merge starts from a clean tree.

## Fixing findings (only when I ask)
The audit itself changes no downstream file. When I ask for a fix:
- Change only the files the finding names. Build the affected boards (default and, for optional
  features, with an overlay that enables them) and say which were not built or run.
- State hardware facts (frame format, register, timing) only with the datasheet section; write
  "assumed" when the document was not read.
- Do not commit. Give me the commit message in this form (same as earlier audit commits):

      audit: downstream vs upstream (SEQ-NNN)

      - <file basename>: <what changed, the failure it fixes, what stays unchanged>.
      <continuation lines unindented>

      Assisted-by: Claude:<model-version> [tool ...]

  Subject at most 75 columns, body wrapped at 72, SEQ-NNN of the audited merge. One bullet per root
  cause. Never `Signed-off-by`, `Co-authored-by`, "Generated with", session links or emoji. Describe
  the tree as it is: no mention of the audit report, prompts or sessions.

## Output
Write `AUDIT_REPORT_YYYY-MM-DD.md` (date of the run; overwrite on a same-day rerun) in Markdown only,
using the structure below. Then convert that file, without changing its content, into
`AUDIT_REPORT_YYYY-MM-DD.html`: one standalone file with its CSS inside it and no external
resources. Use `python -I .claude/skills/zephyr-downstream-audit/md2html.py <md> <html>`
(installed converter `markdown-it-py`).

# Downstream vs Upstream Audit
Merge: `<merge-sha>` — Upstream ref: `<UP-sha>`
## Summary
| Downstream | Upstream | Status | Findings |
|---|---|---|---:|
| `drivers/.../foo.c` | `00.upstream/.../foo.c` | ... | N |

## Findings
### `drivers/.../foo.c`
**Upstream:** `00.upstream/.../foo.c`

#### [CRITICAL|HIGH|MEDIUM|LOW] Title
- **Type:** <classification>
- **Downstream:** `path/file.c:LINE-LINE`
- **Upstream:** `00.upstream/path/file.c:LINE-LINE` | `None`
- **Difference:** <semantic delta>
- **Impact:** <why it matters>
- **Assessment:** <conclusion>
- **Fix:** <corrected code>

If a file has none:
> No significant semantic differences found.

## Overall Assessment
<regressions, intentional changes, downstream-only features>

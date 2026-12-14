---
# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
name: zephyr-downstream-milestone
description: At a new Zephyr release, move the downstream delta onto the release tag in a new branch, fully audit it, then resume live-at-head syncing.
disable-model-invocation: true
---

# Task
Run when Zephyr releases `vX.Y.0`. The argument is the tag. Old branch: the current one. New
branch: `pst-vX.Y.99`. Work through the steps in order and stop at each point marked **STOP**.

The rules of `/zephyr-downstream-merge` apply (safety, commit trailers, no push). `AGENTS.md`
applies: no agent-added `Signed-off-by`.

## Step 1: Last sync on the old branch
- The tag must exist locally. If not, ask me to fetch it.
- Nothing after the tag may be merged already: `git merge-base HEAD upstream/main` must be an
  ancestor of the tag. If it is not, **STOP** and report the commits past the tag; they would
  appear as downstream changes.
- Run `/zephyr-downstream-merge` with the tag as the ref, then `/zephyr-downstream-audit`.
- **STOP** until I have built, tested and approved the commit.

## Step 2: New branch on the release
- Tracked files clean, `pst-vX.Y.99` does not exist, and `git merge-base HEAD upstream/main`
  equals `<tag>^{commit}`.
- `git switch -c pst-vX.Y.99`, then `git reset --soft <tag>`. Files do not change. The old
  branch keeps the history; never delete or move it.
- All downstream changes are now staged. Split them into two commits:
  1. `git diff --cached --name-only --no-renames --diff-filter=A > <scratch>/added`
  2. `git restore --staged --pathspec-from-file=<scratch>/added`
  3. **STOP** for my go-ahead, then commit the modifications:
     `audit: carry downstream changes onto Zephyr vX.Y.0 (SEQ-NNN)`
  4. `git add -f --pathspec-from-file=<scratch>/added` and, on my go-ahead, commit:
     `boards: add downstream-only files for Zephyr vX.Y.0 (SEQ-NNN)`
- Proof: `git rev-parse HEAD^{tree}` equals `git rev-parse <old-branch>^{tree}`. If not, stop.
  Never stage my untracked files.

## Step 3: Full audit
- `python -I .claude/skills/zephyr-downstream-milestone/downstream.py record`
- `... downstream.py pending` lists the work: modified C files that differ in more than
  formatting and whose downstream changes differ from what was last audited.
- Work in batches of about 10 files of one subsystem. For each batch follow Steps 0, 2 and 3 of
  `/zephyr-downstream-audit`, with the tag as the upstream ref and the batch as the scope.
- Append each batch to `AUDIT_REPORT_FULL_vX.Y.0.md`, then run `... downstream.py mark <paths>`.
  Only mark files that were really read. A later session resumes from `pending`.
- Report progress after each batch: done, remaining, findings. Fix nothing without my yes.
- When `pending` is empty, convert the report to HTML with the audit skill's `md2html.py`.

## Step 4: Downstream-only files
Upstream does not maintain these, so they are ours to keep current.
- `... downstream.py catchup <previous-tag> <tag>` and check each file it lists against the
  upstream change. If upstream added an equivalent, recommend switching to upstream's.
- For files without a `follows` entry, propose one (the upstream driver or board it was copied
  from, found by content or history). Write it to the record only when I confirm.
- **STOP** and report. Then ask me to approve committing `DOWNSTREAM_FILES.tsv`.

## Step 5: Back to live-at-head
Sync with `/zephyr-downstream-merge` as usual on the new branch.

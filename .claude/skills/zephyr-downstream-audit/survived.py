# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Check that downstream changes survived in files a merge combined without conflict.

Usage: python -I survived.py [MERGE]   (default: the latest merge on HEAD)

For each file changed on both sides and not listed under `# Conflicts:`, compare the
downstream delta before the merge (base -> first parent) with the one after it
(second parent -> merge), whitespace ignored, following upstream renames. A file
whose two deltas differ is printed with the
lines that differ; read it before judging.
"""
import collections
import subprocess
import sys


def git(*args):
    return subprocess.run(["git", "-c", "core.quotepath=false", *args], capture_output=True,
                          text=True, encoding="utf-8", errors="replace", check=True).stdout


def names(a, b):
    return set(git("diff", "--name-only", "--no-renames", a, b).splitlines())


def delta(a, b, path):
    """Multiset of removed and added lines between two revisions of a file."""
    out, in_hunk = collections.Counter(), False
    for line in git("diff", "-U0", "-w", "--no-renames", a, b, "--", path).splitlines():
        if line.startswith("@@"):
            in_hunk = True
        elif in_hunk and line[:1] in ("+", "-") and line[1:].strip():
            out[line[0] + " ".join(line[1:].split())] += 1
    return out


def renames(a, b):
    """Old path -> new path for the files renamed between two revisions."""
    out = {}
    for line in git("diff", "--name-status", "-M", "--diff-filter=R", a, b).splitlines():
        _, old, new = line.split("\t")
        out[old] = new
    return out


def main():
    merge = sys.argv[1] if len(sys.argv) > 1 else git("log", "-1", "--merges", "--format=%H").strip()
    ours, theirs = merge + "^1", merge + "^2"
    base = git("merge-base", ours, theirs).strip()
    message = git("log", "-1", "--format=%B", merge)
    conflicts = {line[2:] for line in message.splitlines() if line.startswith("#\t")}
    shared = sorted((names(base, ours) & names(base, theirs)) - conflicts)
    moved = renames(base, theirs)
    changed = 0
    for path in shared:
        new = moved.get(path, path)
        before, after = delta(base, ours, path), delta(theirs, merge, new)
        if before == after:
            continue
        changed += 1
        print(f"CHANGED {path}" if new == path else f"CHANGED {path} -> {new}")
        for label, lines in (("only before", before - after), ("only after", after - before)):
            for line in list(lines.elements())[:20]:
                print(f"  {label}: {line[:120]}")
    print(f"merge {merge[:12]}: {len(shared)} files merged without conflict, {changed} changed")


if __name__ == "__main__":
    main()

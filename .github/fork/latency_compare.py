#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare two twister runs of tests/benchmarks/latency_measure.

Reads every handler.log below the two twister output directories and prints
a Markdown table of the metrics that differ. QEMU runs in icount mode, so
the numbers count executed instructions, not CPU cycles.
"""

import argparse
import re
from pathlib import Path

LINE = re.compile(r"^\s*(\S+)\s+- .*?:\s*(\d+) cycles")


def load(outdir):
    runs = {}
    for log in sorted(Path(outdir).rglob("handler.log")):
        metrics = {}
        for line in log.read_text(errors="replace").splitlines():
            m = LINE.match(line)
            if m:
                metrics[m.group(1)] = int(m.group(2))
        if metrics:
            runs[log.parent.relative_to(outdir).as_posix()] = metrics
    return runs


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("base", help="twister output directory of the base revision")
    parser.add_argument("new", help="twister output directory of the changed revision")
    args = parser.parse_args()

    base = load(args.base)
    new = load(args.new)

    print("### latency_measure: base against change")
    print()
    print("QEMU icount ticks (executed instructions), not CPU cycles.")
    print()
    if not base or not new:
        print(f"No comparison: {len(base)} base and {len(new)} changed logs with metrics.")
        return

    for run in sorted(set(base) | set(new)):
        print(f"#### {run}")
        print()
        if run not in base or run not in new:
            print("Only in " + ("base" if run in base else "change") + ".")
            print()
            continue
        b, n = base[run], new[run]
        common = [k for k in b if k in n]
        moved = [k for k in common if b[k] != n[k]]
        better = sum(1 for k in moved if n[k] < b[k])
        print(f"{len(common)} metrics, {len(moved)} differ "
              f"({better} lower, {len(moved) - better} higher).")
        print()
        if moved:
            print("| Metric | Base | Change | Delta | % |")
            print("|---|---:|---:|---:|---:|")
            for k in moved:
                d = n[k] - b[k]
                pct = f"{100 * d / b[k]:+.1f}" if b[k] else "n/a"
                print(f"| `{k}` | {b[k]} | {n[k]} | {d:+d} | {pct} |")
            print()


if __name__ == "__main__":
    main()

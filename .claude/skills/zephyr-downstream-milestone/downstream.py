# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Record of the files that differ from upstream, kept in DOWNSTREAM_FILES.tsv.

  record [--base REF]   rebuild the record from the tracked files; keeps `audited` and `follows`
  pending               list modified C files whose downstream changes are not audited yet
  mark PATH...          mark files as audited at their current downstream changes
  catchup [OLD NEW]     upstream changes that downstream-only files have to follow
                        (default: what the latest merge brought in)

Columns: status (git M/A/D), path, check (code | format | -), audited (hash of the
downstream changes at the last audit), follows (hand-filled: comma-separated upstream
files, or directories ending in /, that a downstream-only file was copied from or mirrors).
Run from the repository root with python -I.
"""
import collections
import hashlib
import os
import re
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "zephyr-downstream-audit"))
import semdiff  # noqa: E402

RECORD = "DOWNSTREAM_FILES.tsv"
HEADER = ["status", "path", "check", "audited", "follows"]


def git(*args, data=None):
    return subprocess.run(["git", "-c", "core.quotepath=false", *args], input=data,
                          capture_output=True, check=True).stdout


def text(*args):
    return git(*args).decode("utf-8", "replace")


def default_base():
    return text("merge-base", "HEAD", "upstream/main").strip()


def load():
    if not os.path.exists(RECORD):
        return {}
    with open(RECORD, encoding="utf-8") as f:
        rows = [line.rstrip("\n").split("\t") for line in f if not line.startswith("#")]
    return {r[1]: dict(zip(HEADER, r)) for r in rows[1:]}


def save(base, rows):
    with open(RECORD, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"# Files that differ from upstream {base}\n")
        f.write("\t".join(HEADER) + "\n")
        for path in sorted(rows):
            f.write("\t".join(rows[path][k] for k in HEADER) + "\n")


def delta_hashes(base):
    """Hash of the removed and added lines of each file, whitespace ignored."""
    lines, path, in_hunk = collections.defaultdict(list), None, False
    for line in text("diff", "-U0", "-w", "--no-renames", base).split("\n"):
        if line.startswith("diff --git "):
            path, in_hunk = line.split(" b/", 1)[1], False
        elif line.startswith("@@"):
            in_hunk = True
        elif in_hunk and line[:1] in ("+", "-") and line[1:].strip():
            lines[path].append(line[0] + " ".join(line[1:].split()))
    return {p: hashlib.sha1("\n".join(sorted(v)).encode()).hexdigest()[:12]
            for p, v in lines.items()}


def code_or_format(base, paths):
    """'format' when the token streams are equal (const ignored), else 'code'."""
    request = "".join(f"{base}:{p}\n" for p in paths).encode()
    blobs, out, pos, result = git("cat-file", "--batch", data=request), [], 0, {}
    for _ in paths:
        end = blobs.index(b"\n", pos)
        size = int(blobs[pos:end].split()[2])
        out.append(blobs[end + 1:end + 1 + size])
        pos = end + 2 + size

    def words(path):
        t = semdiff.inline_aliases(semdiff.null_compare(semdiff.tokens(path)))
        w = [x for x, _ in t if x not in "()"]
        return [x for i, x in enumerate(w) if not (x == "," and w[i + 1:i + 2] == ["}"])]

    with tempfile.TemporaryDirectory() as tmp:
        scratch = os.path.join(tmp, "up")
        for path, blob in zip(paths, out):
            with open(scratch, "wb") as f:
                f.write(blob)
            try:
                result[path] = "format" if words(scratch) == words(path) else "code"
            except Exception:  # unreadable to the tokenizer: audit it by hand
                result[path] = "code"
    return result


def record(base):
    old = load()
    status = {}
    for line in text("diff", "--name-status", "--no-renames", base).splitlines():
        s, path = line.split("\t", 1)
        if path != RECORD and not path.startswith(".claude/"):
            status[path] = s
    checks = code_or_format(base, [p for p, s in status.items()
                                   if s == "M" and p.endswith((".c", ".h"))])
    rows = {}
    for path, s in status.items():
        prev = old.get(path, {})
        rows[path] = {"status": s, "path": path, "check": checks.get(path, "-"),
                      "audited": prev.get("audited", "-"), "follows": prev.get("follows", "-")}
    save(base, rows)
    count = collections.Counter((r["status"], r["check"]) for r in rows.values())
    print(f"base {base[:12]}: {len(rows)} files;",
          ", ".join(f"{s} {c}: {n}" for (s, c), n in sorted(count.items())))
    for path in sorted(set(old) - set(rows)):
        print(f"no longer differs from upstream: {path}")


def pending():
    hashes = delta_hashes(default_base())
    todo = [r for r in load().values()
            if r["check"] == "code" and r["audited"] != hashes.get(r["path"])]
    for r in todo:
        print(r["path"])
    print(f"pending: {len(todo)}", file=sys.stderr)


def mark(paths):
    base = default_base()
    hashes, rows = delta_hashes(base), load()
    for path in paths:
        if path in rows and path in hashes:
            rows[path]["audited"] = hashes[path]
        else:
            print(f"not marked, no downstream changes recorded: {path}")
    save(base, rows)


def read_blobs(rev, paths):
    """File contents at a revision, in one git process."""
    data = git("cat-file", "--batch", data="".join(f"{rev}:{p}\n" for p in paths).encode())
    pos, out = 0, {}
    for path in paths:
        end = data.index(b"\n", pos)
        head = data[pos:end].split()
        if head[-1] == b"missing":
            pos = end + 1
            continue
        size = int(head[2])
        out[path] = data[end + 1:end + 1 + size].decode("utf-8", "replace")
        pos = end + 2 + size
    return out


def strip_comments(source):
    return re.sub(r"//[^\n]*|/\*.*?\*/", " ", source, flags=re.S)


def declarations(source):
    """name -> parts of the macros, functions, types and enumerators a header declares.

    The parts are the parameter list of a macro or function and the members of a type, so
    a new member or a new macro body is not a change, but a removed or edited one is.
    """
    source = strip_comments(source).replace("\\\n", " ")
    found = collections.defaultdict(set)
    for m in re.finditer(r"^[ \t]*#[ \t]*define[ \t]+(\w+)(\([^)\n]*\))?", source, re.M):
        found[m[1]].add("".join((m[2] or "").split()))
    for pattern in (
            r"^(?!typedef|return|else)[A-Za-z_][\w \t\*]*?[ \t\*](\w+)\s*(\([^;{]*\))\s*[;{]",
            r"^typedef\b[^;{]*?\(\s*\*\s*(\w+)\s*\)([^;]*);"):
        for m in re.finditer(pattern, source, re.M):
            found[m[1]].add("".join(m[2].split()))
    for m in re.finditer(r"^(?:__subsystem\s+)?(?:typedef\s+)?(struct|enum|union)\s+(\w+)"
                         r"\s*\{(.*?)^\}", source, re.M | re.S):
        body = re.sub(r"^[ \t]*#[^\n]*", "", m[3], flags=re.M)
        for part in body.split("," if m[1] == "enum" else ";"):
            if part.strip():
                found[m[2]].add("".join(part.split()))
                if m[1] == "enum":
                    found[part.split("=")[0].strip()].add("")
    return found


def upstream_changes(old, new, local_dirs):
    """What upstream removed, moved or redefined between two revisions."""
    gone, headers, kconfigs, dts = {}, [], [], []
    for line in text("diff", "--name-status", "-M", old, new).splitlines():
        parts = line.split("\t")
        status, before, after = parts[0][0], parts[1], parts[-1]
        if status in "DR":
            gone[before] = after if status == "R" else None
        if before.endswith(".h") and (before.startswith("include/")
                                      or os.path.dirname(before) in local_dirs):
            headers.append((before, after))
        if os.path.basename(before).startswith("Kconfig"):
            kconfigs.append((before, after))
        if before.endswith((".dtsi", ".dts")):
            dts.append((before, after))

    def both(pairs, parse):
        sides = []
        for rev, index in ((old, 0), (new, 1)):
            merged = collections.defaultdict(set)
            for source in read_blobs(rev, [p[index] for p in pairs]).values():
                for name, values in parse(source).items():
                    merged[name] |= values
            sides.append(merged)
        return sides

    symbols = {}
    before, after = both(headers, declarations)
    for name, values in before.items():
        if name not in after:
            symbols[name] = "removed"
        elif not values <= after[name]:
            symbols[name] = "changed"
    for pairs, pattern, label, shown in (
            (kconfigs, r"^\s*(?:menu)?config\s+(\w+)", "Kconfig symbol removed", "CONFIG_{}"),
            (dts, r"^\s*(\w+):\s*[\w,.@-]+\s*\{", "devicetree label removed", "&{}")):
        before, after = both(pairs, lambda s: {n: {""} for n in re.findall(pattern, s, re.M)})
        for name in set(before) - set(after):
            # Still gone only if no file at all defines it any more.
            definition = (rf"^[[:space:]]*(menu)?config[[:space:]]+{name}$" if "CONFIG" in shown
                          else rf"(^|[[:space:]]){name}:")
            spec = "*Kconfig*" if "CONFIG" in shown else "*.dts*"
            if not subprocess.run(["git", "grep", "-qE", definition, new, "--", spec]).returncode:
                continue
            symbols[shown.format(name)] = label
    return gone, symbols


def references(path, body, gone, symbols):
    """Lines saying which removed, moved or changed things a file still refers to."""
    found = []
    for before, after in gone.items():
        keys = [before]
        if before.startswith("include/"):
            keys.append(before[len("include/"):])
        elif before.endswith(".dtsi") or (before.startswith("dts/bindings/")
                                          and path.startswith("dts/bindings/")):
            keys.append(os.path.basename(before))
        if any(re.search(rf"(?<![\w/.,-]){re.escape(k)}(?![\w-])", body) for k in keys):
            found.append(f"path {'moved to ' + after if after else 'removed'}: {before}")
    code = strip_comments(body) if path.endswith((".c", ".h", ".dts", ".dtsi")) else body
    used = set(re.findall(r"(?<![\w&])&?\w+", code))
    used |= {f"{c}_driver_api" for c in re.findall(r"DEVICE_API\(\s*(\w+)", code)}
    own = declarations(body) if path.endswith((".c", ".h")) else {}
    for name in sorted(used & set(symbols)):
        if name not in own:
            label = symbols[name]
            found.append(f"{label}: {name}" if " " in label else f"declaration {label}: {name}")
    return found


def catchup(old, new):
    changed, added = set(), []
    for line in text("diff", "--name-status", "-M", old, new).splitlines():
        parts = line.split("\t")
        changed.update(parts[1:])
        if parts[0][0] in "AR":
            added.append(parts[-1])
    rows = [r for r in load().values() if r["status"] == "A"]
    gone, symbols = upstream_changes(old, new, {os.path.dirname(r["path"]) for r in rows})
    unwatched = 0
    for r in sorted(rows, key=lambda r: r["path"]):
        path, found = r["path"], []
        name = os.path.basename(path)
        if path.endswith((".c", ".h", ".yaml", ".dtsi")):
            found += [f"upstream added {p}" for p in added if os.path.basename(p) == name]
        follows = [] if r["follows"] == "-" else r["follows"].split(",")
        for f in follows:
            found += [f"followed file changed: {p}" for p in sorted(changed)
                      if p == f or (f.endswith("/") and p.startswith(f))]
        if not path.endswith((".png", ".jpg")) and os.path.exists(path):
            with open(path, encoding="utf-8", errors="replace") as f:
                body = f.read()
            found += references(path, body, gone, symbols)
            if path.startswith("dts/bindings/"):
                used = set(re.findall(r"[\w,.-]+\.yaml", body))
                found += [f"base binding changed: {p}" for p in sorted(changed)
                          if p.startswith("dts/bindings/") and os.path.basename(p) in used]
        if found:
            print(path)
            for item in found:
                print(f"  {item}")
        unwatched += not follows
    print(f"catchup {old[:12]}..{new[:12]}: {len(rows)} downstream-only files, "
          f"{unwatched} without a follows entry")


def main():
    command, args = sys.argv[1], sys.argv[2:]
    if command == "record":
        record(args[1] if args[:1] == ["--base"] else default_base())
    elif command == "pending":
        pending()
    elif command == "mark":
        mark(args)
    elif command == "catchup":
        if not args:
            merge = text("log", "-1", "--merges", "--format=%H").strip()
            args = [text("merge-base", merge + "^1", merge + "^2").strip(),
                    text("rev-parse", merge + "^2").strip()]
        catchup(*args)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()

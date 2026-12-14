# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Semantic diff of C files: upstream vs downstream.

Usage: python -I semdiff.py UPSTREAM DOWNSTREAM

Ignores layout, comments, const, `return (x)` parentheses, literal suffixes and
downstream renames. Inlines local pointer aliases and normalizes NULL/boolean
comparisons, then reports token differences and changes in parenthesis grouping.
Macros are not expanded and preprocessor conditions are not evaluated.
"""
import collections
import difflib
import re
import sys

TOKEN = re.compile(r'''
    (?P<comment>//[^\n]*|/\*.*?\*/)
  | (?P<string>"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*')
  | (?P<word>[A-Za-z_]\w*|\d[\w.]*)
  | (?P<op><<=|>>=|\.\.\.|->|\+\+|--|<<|>>|<=|>=|==|!=|&&|\|\||\+=|-=|\*=|/=|%=|&=|\^=|\|=|\#\#|[^\s\\])
''', re.S | re.X)

RENAMES = {"s_addr_be": "s_addr", "do_popcount32": "__builtin_popcount"}
ALIASES = r"(dma_rx|dma_tx|unicast|usart|router)$"
BINARY = {"+", "-", "*", "/", "&", "|", "^", "<<", ">>", "&&", "||", "?",
          "==", "!=", "<", ">", "<=", ">="}


def tokens(path):
    text = open(path, encoding="utf-8").read()
    out, line, pos = [], 1, 0
    for m in TOKEN.finditer(text):
        line += text.count("\n", pos, m.start())
        pos = m.start()
        if m.lastgroup == "comment" or m.group() == "const":
            continue
        word = RENAMES.get(m.group(), m.group())
        word = re.sub(r"^(0[xX][0-9a-fA-F]+|\d+)[uUlL]*$", lambda n: n.group(1).lower(), word)
        out.append((word, line))

    drop = set()
    for i, (tok, _) in enumerate(out[:-1]):
        if tok == "return" and out[i + 1][0] == "(":
            depth = 0
            for j in range(i + 1, len(out)):
                depth += {"(": 1, ")": -1}.get(out[j][0], 0)
                if depth == 0:
                    if j + 1 < len(out) and out[j + 1][0] == ";":
                        drop.update((i + 1, j))
                    break
    return [t for i, t in enumerate(out) if i not in drop]


def operand_start(t, i):
    """Index where the postfix expression ending at t[i-1] begins."""
    j = i - 1
    while j >= 0:
        if t[j][0] in (")", "]"):
            close, opening, depth = t[j][0], "(" if t[j][0] == ")" else "[", 0
            while j >= 0:
                depth += {close: 1, opening: -1}.get(t[j][0], 0)
                if depth == 0:
                    break
                j -= 1
            if (close == ")" and j > 0 and re.match(r"[A-Za-z_]", t[j - 1][0])
                    and t[j - 1][0] not in ("if", "while")):
                j -= 1
        if j > 0 and t[j - 1][0] in ("->", "."):
            j -= 2
            continue
        if j > 0 and t[j][0] == "[":
            j -= 1
            continue
        return j
    return 0


def null_compare(t):
    i = 0
    while i < len(t) - 1:
        if t[i][0] in ("==", "!=") and t[i + 1][0] in ("NULL", "false", "true"):
            negate = (t[i][0] == "==") != (t[i + 1][0] == "true")
            start = operand_start(t, i)
            line = t[start][1]
            del t[i:i + 2]
            if negate:
                t.insert(start, ("!", line))
            continue
        i += 1
    return t


def inline_aliases(t):
    """Inline local `T *x = &expr;` pointer aliases."""
    i = 0
    while i < len(t) - 3:
        if t[i][0] != "*" or not re.match(ALIASES, t[i + 1][0]) or t[i + 2][0] != "=":
            i += 1
            continue
        end = i + 3
        while t[end][0] != ";":
            end += 1
        rhs = [w for w, _ in t[i + 3:end]]
        name, amp = t[i + 1][0], rhs[:1] == ["&"]
        rhs = rhs[1:] if amp else rhs
        if rhs[:1] == ["DEVICE_STM32_GET_USART"]:
            rhs = ["config", "->", "usart"]
        depth, j = 0, end + 1
        while j < len(t) and depth >= 0:
            depth += {"{": 1, "}": -1}.get(t[j][0], 0)
            if t[j][0] == name and t[j - 1][0] not in ("->", ".", "*"):
                line = t[j][1]
                if amp and t[j + 1][0] == "->":
                    t[j:j + 2] = [(w, line) for w in rhs] + [(".", line)]
                    j += len(rhs)
                else:
                    new = (["&"] if amp else []) + rhs
                    t[j:j + 1] = [(w, line) for w in new]
                    j += len(new) - 1
            j += 1
        start = i
        while t[start - 1][0] not in (";", "{", "}"):
            start -= 1
        del t[start:end + 1]
        i = start
    return t


def groups(t):
    """Parenthesized expressions that contain a top-level binary operator."""
    stack, found = [], collections.defaultdict(list)
    for i, (w, line) in enumerate(t):
        if w == "(":
            stack.append(i)
        elif w == ")" and stack:
            s = stack.pop()
            depth, has_op = 0, False
            for x, _ in t[s + 1:i]:
                depth += {"(": 1, ")": -1}.get(x, 0)
                has_op = has_op or (depth == 0 and x in BINARY)
            if has_op:
                found[" ".join(x for x, _ in t[s + 1:i] if x not in "()")].append(line)
    return found


def main(up_path, down_path):
    up = inline_aliases(null_compare(tokens(up_path)))
    down = inline_aliases(null_compare(tokens(down_path)))
    flat_up = [t for t in up if t[0] not in ("(", ")")]
    flat_down = [t for t in down if t[0] not in ("(", ")")]
    a, b = [w for w, _ in flat_up], [w for w, _ in flat_down]
    count = 0
    for tag, i1, i2, j1, j2 in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes():
        if tag == "equal":
            continue
        count += 1
        ul = flat_up[min(i1, len(flat_up) - 1)][1]
        dl = flat_down[min(j1, len(flat_down) - 1)][1]
        print(f"U{ul} D{dl} [{' '.join(b[max(0, j1 - 4):j1])}] "
              f"-{' '.join(a[i1:i2])[:240]} +{' '.join(b[j1:j2])[:240]}")
    print("hunks:", count)

    print("-- grouping")
    gu, gd = groups(up), groups(down)
    for side, one, other, text in (("upstream U", gu, gd, " ".join(b)),
                                   ("downstream D", gd, gu, " ".join(a))):
        for key, lines in one.items():
            if len(other.get(key, [])) < len(lines) and key in text:
                print(f"  only-{side} {lines[:3]} {key[:150]}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])

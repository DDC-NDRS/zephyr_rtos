# Copyright (c) 2026 NDR Solution (Thailand) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Standalone HTML from Markdown. Usage: python -I md2html.py INPUT.md OUTPUT.html (needs markdown-it-py)."""
import sys, html, re
from markdown_it import MarkdownIt
src, dst = sys.argv[1], sys.argv[2]
md = open(src, encoding="utf-8").read()
body = MarkdownIt("commonmark").enable("table").render(md)
css = """body{font:15px/1.5 -apple-system,Segoe UI,Helvetica,Arial,sans-serif;max-width:1100px;margin:2rem auto;padding:0 1rem;color:#1f2328}
h1,h2,h3,h4{line-height:1.25;margin:1.6em 0 .5em}h1{border-bottom:1px solid #d0d7de;padding-bottom:.3em}h2{border-bottom:1px solid #d0d7de;padding-bottom:.2em}
table{border-collapse:collapse;width:100%;margin:1em 0;display:block;overflow-x:auto}th,td{border:1px solid #d0d7de;padding:6px 10px;text-align:left;vertical-align:top}th{background:#f6f8fa}
td:last-child,th:last-child{white-space:nowrap}
code{font-family:Consolas,Menlo,monospace;font-size:90%;background:#eff1f3;padding:.15em .35em;border-radius:4px}
pre{background:#f6f8fa;padding:12px;overflow:auto;border-radius:6px}pre code{background:none;padding:0}
blockquote{margin:1em 0;padding:0 1em;color:#59636e;border-left:4px solid #d0d7de}ul{padding-left:1.6em}
@media (prefers-color-scheme:dark){body{background:#0d1117;color:#e6edf3}th{background:#161b22}th,td,h1,h2{border-color:#30363d}code,pre{background:#161b22}blockquote{color:#9198a1;border-color:#30363d}}"""
title = re.search(r"^# (.+)$", md, re.M).group(1)
open(dst, "w", encoding="utf-8", newline="\n").write(
    f'<!DOCTYPE html>\n<html lang="en">\n<head>\n<meta charset="utf-8">\n<meta name="viewport" content="width=device-width,initial-scale=1">\n<title>{html.escape(title)}</title>\n<style>\n{css}\n</style>\n</head>\n<body>\n{body}</body>\n</html>\n')

#!/usr/bin/env python3
"""Lightweight Doxygen input filter for Verilog-2001 RTL files.

Preserves top-of-file /** ... */ Doxygen blocks (converting @param lines into a
clean Markdown table so grouped port specs like `data_0..7` render without
Doxygen parameter-name warnings) and emits a C-style prototype for the module
declaration so Doxygen indexes modules, parameters, and ports cleanly.
"""

from __future__ import annotations

import os
import re
import sys


DOC_RE = re.compile(r"/\*\*.*?\*/", re.DOTALL)
MOD_RE = re.compile(r"\bmodule\s+([A-Za-z_][A-Za-z0-9_]*)\b")
PARAM_LINE_RE = re.compile(r"^\s*\*?\s*@param\s+(.+?)\s{2,}(.+)$")
PARAM_FALLBACK_RE = re.compile(r"^\s*\*?\s*@param\s+(\S+)\s+(.+)$")


def format_doc_block(block: str) -> tuple[str, str | None, str | None]:
    """Return (formatted_block, file_tag, brief_text) with @param table."""
    lines = block.splitlines()
    out_lines: list[str] = []
    params: list[tuple[str, str]] = []
    file_name: str | None = None
    brief_text: str | None = None

    for line in lines:
        stripped = line.strip()
        if stripped.startswith("/**") or stripped.endswith("*/"):
            continue
        clean = re.sub(r"^\s*\*\s?", "", line)
        m_file = re.match(r"^@file\s+(\S+)", clean)
        if m_file:
            file_name = m_file.group(1)
            continue
        m_brief = re.match(r"^@brief\s+(.*)$", clean)
        if m_brief and brief_text is None:
            brief_text = m_brief.group(1).strip()
        m_param = PARAM_LINE_RE.match(clean) or PARAM_FALLBACK_RE.match(clean)
        if m_param:
            params.append((m_param.group(1).strip(), m_param.group(2).strip()))
            continue
        out_lines.append(clean)

    # Trim trailing blank lines before appending the table.
    while out_lines and not out_lines[-1].strip():
        out_lines.pop()

    if params:
        out_lines.append("")
        out_lines.append("| Signal / Parameter | Description |")
        out_lines.append("|---|---|")
        for name, desc in params:
            name_cell = name.replace("|", r"\|")
            desc_cell = desc.replace("|", r"\|")
            out_lines.append(f"| `{name_cell}` | {desc_cell} |")

    formatted = ["/**"] + [f" * {ln}".rstrip() for ln in out_lines] + [" */"]
    return "\n".join(formatted), file_name, brief_text


def filter_verilog(path: str) -> str:
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()

    doc_blocks = DOC_RE.findall(text)
    mod_match = MOD_RE.search(text)
    mod_name = mod_match.group(1) if mod_match else os.path.splitext(os.path.basename(path))[0]

    emitted: list[str] = []
    main_doc: str | None = None
    file_name = os.path.basename(path)
    brief_text = f"Verilog module {mod_name}."

    for blk in doc_blocks:
        if "@defgroup" in blk:
            emitted.append(blk)
        elif main_doc is None:
            formatted, fn, br = format_doc_block(blk)
            main_doc = formatted
            if fn:
                file_name = fn
            if br:
                brief_text = br

    header = f"/**\n * @file {file_name}\n * @brief {brief_text}\n */"
    out = [header] + emitted
    if main_doc:
        out.append(main_doc)
    out.append(f"void {mod_name}(void);")
    return "\n\n".join(out) + "\n"


def main() -> int:
    if len(sys.argv) < 2:
        return 1
    sys.stdout.write(filter_verilog(sys.argv[1]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
'''
script to find and optionally replace param refs in rst files
'''

from __future__ import annotations

import re
from argparse import ArgumentParser

PARAM_RE = re.compile(r'(^|[,.\s])([A-Z][A-Z0-9]*_[A-Z0-9_]+)(?=[,\s]|\.(?!\w)|$)')
DIRECTIVE_RE = re.compile(r'^(\s*)\.\.\s+(?:([a-zA-Z0-9_-]+)::)?')
PROSE_DIRECTIVES = {'note', 'warning', 'tip'}
UNDERLINE_RE = re.compile(r'^([=\-~^"\'`:#*+])\1{2,}$')


def _indent_of(line: str) -> int:
    return len(line) - len(line.lstrip())


def _is_heading_line(lines: list[str], idx: int) -> bool:
    """Return True if lines[idx] is an RST section title followed by an underline."""
    if idx + 1 >= len(lines):
        return False
    title = lines[idx].strip()
    underline = lines[idx + 1].strip()
    return bool(title and UNDERLINE_RE.match(underline) and len(underline) >= len(title))


def process_file(filepath: str, change: bool = False) -> list[str]:
    """Find (and optionally wrap) uppercase parameter references in *filepath*."""
    print(f"Processing {filepath}")
    with open(filepath, encoding='utf-8') as f:
        lines = f.readlines()

    found: list[str] = []
    out_lines: list[str] = []
    changed = False
    skip_indent: int | None = None

    for idx, line in enumerate(lines):
        stripped = line.strip()
        if skip_indent is not None:
            if not stripped or _indent_of(line) > skip_indent:
                out_lines.append(line)
                continue
            skip_indent = None

        directive_match = DIRECTIVE_RE.match(line)
        if directive_match:
            directive_name = (directive_match.group(2) or '').lower()
            if directive_name not in PROSE_DIRECTIVES:
                skip_indent = _indent_of(line)
                out_lines.append(line)
                continue
        elif stripped.endswith('::'):
            skip_indent = _indent_of(line)
            out_lines.append(line)
            continue

        if _is_heading_line(lines, idx) or stripped.startswith('|'):
            out_lines.append(line)
            continue

        def _replace(match: re.Match[str]) -> str:
            nonlocal changed
            lead, param = match.group(1), match.group(2)
            raw = f"{lead}{param}"
            if raw not in found:
                found.append(raw)
            if change:
                wrapped = f"{lead}:ref:`{param}<{param}>`"
                print(f"Replaced [{param}] with [:ref:`{param}<{param}>`]")
                changed = True
                return wrapped
            print(f"Found [{param}]")
            return raw

        out_lines.append(PARAM_RE.sub(_replace, line))

    if changed:
        with open(filepath, 'w', encoding='utf-8') as f:
            f.writelines(out_lines)
    return found


def main():
    """CLI entry point for finding and wrapping parameter references."""
    parser = ArgumentParser('find and optionally replace parameters')
    parser.add_argument("--change", action='store_true', help="change matches to use param markup")
    parser.add_argument("files", nargs='+')
    args = parser.parse_args()

    for filepath in args.files:
        process_file(filepath, change=args.change)


if __name__ == "__main__":
    main()

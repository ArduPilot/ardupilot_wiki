#!/usr/bin/env python3
'''
script to find and optionally replace param refs in rst files
'''

from __future__ import annotations

import re
from argparse import ArgumentParser

PARAM_RE = re.compile(r'([,.\s])([A-Z][A-Z0-9]*_[A-Z0-9_]+)(?=[,.\s])')
DIRECTIVE_RE = re.compile(r'^(\s*)\.\.\s+')


def _indent_of(line: str) -> int:
    return len(line) - len(line.lstrip())


def process_file(filepath: str, change: bool = False) -> list[str]:
    """Find (and optionally wrap) uppercase parameter references in *filepath*."""
    print(f"Processing {filepath}")
    with open(filepath, encoding='utf-8') as f:
        lines = f.readlines()

    found: list[str] = []
    out_lines: list[str] = []
    changed = False
    skip_indent: int | None = None

    for line in lines:
        stripped = line.strip()
        if skip_indent is not None:
            if not stripped or _indent_of(line) > skip_indent:
                out_lines.append(line)
                continue
            skip_indent = None

        if DIRECTIVE_RE.match(line) or stripped.endswith('::'):
            skip_indent = _indent_of(line)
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

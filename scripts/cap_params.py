#!/usr/bin/env python3
'''
script to find and optionally replace param refs in rst files
'''

from __future__ import annotations

import re
from argparse import ArgumentParser

PARAM_RE = re.compile(r'([,.\s])([A-Z][A-Z0-9]*_[A-Z0-9_]+)([,.\s])')


def process_file(filepath: str, change: bool = False) -> list[str]:
    """Find (and optionally wrap) uppercase parameter references in *filepath*."""
    print(f"Processing {filepath}")
    with open(filepath, encoding='utf-8') as f:
        txt = f.read()

    matches = list(dict.fromkeys(PARAM_RE.findall(txt)))
    changed = False
    for lead, param, trail in matches:
        raw = f"{lead}{param}{trail}"
        wrapped = f"{lead}:ref:`{param}<{param}>`{trail}"
        if change:
            txt = txt.replace(raw, wrapped)
            changed = True
            print(f"Replaced [{raw}] with [{wrapped}]")
        else:
            print(f"Found [{raw}]")
    if changed:
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(txt)
    return [f"{lead}{param}{trail}" for lead, param, trail in matches]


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

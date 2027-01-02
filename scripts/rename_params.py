#!/usr/bin/env python3
'''
Tool to rename parameters in rst files

examples:
    do all files: scripts/rename_params.py data/plane4.5-parmchange.txt . --recurse
    do a specific file: scripts/rename_params.py data/plane4.5-parmchange.txt plane/source/docs/tuning-quickstart.rst
    do one directory: scripts/rename_params.py data/plane4.5-parmchange.txt plane/source/docs
'''

import glob
import os
import re
from argparse import ArgumentParser
from pathlib import Path


def load_param_map(fname):
    """Load old->new parameter name mappings from *fname*."""
    with open(fname, encoding="utf-8") as f:
        lines = f.readlines()
    ret = {}
    for line in lines:
        if line.startswith("#"):
            # allow comments
            continue
        a = line.split()
        if len(a) != 2:
            print(f"Bad line {line}")
            continue
        ret[a[1]] = a[0]
    return ret


def process_file(fname, param_map, nonref=False, verbose=False):
    """Rename parameters in *fname* according to *param_map*."""
    resolved = Path(fname).resolve()
    parts = resolved.parent.parts
    in_common_docs = any(parts[i:i + 3] == ("common", "source", "docs") for i in range(len(parts) - 2))
    if resolved.name.startswith("common-") and not in_common_docs:
        if verbose:
            print(f"Skipping common file {fname}")
        return False
    if not param_map:
        return False

    with open(fname, encoding="utf-8") as f:
        txt = f.read()

    orig_txt = txt
    # Sort longest-first so prefix-sharing parameter names don't collide.
    ordered_names = sorted(param_map, key=len, reverse=True)
    escaped = "|".join(re.escape(name) for name in ordered_names)

    if nonref:
        # Single-pass regex prevents chained replacements (e.g. A -> B then B -> C).
        pattern = re.compile(
            rf":ref:`(?P<ref_space>{escaped})\s+<(?P=ref_space)>`"
            rf"|:ref:`(?P<ref_tight>{escaped})<(?P=ref_tight)>`"
            rf"|(?<![A-Za-z0-9_])(?P<bare>{escaped})(?![A-Za-z0-9_])"
        )

        def _replace(match):
            if match.group("ref_space") is not None:
                new_name = param_map[match.group("ref_space")]
                return f":ref:`{new_name} <{new_name}>`"
            if match.group("ref_tight") is not None:
                new_name = param_map[match.group("ref_tight")]
                return f":ref:`{new_name}<{new_name}>`"
            return param_map[match.group("bare")]

        txt = pattern.sub(_replace, txt)
    else:
        pattern = re.compile(
            rf":ref:`(?P<ref_space>{escaped})\s+<(?P=ref_space)>`"
            rf"|:ref:`(?P<ref_tight>{escaped})<(?P=ref_tight)>`"
        )

        def _replace_ref(match):
            if match.group("ref_space") is not None:
                new_name = param_map[match.group("ref_space")]
                return f":ref:`{new_name} <{new_name}>`"
            new_name = param_map[match.group("ref_tight")]
            return f":ref:`{new_name}<{new_name}>`"

        txt = pattern.sub(_replace_ref, txt)

    if txt == orig_txt:
        return False
    print(f"Updating {fname}")
    with open(fname, "w", encoding="utf-8") as f:
        f.write(txt)
    return True


def main():
    """CLI entry point for renaming parameters across RST files."""
    parser = ArgumentParser(description="parameter conversion tool")

    parser.add_argument("--recurse", default=False, action='store_true', help="recurse into subdirectories")
    parser.add_argument("--nonref", default=False, action='store_true', help="include non-ref instances")
    parser.add_argument("--verbose", default=False, action='store_true', help="verbose messages")
    parser.add_argument("param_map", default=None, help="parameter map file")
    parser.add_argument("files", nargs="+", default=None, help="directories or files")

    args = parser.parse_args()

    param_map = load_param_map(args.param_map)
    print(f"Loaded param map for {len(param_map)} parameters")

    for fname in args.files:
        if os.path.isfile(fname):
            process_file(fname, param_map, nonref=args.nonref, verbose=args.verbose)
        elif os.path.isdir(fname):
            if args.recurse:
                for root, _dirs, files in os.walk(fname):
                    for file in files:
                        if file.endswith(".rst"):
                            process_file(os.path.join(root, file), param_map, nonref=args.nonref, verbose=args.verbose)
            else:
                for f in glob.glob(os.path.join(fname, "*.rst")):
                    process_file(f, param_map, nonref=args.nonref, verbose=args.verbose)


if __name__ == "__main__":
    main()

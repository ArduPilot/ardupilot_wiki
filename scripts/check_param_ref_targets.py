#!/usr/bin/env python3
"""Check that a parameter cross-reference points at the parameter it names.

The generated parameter pages anchor each parameter on its own name, and
append ``__<library>`` only when the same name is defined in more than one
library (see ``rstemit.py`` in the ardupilot repo). So both halves of a
reference describe the same parameter::

    .. Good:
       :ref:`H_SW2_H3_SV1_POS<H_SW2_H3_SV1_POS>`
       :ref:`H_SW_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`

    .. Bad (label and target are different parameters):
       :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`

Sphinx cannot catch the bad form: the target exists, so the build passes
and the page quietly links the reader to the wrong parameter.

Only references whose label and target both look like parameter names are
checked, so a parameter linked to a prose page anchor is left alone.
"""

import argparse
import pathlib
import re
import sys

REF_RE = re.compile(r":ref:`([^`<>]*?)\s*<([^`<>]+?)>`", re.DOTALL)

PARAM_RE = re.compile(r"^[A-Z][A-Z0-9]*_[A-Z0-9_]+$")


def target_parameter(target: str) -> str:
    """The parameter name an anchor refers to, or "" if it is not one.

    Drops an intersphinx prefix the way rstemit.py does, then the
    ``__<library>`` suffix it adds for a duplicated parameter.
    """
    name = target.split(":")[-1].split("__", 1)[0]
    return name if PARAM_RE.match(name) else ""


def mismatches(path: pathlib.Path):
    """Yield (line number, label, target) for every mismatched reference."""
    text = path.read_text(encoding="utf-8", errors="replace")
    for match in REF_RE.finditer(text):
        label = " ".join(match.group(1).split())
        target = " ".join(match.group(2).split())
        if not PARAM_RE.match(label):
            continue
        named = target_parameter(target)
        if not named or named == label:
            continue
        yield text.count("\n", 0, match.start()) + 1, label, target


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("files", nargs="+", type=pathlib.Path)
    args = parser.parse_args()

    failures = 0
    for path in args.files:
        if path.suffix.lower() != ".rst":
            continue
        for number, label, target in mismatches(path):
            failures += 1
            print(f"{path}:{number}: reference labelled {label} points at "
                  f"{target}, which is a different parameter")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())

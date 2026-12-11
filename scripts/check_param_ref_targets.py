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
References shown as examples inside a comment, a code or literal block or
an inline literal are skipped, since none of them render as a link.
"""

import argparse
import pathlib
import re
import sys

REF_RE = re.compile(r":ref:`([^`<>]*?)\s*<([^`<>]+?)>`", re.DOTALL)

PARAM_RE = re.compile(r"^[A-Z][A-Z0-9]*_[A-Z0-9_]+$")

CODE_RE = re.compile(r"^\.\.\s+(?:code|code-block)::")
DIRECTIVE_RE = re.compile(r"^\.\.\s+(?:\|[^|]+\|\s+)?[\w.-]+::")
FOOTNOTE_RE = re.compile(r"^\.\.\s+\[[^\]]+\]")
INLINE_LITERAL_RE = re.compile(r"``.+?``", re.DOTALL)


def indent_of(line: str) -> int:
    return len(line) - len(line.lstrip())


def opens_literal(line: str) -> bool:
    """A block whose body never reaches the built page: a code directive or
    a true comment. Other directives still build, and so do footnotes and
    citations, whose bodies are ordinary text."""
    text = line.strip()
    if text == "..":
        return True
    if text.startswith(".. "):
        if CODE_RE.match(text):
            return True
        if FOOTNOTE_RE.match(text):
            return False
        return not DIRECTIVE_RE.match(text)
    return text.endswith("::")


def opener_renders(line: str) -> bool:
    """Whether the line that opens the block is itself built.

    A paragraph ending in ``::`` renders; a comment or code directive does not.
    """
    return not line.strip().startswith("..")


def blank_literals(text: str) -> str:
    """The text with every inline literal blanked, newlines kept in place."""
    def blank(match):
        return "".join("\n" if ch == "\n" else " " for ch in match.group(0))

    return INLINE_LITERAL_RE.sub(blank, text)


def live_text(lines) -> str:
    """The file with everything that never renders blanked out.

    One line in, one line out, so a newline count into the result still
    gives the line number it came from.
    """
    kept = []
    skip = None       # indent of the block body being skipped
    pending = None    # indent of an opener whose body has not started yet
    for line in lines:
        blank = not line.strip()
        if pending is not None and not blank:
            if indent_of(line) > pending:
                skip, pending = indent_of(line), None
            else:
                pending = None
        if skip is not None:
            if blank or indent_of(line) >= skip:
                kept.append("")
                continue
            skip = None
        if opens_literal(line):
            pending = indent_of(line)
            kept.append(line if opener_renders(line) else "")
            continue
        kept.append(line)
    return blank_literals("\n".join(kept))


def target_parameter(target: str) -> str:
    """The parameter name an anchor refers to, or "" if it is not one.

    Drops an intersphinx prefix the way rstemit.py does, then the
    ``__<library>`` suffix it adds for a duplicated parameter.
    """
    name = target.split(":")[-1].split("__", 1)[0]
    return name if PARAM_RE.match(name) else ""


def mismatches(path: pathlib.Path):
    """Yield (line number, label, target) for every mismatched reference."""
    text = live_text(path.read_text(encoding="utf-8",
                                    errors="replace").splitlines())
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

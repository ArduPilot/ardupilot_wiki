"""Tests for scripts/check_raw_images.py."""

import io
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.check_raw_images import main, missing, raw_images  # noqa: E402


class TestCheckRawImages(unittest.TestCase):
    def _write_rst(self, tmp: Path, content: str, name: str = "page.rst") -> Path:
        path = tmp / name
        path.write_text(content, encoding="utf-8")
        return path

    def test_single_line_undeclared_is_flagged(self):
        content = '.. raw:: html\n\n    <img src="../_images/test.png">\n'
        with tempfile.TemporaryDirectory() as td:
            path = self._write_rst(Path(td), content)
            self.assertEqual(list(raw_images(content.splitlines())), [(3, "test.png")])
            self.assertEqual(list(missing(path)), [(3, "test.png")])

    def test_single_line_declared_by_image_or_figure_passes(self):
        for directive in ("image", "figure"):
            with self.subTest(directive=directive), tempfile.TemporaryDirectory() as td:
                content = (
                    f".. {directive}:: ../../../images/test.png\n"
                    "    :scale: 0%\n\n"
                    ".. raw:: html\n\n"
                    '    <img src="../_images/test.png">\n'
                )
                path = self._write_rst(Path(td), content)
                self.assertEqual(list(missing(path)), [])

    def test_multiline_img_attribute_wrapped_is_flagged(self):
        content = (
            ".. raw:: html\n\n"
            "    <img\n"
            '        class="vehicle-image"\n'
            '        src="../_images/test.png"\n'
            "    >\n"
        )
        with tempfile.TemporaryDirectory() as td:
            path = self._write_rst(Path(td), content)
            self.assertEqual(list(raw_images(content.splitlines())), [(3, "test.png")])
            self.assertEqual(list(missing(path)), [(3, "test.png")])

    def test_multiline_img_inside_anchor_or_wrapped_after_attrs(self):
        content = (
            ".. raw:: html\n\n"
            '    <img alt="Board"\n'
            '        src="../_images/board.png">\n'
            '    <a href="mailto:user@example.com"><img\n'
            '        alt="LOGO" src="../_images/ElectricKite.png" style="width: 90px;" /></a>\n'
        )
        with tempfile.TemporaryDirectory() as td:
            path = self._write_rst(Path(td), content)
            self.assertEqual(
                list(missing(path)),
                [(3, "board.png"), (5, "ElectricKite.png")],
            )

    def test_multiline_img_declared_passes(self):
        content = (
            ".. image:: ../../../images/logos/test.png\n"
            "    :scale: 0%\n\n"
            ".. raw:: html\n\n"
            "    <img\n"
            '        class="vehicle-image"\n'
            '        src="../_images/test.png"\n'
            "    >\n"
        )
        with tempfile.TemporaryDirectory() as td:
            path = self._write_rst(Path(td), content)
            self.assertEqual(list(raw_images(content.splitlines())), [(6, "test.png")])
            self.assertEqual(list(missing(path)), [])

    def test_multiline_img_at_eof_without_trailing_newline(self):
        content = (
            ".. raw:: html\n\n"
            "    <img\n"
            '        class="vehicle-image"\n'
            '        src="../_images/eof.png">'
        )
        with tempfile.TemporaryDirectory() as td:
            path = self._write_rst(Path(td), content)
            self.assertEqual(list(missing(path)), [(3, "eof.png")])

    def test_exact_line_numbers_with_blank_lines_inside_raw_block(self):
        content = (
            "Title\n"
            "=====\n\n"
            ".. raw:: html\n\n"
            "    <p>intro</p>\n\n"
            '    <img src="../_images/first.png">\n\n'
            "    <img\n"
            '        alt="second"\n'
            '        src="../_images/second.png">\n'
        )
        self.assertEqual(
            list(raw_images(content.splitlines())),
            [(8, "first.png"), (10, "second.png")],
        )

    def test_multiple_images_same_line_different_lines_and_mixed(self):
        content = (
            ".. raw:: html\n\n"
            '    <img src="../_images/one.png"><img src="../_images/two.png">\n'
            "    <img\n"
            '        alt="three"\n'
            '        src="../_images/three.png">\n'
            '    <img alt="four" src="../_images/four.png">\n'
        )
        self.assertEqual(
            list(raw_images(content.splitlines())),
            [(3, "one.png"), (3, "two.png"), (4, "three.png"), (7, "four.png")],
        )

    def test_quote_styles_and_attribute_order(self):
        content = (
            ".. raw:: html\n\n"
            '    <img src="../_images/dq_first.png" alt="a">\n'
            "    <img alt='b' src='../_images/sq_after.png'>\n"
            "    <img\n"
            "        alt='c'\n"
            "        src='../_images/sq_multi.png'>\n"
        )
        self.assertEqual(
            list(raw_images(content.splitlines())),
            [(3, "dq_first.png"), (4, "sq_after.png"), (5, "sq_multi.png")],
        )

    def test_block_termination_by_text_and_consecutive_raw_blocks(self):
        content = (
            ".. raw:: html\n\n"
            "    <img\n"
            '        src="../_images/block1.png">\n\n'
            "Normal paragraph terminates the first raw block.\n\n"
            ".. raw:: html\n\n"
            '    <img src="../_images/block2.png">\n'
            ".. raw:: html\n\n"
            "    <img\n"
            '        src="../_images/block3.png">\n'
        )
        self.assertEqual(
            list(raw_images(content.splitlines())),
            [(3, "block1.png"), (10, "block2.png"), (13, "block3.png")],
        )

    def test_nested_note_case_insensitive_and_substitution_directives(self):
        content = (
            ".. note::\n\n"
            "   .. raw:: html\n\n"
            "      <img\n"
            '          src="../_images/nested.png">\n\n'
            ".. RAW:: HTML\n\n"
            "   <img\n"
            '       src="../_images/upper.png">\n\n'
            ".. |badge| raw:: html\n\n"
            "   <img\n"
            '       src="../_images/sub.png">\n'
        )
        self.assertEqual(
            list(raw_images(content.splitlines())),
            [(5, "nested.png"), (10, "upper.png"), (15, "sub.png")],
        )

    def test_rst_comments_code_blocks_and_literal_blocks_skipped(self):
        content = (
            ".. commented out\n\n"
            "   .. raw:: html\n\n"
            '      <img src="../_images/commented.png">\n\n'
            "..\n\n"
            "   .. raw:: html\n\n"
            "      <img\n"
            '          src="../_images/bare_comment.png">\n\n'
            ".. code-block:: rst\n\n"
            "   .. raw:: html\n\n"
            '      <img src="../_images/code_block.png">\n\n'
            "Example::\n\n"
            "   .. raw:: html\n\n"
            "      <img\n"
            '          src="../_images/literal.png">\n\n'
            "Example\n\n"
            "::\n\n"
            "   .. raw:: html\n\n"
            '      <img src="../_images/standalone_literal.png">\n\n'
            ".. raw:: html\n\n"
            '   <img src="../_images/real_after.png">\n'
        )
        self.assertEqual(list(raw_images(content.splitlines())), [(37, "real_after.png")])

    def test_non_images_paths_ignored(self):
        content = (
            ".. raw:: html\n\n"
            '    <img src="https://example.com/logo.png">\n'
            "    <img\n"
            '        src="../../../images/diagram.png">\n'
        )
        self.assertEqual(list(raw_images(content.splitlines())), [])

    def test_main_exit_codes_and_output(self):
        bad = (
            ".. raw:: html\n\n"
            "    <img\n"
            '        class="vehicle-image"\n'
            '        src="../_images/test.png">\n'
        )
        good = ".. image:: ../../../images/test.png\n\n" + bad
        with tempfile.TemporaryDirectory() as td:
            bad_path = self._write_rst(Path(td), bad, "bad.rst")
            good_path = self._write_rst(Path(td), good, "good.rst")

            out_bad = io.StringIO()
            with patch("sys.argv", ["check_raw_images.py", str(bad_path)]), redirect_stdout(out_bad):
                rc_bad = main()
            self.assertEqual(rc_bad, 1)
            self.assertIn(f"{bad_path}:3: raw html uses test.png", out_bad.getvalue())

            out_good = io.StringIO()
            with patch("sys.argv", ["check_raw_images.py", str(good_path)]), redirect_stdout(out_good):
                rc_good = main()
            self.assertEqual(rc_good, 0)
            self.assertEqual(out_good.getvalue(), "")


if __name__ == "__main__":
    unittest.main()

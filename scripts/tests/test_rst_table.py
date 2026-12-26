"""Unit tests for rst_table.py."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import rst_table  # noqa: E402


class TestRstTable(unittest.TestCase):
    """Tests for RST table generation helpers."""

    def test_longest_line_in_string(self):
        self.assertEqual(rst_table.longest_line_in_string(""), 0)
        self.assertEqual(rst_table.longest_line_in_string("abc"), 3)
        self.assertEqual(rst_table.longest_line_in_string("a\nlonger\nbb"), 6)

    def test_tablify_longest_row_length(self):
        rows = [["a", "b"], ["c", "d", "e"]]
        self.assertEqual(rst_table.tablify_longest_row_length(rows, None, None), 3)
        self.assertEqual(rst_table.tablify_longest_row_length(rows, ["r1", "r2"], None), 4)
        self.assertEqual(rst_table.tablify_longest_row_length([["a"]], None, ["h1", "h2"]), 2)

    def test_tablify_basic_no_headings(self):
        result = rst_table.tablify([["a", "bb"], ["ccc", "d"]])
        expected = (
            "+-----+----+\n"
            "| a   | bb |\n"
            "+-----+----+\n"
            "| ccc | d  |\n"
            "+-----+----+\n"
        )
        self.assertEqual(result, expected)

    def test_tablify_with_headings(self):
        result = rst_table.tablify([["1", "2"]], headings=["Col1", "Col2"])
        expected = (
            "+------+------+\n"
            "| Col1 | Col2 |\n"
            "+======+======+\n"
            "| 1    | 2    |\n"
            "+------+------+\n"
        )
        self.assertEqual(result, expected)

    def test_tablify_with_headings_and_rowheadings(self):
        result = rst_table.tablify(
            [["val1", "val2"]],
            headings=["H1", "H2"],
            rowheadings=["Row1"],
        )
        expected = (
            "+------+------+------+\n"
            "|      # H1   | H2   |\n"
            "+======+======+======+\n"
            "| Row1 # val1 | val2 |\n"
            "+------+------+------+\n"
        )
        self.assertEqual(result, expected)

    def test_tablify_multiline_and_empty_cells(self):
        result = rst_table.tablify([["line1\nline2", ""]])
        expected = (
            "+-------+--+\n"
            "| line1 |  |\n"
            "| line2 |  |\n"
            "+-------+--+\n"
        )
        self.assertEqual(result, expected)


if __name__ == "__main__":
    unittest.main()

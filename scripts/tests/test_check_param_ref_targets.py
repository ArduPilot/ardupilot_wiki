"""Tests for scripts/check_param_ref_targets.py.

    python3 scripts/tests/test_check_param_ref_targets.py
"""
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_param_ref_targets import mismatches  # noqa: E402

failures = 0


def check(name, ok, detail=""):
    global failures
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"   {detail}" if detail else ""))
    if not ok:
        failures += 1


def flagged(rst):
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "page.rst"
        path.write_text(rst, encoding="utf-8")
        return [number for number, _, _ in mismatches(path)]


check("a plain reference to its own anchor passes",
      flagged("- :ref:`H_SW2_H3_SV1_POS<H_SW2_H3_SV1_POS>`\n") == [])
check("a library-qualified anchor for the same parameter passes",
      flagged("- :ref:`H_SW_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [])
check("an intersphinx prefix on the same parameter passes",
      flagged("- :ref:`FRAME_CLASS<copter:FRAME_CLASS>`\n") == [])
check("a space before the angle bracket passes",
      flagged("- :ref:`H_CYC_MAX <H_CYC_MAX>`\n") == [])

check("a label linked to a different parameter is flagged",
      flagged("- :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [1])
check("the wrong library suffix alone is not enough to pass",
      flagged("- :ref:`BATT_VOLT_PIN<BATT2_VOLT_PIN__AP_BattMonitor_Analog>`\n") == [1])
check("an intersphinx prefix does not hide a mismatch",
      flagged("- :ref:`FRAME_CLASS<copter:FRAME_TYPE>`\n") == [1])

check("a parameter linked to a prose page anchor is left alone",
      flagged("- :ref:`FS_TEMP_ENABLE<internal-temperature-failsafe>`\n") == [])
check("a parameter linked to a MAVLink command anchor is left alone",
      flagged("- :ref:`DO_LAND_START<mav_cmd_do_land_start>`\n") == [])
check("a prose label is left alone",
      flagged("- :ref:`the tuning guide<H_SW_TYPE>`\n") == [])
check("a reference without an explicit target is left alone",
      flagged("- :ref:`H_SW2_H3_SV1_POS`\n") == [])

check("the reported line is the one the reference starts on",
      flagged("intro\n\nmore text\n\n- :ref:`H_SW2_TYPE<H_SW_TYPE__AP_MotorsHeli_Dual>`\n") == [5])
check("a reference wrapped over two lines is still flagged",
      flagged("see :ref:`H_SW2_H3_SV2_POS\n"
              "<H_SW_H3_SV2_POS__AP_MotorsHeli_Dual>` for the second swash\n") == [1])
check("several mismatches in one file are all reported",
      flagged("- :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n"
              "- :ref:`H_SW2_H3_SV2_POS<H_SW_H3_SV2_POS__AP_MotorsHeli_Dual>`\n") == [1, 2])

check("a reference inside a comment is skipped",
      flagged(".. showing the bad form:\n"
              "   :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [])
check("a reference inside a code block is skipped",
      flagged(".. code-block:: rst\n"
              "\n"
              "    :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [])
check("a reference inside a double colon literal block is skipped",
      flagged("For example::\n"
              "\n"
              "    :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [])
check("a reference inside an inline literal is skipped",
      flagged("write it as ``:ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>` `` in the page\n") == [])
check("a real reference after a code block is still flagged",
      flagged(".. code-block:: rst\n"
              "\n"
              "    :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n"
              "\n"
              "- :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [5])
check("a reference on the paragraph that opens a literal block still counts",
      flagged("see :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`::\n"
              "\n"
              "    indented example text\n") == [1])

check("a reference in a footnote is checked",
      flagged(".. [1] a note holding :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [1])
check("a reference in a citation is checked",
      flagged(".. [CIT] a citation holding :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [1])
check("a reference inside parsed-literal is checked",
      flagged(".. parsed-literal::\n"
              "\n"
              "    :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n") == [3])
check("the paragraph after a literal block in a list item is checked",
      flagged("- Example::\n"
              "\n"
              "      indented literal body\n"
              "\n"
              "  :ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>` still in the item\n") == [5])
check("an inline literal wrapped over two lines is skipped",
      flagged("write it as ``:ref:`H_SW2_H3_SV1_POS<H_SW_H3_SV1_POS__AP_MotorsHeli_Dual>`\n"
              "spanning two lines`` in the page\n") == [])

print(f"\n{'all checks passed' if not failures else str(failures) + ' CHECK(S) FAILED'}\n")
sys.exit(1 if failures else 0)

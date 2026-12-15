"""RESULTS.md is generated from saved data and must keep its honesty caveats."""

import os
import shutil

import pytest

from analysis import make_results


def test_results_page_regenerates_with_caveats(tmp_path, monkeypatch):
    src = os.path.abspath("results/data")
    if not os.path.isdir(src):
        pytest.skip("no saved results")
    (tmp_path / "results").mkdir()
    shutil.copytree(src, tmp_path / "results" / "data")
    monkeypatch.chdir(tmp_path)
    make_results.main()
    text = (tmp_path / "RESULTS.md").read_text()
    for must in ("Simulation results, not road results", "placeholder", "Both vehicles must be equipped",
                 "stress case", "Early releases", "Known limitations", "## 1. Penetration sweep",
                 "## 2. Scenario suite", "## 3. Override suspension sweep"):
        assert must in text
    assert "**0** in 60 runs" in text

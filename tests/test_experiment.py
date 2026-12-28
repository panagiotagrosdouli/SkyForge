import json

from skyforge.config import ExperimentConfig
from skyforge.experiment import run_experiment


def test_end_to_end_experiment(tmp_path):
    results = run_experiment(ExperimentConfig(orbit_views=6), tmp_path)
    assert set(results["methods"]) == {"orbit", "lawnmower"}
    assert json.loads((tmp_path / "results.json").read_text())["methods"]["orbit"]
    assert (tmp_path / "orbit.ply").exists()
    assert (tmp_path / "orbit" / "telemetry.csv").exists()

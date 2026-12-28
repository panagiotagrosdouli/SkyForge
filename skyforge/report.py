"""Optional visual report generation for experiment outputs."""

from __future__ import annotations

import json
from pathlib import Path


def create_report(results_path: str | Path, output_path: str | Path) -> Path:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:  # pragma: no cover - optional dependency
        raise RuntimeError("report generation requires optional dependency: pip install matplotlib") from exc
    results = json.loads(Path(results_path).read_text(encoding="utf-8"))
    methods = results["methods"]
    names = list(methods)
    lengths = [methods[name]["trajectory"]["path_length"] for name in names]
    points = [methods[name]["reconstruction"]["points"] for name in names]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    axes[0].bar(names, lengths, color="#3973ac")
    axes[0].set_title("Trajectory length")
    axes[0].set_ylabel("metres (baseline units)")
    axes[1].bar(names, points, color="#4c9f70")
    axes[1].set_title("Reconstructed points")
    axes[1].set_ylabel("points")
    fig.tight_layout()
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)
    return output

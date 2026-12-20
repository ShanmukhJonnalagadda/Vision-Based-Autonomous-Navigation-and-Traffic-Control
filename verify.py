"""Recompute the published summary without loading any robot modules."""
import csv
import math
from pathlib import Path

root = Path(__file__).resolve().parent / "results"
with (root / "trial_summary.csv").open() as f:
    trials = list(csv.DictReader(f))
for row in trials:
    path, = (root / "logs").glob("*_" + row["trial"] + ".csv")
    with path.open() as f:
        samples = list(csv.DictReader(f))
    errors = [abs(float(s["Path_Error"])) for s in samples]
    n = len(errors)
    metrics = dict(MAE_px=sum(errors)/n,
                   RMSE_px=math.sqrt(sum(x*x for x in errors)/n),
                   max_abs_error_px=max(errors))
    if n != int(row["logged_rows"]) or any(
        abs(v-float(row[k])) > 1e-6 for k,v in metrics.items()
    ):
        raise ValueError(f"Summary mismatch in {path.name}")
    print(row["trial"], n, *(f"{v:.3f}" for v in metrics.values()), samples[-1]["State"])
print(f"Verified {len(trials)} trials")

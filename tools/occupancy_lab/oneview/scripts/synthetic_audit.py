"""Generate deterministic T3-2 image trials and hidden-transition labels."""
import csv
from collections import Counter
from pathlib import Path

import numpy as np
from test_one_view import replay

OUT = Path(__file__).resolve().parents[1] / "results"


def image_trials():
    rng = np.random.default_rng(20261215)
    for i in range(20):
        colour = tuple(map(int, rng.integers(0, 256, 3)))
        for occupied in (False, True):
            for hidden in ("side", "top", "both"):
                seed = 2 * i + int(occupied)
                trace = []
                state, _, _ = replay(hidden, occupied, colour, seed, trace=trace)
                expected = "OCCUPIED" if occupied else "AVAILABLE"
                result = "hold" if state in ("UNKNOWN", "PENDING") else (
                    "correct" if state == expected else "wrong")
                yield (hidden, seed, *colour, expected, state, "|".join(trace), result)


def transitions():
    with (OUT / "legacy/labels.csv").open() as source:
        rows = [r for r in csv.DictReader(source)
                if r["phase"] == "near" and r["case"] == "full"]
    assert len(rows) == 20
    for switch in range(1, 10):
        for row in rows:
            t, initial = int(row["second"]), int(row["true_occupied"])
            assert row["fused"] == "UNKNOWN"
            estimate = int(row["estimate"] == "OCCUPIED")
            assert row["estimate"] and estimate == initial
            truth = initial ^ int(t >= switch)
            yield (initial, switch, t, truth, estimate, int(estimate != truth))


def save(name, header, records):
    with (OUT / name).open("w", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(header.split())
        writer.writerows(records)


if __name__ == "__main__":
    images = list(image_trials())
    labels = list(transitions())
    print(Counter((r[0], r[5], r[-1]) for r in images))
    save("synthetic_views.csv", "hidden seed B G R truth observed trace result", images)
    save("synthetic_switch.csv", "initial switch_s second truth estimate wrong", labels)
    for limit in (0, 2, 4, 6, 10):
        shown = [r for r in labels if r[2] < limit]
        print(limit, "wrong", sum(r[-1] for r in shown), "held", len(labels)-len(shown))

"""Check the synthetic interface example. No device or JNI library required."""
import csv
from pathlib import Path

root = Path(__file__).resolve().parent / "example"

def read(name, columns, rows):
    with (root / (name + ".csv")).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        assert len(reader.fieldnames) == columns, name
        result = list(reader)
    assert len(result) == rows, name
    assert all(None not in r and None not in r.values() for r in result), name
    return result

imu = read("imu", 22, 21)
nav = read("navigation", 23, 21)
gps = read("gnss", 14, 3)
perf = read("performance", 17, 2)
used = []
for idx, (a, n) in enumerate(zip(imu, nav)):
    assert all(a[k] == n[k] for k in ("segment", "frame", "elapsed_ns", "utc_ms"))
    assert int(n["frame"]) == idx and int(n["segment"]) == 0
    assert int(n["elapsed_ns"]) == 10_000_000_000 + idx * 100_000_000
    assert int(n["utc_ms"]) == 1_700_000_000_000 + idx * 100
    assert bool(a["init_az"]) == (idx == 0)
    assert bool(a["prior_length"]) == (idx == 0)
    if n["fix_elapsed_ns"]:
        used.append(n["fix_elapsed_ns"])
assert used == [g["aligned_ns"] for g in gps]
assert all(0 < int(g["aligned_ns"]) <= int(g["received_ns"]) for g in gps)
assert int(perf[-1]["frames"]) == len(nav)
print("PASS | 4 CSV files | 76 columns | 21 aligned frames | 3 GNSS updates")

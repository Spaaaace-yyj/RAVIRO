#!/usr/bin/env python3
"""End-to-end capture/replay contract; no ROS dependency."""
import csv
import pathlib
import subprocess
import sys
import tempfile


def run(args, expected=0):
    p = subprocess.run([str(x) for x in args], text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    print(p.stdout)
    if p.returncode != expected:
        raise RuntimeError(f"expected exit {expected}, got {p.returncode}")


def main():
    test, replay = sys.argv[1:3]
    with tempfile.TemporaryDirectory(prefix="raviro_p27_") as temp:
        root = pathlib.Path(temp)
        cap = root / "capture.txt"
        run([test, cap])
        rows = {}
        for mode in ("three", "stereo"):
            out = root / (mode + ".csv")
            run([replay, cap, out] + (["--stereo-only"] if mode == "stereo" else []))
            with out.open() as f:
                rows[mode] = list(csv.DictReader(f))
            assert len(rows[mode]) > 100
            assert not (root / (mode + ".csv.partial")).exists()
        assert [r["t"] for r in rows["three"]] == [r["t"] for r in rows["stereo"]]
        assert sum(int(r["mono_tracks"]) for r in rows["three"]) > 0
        assert sum(int(r["mono_tracks"]) for r in rows["stereo"]) == 0
        # New modes must preserve the timestamps and valid capture protocol.
        for name, flags in (("stationary", ["--stationary-rotation"]),
                            ("temporal", ["--temporal-tracks"]),
                            ("walk", ["--gyro-walk-scale", ".25"])):
            out = root / (name + ".csv")
            run([replay, cap, out] + flags)
            with out.open() as f:
                extra = list(csv.DictReader(f))
            assert [r["t"] for r in extra] == [r["t"] for r in rows["three"]]
            assert all(r["zupt"] in ("0", "1") and r["still_rotation"] in ("0", "1") for r in extra)
            assert all(int(r["still_rotation"]) <= int(r["zupt"]) for r in extra)
        assert not any(int(r["zupt"]) or int(r["still_rotation"]) for r in rows["three"])
        run([replay, cap, root / "invalid.csv", "--gyro-walk-scale", "0"], 1)
        assert not (root / "invalid.csv").exists()
        lines = cap.read_text().splitlines()
        bad = root / "bad.txt"
        bad.write_text("\n".join(lines[:-1]) + "\n")  # no footer
        out = root / "bad.csv"
        run([replay, bad, out], 1)
        assert not out.exists()
        for i, line in enumerate(lines):
            if line.startswith("U "):
                fields = line.split()
                fields[-1] = "100000"
                lines[i] = " ".join(fields)
                break
        bad.write_text("\n".join(lines) + "\n")
        run([replay, bad, out], 1)
        assert not out.exists() and (root / "bad.csv.partial").exists()


if __name__ == "__main__":
    main()

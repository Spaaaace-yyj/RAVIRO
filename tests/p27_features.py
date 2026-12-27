#!/usr/bin/env python3
"""Capture audit contract; valid/changed input and incomplete footer."""
import json
import pathlib
import subprocess
import sys
import tempfile


def run():
    tool = pathlib.Path(__file__).resolve().parents[1] / "tools" / "compare_p27_features.py"
    header = "RAVIRO_P27 1 .008 .12 35 156 1.3 1.3\n"
    init = "I 0 1 0 0 0 1 0 0 0 1" + " 0"*18 + "\n"
    cam = "C 0 250 250 160 120 1 0 0 0 1 0 0 0 1 0 0 0\n"
    body = "U .005 0 0 0 0 0 9.81\n" + cam + "F .01 1 1 1 0 20 30\n"
    body += "U .015 0 0 0 0 0 9.81\n" + cam + "F .02 1 2 1 0 20 30 2 0 15 10\n"
    content = header + init + body + "E 2\n"
    with tempfile.TemporaryDirectory() as directory:
        root = pathlib.Path(directory)
        a, b, c, bad = (root / (x + ".txt") for x in ("a", "b", "c", "bad"))
        a.write_text(content)
        b.write_text(content.replace("20 30", "21 31"))
        c.write_text(content.replace("F .02", "F .021"))
        bad.write_text(content.rsplit("E ", 1)[0])
        def compare(*paths):
            return subprocess.run([sys.executable, str(tool), "--require-same-input",
                                   *map(str, paths)], capture_output=True, text=True)
        same = compare(a, b)
        assert same.returncode == 0, same.stderr
        v = json.loads(same.stdout)["captures"][0]["eyes"]["left"]
        assert v["unique_tracks"] == 2 and v["singleton_fraction"] == .5, v
        assert compare(a, c).returncode != 0
        assert compare(a, bad).returncode != 0
        print("P27B capture audit contract PASS")


if __name__ == "__main__":
    run()

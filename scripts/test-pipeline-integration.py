#!/usr/bin/env python3
"""Exercise actual replay error/drop paths using a small supplied EuRoC clip."""
import argparse
import csv
import io
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--binary", type=Path, required=True)
    p.add_argument("--data", type=Path, required=True)
    a = p.parse_args()
    binary, data = a.binary.resolve(strict=True), a.data.resolve(strict=True)
    camera = data / "mav0/cam0"
    source = [r for r in camera.joinpath("data.csv").read_text().splitlines() if r and not r.startswith("#")][:12]
    assert len(source) == 12, "test needs at least 12 frames"
    with tempfile.TemporaryDirectory(prefix="qnx-pipeline-") as temporary:
        root = Path(temporary)

        def run(name, extra, input_data=data, expected=0):
            directory = root / name
            directory.mkdir()
            result = subprocess.run([str(binary), "--data", str(input_data), "--max-frames", "12",
                                     "--pace", "timestamps", "--scale", "0.5", "--keypoints", "400",
                                     "--prefetch", "4", "--async-output", "--trajectory-out", str(directory / "traj.txt"),
                                     "--latency-out", str(directory / "latency.csv"), *extra],
                                    capture_output=True, text=True, timeout=20)
            assert result.returncode == expected, (name, result.stdout, result.stderr)
            rows = list(csv.DictReader(io.StringIO((directory / "latency.csv").read_text())))
            assert len(rows) == 12, (name, "missing timing rows")
            assert [int(r["frame"]) for r in rows] == list(range(12)), "frame order changed"
            assert [r["timestamp_ns"] for r in rows] == [r.split(",")[0] for r in source]
            if "--telemetry" in extra:
                events = [json.loads(line) for line in result.stdout.splitlines() if line.strip()]
                assert events and events[0]["t"] == "rig"
                assert "telemetry: dropped_batches=" in result.stderr
            return rows

        rows = run("normal", [])
        assert not any(r["status"] == "DecodeError" for r in rows)
        rows = run("drop", ["--drop-every", "3"])
        assert [int(r["frame"]) for r in rows if r["status"] == "Dropped"] == [3,6,9]
        run("blank", ["--blank-every", "3"])
        run("telemetry", ["--telemetry", "--telemetry-keypoints", "--telemetry-map", "--telemetry-capacity", "1"])
        rows = run("late", ["--delay-every", "3", "--delay-ms", "200", "--drop-late"])
        assert any(r["status"] == "DroppedLate" for r in rows)
        clip = root / "broken"
        cam = clip / "mav0/cam0"
        (cam / "data").mkdir(parents=True)
        shutil.copyfile(camera / "sensor.yaml", cam / "sensor.yaml")
        (cam / "data.csv").write_text("\n".join(source)+"\n")
        for idx, row in enumerate(source):
            if idx != 3:
                name = row.split(",")[1].strip()
                shutil.copyfile(camera / "data" / name, cam / "data" / name)
        rows = run("decode-error", [], clip, 1)
        assert [int(r["frame"]) for r in rows if r["status"] == "DecodeError"] == [3]
    print("PASS: normal, dropped, blank, telemetry, late-drop and missing-image replay preserve frame order and evidence")


if __name__ == "__main__":
    main()

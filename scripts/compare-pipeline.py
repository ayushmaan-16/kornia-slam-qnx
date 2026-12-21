#!/usr/bin/env python3
"""Record matched sequential/prefetch/output runs on the host or a localhost QNX VM."""
import argparse
import csv
from collections import Counter
from datetime import datetime, timezone, timedelta
import hashlib
import gzip
import io
import json
import math
from pathlib import Path
import platform
import re
import shlex
import subprocess

MODES = {"serial": [], "prefetch": ["--prefetch", "4"],
         "output": ["--async-output"], "buffered": ["--prefetch", "4", "--async-output"]}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def percentile(values, p):
    values = sorted(values)
    return values[math.floor((len(values)-1)*p + .5)]


def power_samples(path):
    samples = []
    lines = path.read_text(encoding="utf-8-sig").splitlines()
    for idx, line in enumerate(lines):
        if not line.strip():
            continue
        try:
            samples.append(json.loads(line))
        except json.JSONDecodeError:
            if idx != len(lines)-1:
                raise
    return samples


def require_online(path):
    samples = power_samples(path)
    if not samples or samples[-1]["power"] != "Online":
        raise RuntimeError("AC power is required; connect the charger before starting a timed run")
    age = datetime.now(timezone.utc)-datetime.fromisoformat(samples[-1]["utc"])
    if abs(age.total_seconds()) > 20:
        raise RuntimeError("Power-monitor sample is stale; benchmark refused")


def telemetry_manifest(payload):
    counts = Counter()
    lines = payload.decode().splitlines()
    incomplete_last_event = False
    for idx, line in enumerate(lines):
        if not line.strip():
            continue
        try:
            event = json.loads(line)
        except json.JSONDecodeError:
            # A bounded-shutdown writer can lose its last in-flight event.
            # Preserve that fact and the raw stream, not a fake complete log.
            if idx == len(lines)-1:
                incomplete_last_event = True
                continue
            raise
        counts[event.get("t", "unknown")] += 1
    return {"uncompressed_bytes":len(payload), "uncompressed_sha256":hashlib.sha256(payload).hexdigest(),
            "event_counts":dict(counts), "incomplete_last_event":incomplete_last_event}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--binary", required=True, type=Path)
    p.add_argument("--data", required=True, type=Path, help="same local EuRoC clip as the guest")
    p.add_argument("--output", required=True, type=Path, help="fresh evidence directory")
    p.add_argument("--source-commit", required=True, help="commit used to build the executable")
    p.add_argument("--frames", type=int, default=300)
    p.add_argument("--repeat", type=int, default=1)
    p.add_argument("--timeout", type=int, default=900, help="maximum seconds per run")
    p.add_argument("--modes", default="serial,prefetch,output,buffered")
    p.add_argument("--ssh-key", type=Path, help="enables QNX deployment on localhost only")
    p.add_argument("--port", type=int, default=2222)
    p.add_argument("--remote-data", default="/data/kornia-demo")
    p.add_argument("--mlockall", action="store_true", help="request the upstream memory-lock setting")
    p.add_argument("--first-after-guest-reboot", action="store_true",
                   help="label first run as post-reboot; caller must actually reboot first")
    p.add_argument("--power-log", type=Path, help="live JSONL from watch-benchmark-power.ps1; enforces sampled AC power")
    p.add_argument("--telemetry", action="store_true", help="enable frame, keypoint and map telemetry with a fast-draining host reader")
    a = p.parse_args()
    modes = a.modes.split(",")
    if not modes or any(m not in MODES for m in modes) or a.repeat < 1 or a.frames < 1 or a.timeout < 1:
        p.error("invalid modes, repeat count or frame count")
    if not 1024 <= a.port <= 65535:
        p.error("use an unprivileged SSH port")
    a.binary = a.binary.resolve(strict=True)
    a.data = a.data.resolve(strict=True)
    a.output = a.output.resolve()
    if a.output.exists():
        p.error("output exists; preserve previous evidence and choose a fresh directory")
    if a.power_log:
        require_online(a.power_log)
    camera_csv = a.data / "mav0/cam0/data.csv"
    stamps = [line.split(",")[0].strip() for line in camera_csv.read_text().splitlines()
              if line.strip() and not line.startswith("#")][:a.frames]
    if len(stamps) != a.frames:
        p.error("clip too short")
    a.output.mkdir(parents=True)
    ssh, scp = None, None
    if a.ssh_key:
        key = a.ssh_key.resolve(strict=True)
        options = ["-i", str(key), "-o", "IdentitiesOnly=yes", "-o", "BatchMode=yes",
                   "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
                   "-o", f"UserKnownHostsFile={key.parent / 'known_hosts'}"]
        ssh = ["ssh", *options, "-p", str(a.port), "root@127.0.0.1"]
        scp = ["scp", "-O", *options, "-P", str(a.port)]
        os_name = subprocess.check_output([*ssh, "uname -a"], text=True).strip()
        if not os_name.startswith("QNX "):
            raise SystemExit("SSH endpoint is not QNX")
        subprocess.run([*ssh, "mkdir -p /data/kornia-pipeline"], check=True)
        guest_binary = "/data/kornia-pipeline/qnx-slam"
        subprocess.run([*scp, str(a.binary), f"root@127.0.0.1:{guest_binary}"], check=True)
        subprocess.run([*ssh, f"chmod 700 {guest_binary}"], check=True)
        # Compare source timestamps before claiming matched input. Image hashes
        # should additionally be checked at deployment when changing the dataset.
        guest_csv = subprocess.check_output([*ssh, f"cat {shlex.quote(a.remote_data + '/mav0/cam0/data.csv')}"], text=True)
        guest_stamps = [r.split(",")[0].strip() for r in guest_csv.splitlines() if r and not r.startswith("#")][:a.frames]
        if guest_stamps != stamps:
            raise SystemExit("Guest clip timestamps do not match local input")
    else:
        os_name = platform.platform()
    # Validate the deployed executable before spending a full sequence run on it.
    help_command = [*ssh, f"{guest_binary} --help"] if ssh else [str(a.binary), "--help"]
    help_run = subprocess.run(help_command, capture_output=True, text=True, timeout=30)
    help_text = help_run.stdout + help_run.stderr
    (a.output / "binary-help.txt").write_text(help_text)
    if help_run.returncode:
        raise RuntimeError("Executable help failed before benchmark")
    required = {flag for mode in modes for flag in MODES[mode] if flag.startswith("--")}
    if any(flag not in help_text for flag in required):
        raise RuntimeError("Executable lacks requested pipeline options; check build identity")
    clip_manifest = a.data / "clip-manifest.json"
    environment = {"source_commit": a.source_commit, "binary_sha256": digest(a.binary),
                   "camera_csv_sha256": digest(camera_csv), "os": os_name,
                   "created_utc": datetime.now(timezone.utc).isoformat(),
                   "frames": a.frames, "scale": .5, "keypoints": 400, "pace": "timestamps",
                   "clip_manifest_sha256": digest(clip_manifest) if clip_manifest.exists() else None,
                   "cache_condition": ("first run after guest reboot, subsequent runs warm; host cache uncontrolled"
                                       if a.first_after_guest_reboot else
                                       "uncontrolled; ordered sequential runs, not cold-cache experiments"),
                   "telemetry_enabled": a.telemetry, "mlockall_requested": a.mlockall,
                   "scheduler": "SCHED_FIFO priority 10 requested" if ssh else "host default"}
    (a.output / "environment.json").write_text(json.dumps(environment, indent=2)+"\n")
    results = []
    try:
        for repeat in range(a.repeat):
            # Reverse alternate rounds to expose order/cache effects.
            for mode in (modes if repeat % 2 == 0 else modes[::-1]):
                name = f"{repeat+1:02d}-{mode}"
                directory = a.output / name
                directory.mkdir()
                trajectory, latency = directory / "trajectory.txt", directory / "latency.csv"
                if ssh:
                    remote = f"/data/kornia-pipeline/{name}"
                    subprocess.run([*ssh, f"mkdir -p {remote}"], check=True)
                    binary, data = guest_binary, a.remote_data
                    traj_arg, csv_arg = remote + "/trajectory.txt", remote + "/latency.csv"
                else:
                    binary, data = str(a.binary), str(a.data)
                    traj_arg, csv_arg = str(trajectory), str(latency)
                command = [binary, "--data", data, "--max-frames", str(a.frames), "--pace", "timestamps",
                           "--scale", "0.5", "--keypoints", "400", "--trajectory-out", traj_arg,
                           "--latency-out", csv_arg, *MODES[mode]]
                if ssh:
                    command += ["--sched-fifo", "--priority", "10"]
                if a.mlockall:
                    command += ["--mlockall"]
                if a.telemetry:
                    command += ["--telemetry", "--telemetry-keypoints", "--telemetry-map"]
                (directory / "command.json").write_text(json.dumps(command, indent=2)+"\n")
                if a.power_log:
                    require_online(a.power_log)
                print(f"Running {name}: {os_name}", flush=True)
                started_utc = datetime.now(timezone.utc)
                run = subprocess.run([*ssh, shlex.join(command)] if ssh else command,
                                     capture_output=True, text=True, timeout=a.timeout)
                finished_utc = datetime.now(timezone.utc)
                if a.telemetry:
                    payload = run.stdout.encode()
                    with gzip.open(directory/"telemetry.jsonl.gz", "wb", compresslevel=1) as stream:
                        stream.write(payload)
                    (directory/"telemetry-index.json").write_text(json.dumps(telemetry_manifest(payload), indent=2)+"\n")
                    (directory/"stdout.txt").write_text("Full stdout retained losslessly in telemetry.jsonl.gz; see telemetry-index.json for counts and SHA-256.\n")
                else:
                    (directory / "stdout.txt").write_text(run.stdout)
                (directory / "stderr.txt").write_text(run.stderr)
                if a.telemetry:
                    summaries = [line for line in run.stderr.splitlines() if line.startswith("frames=")]
                    print("\n".join(summaries), flush=True)
                else:
                    print(run.stdout, end="", flush=True)
                if ssh:
                    for source, dest in ((traj_arg, trajectory), (csv_arg, latency)):
                        subprocess.run([*scp, f"root@127.0.0.1:{source}", str(dest)], check=True)
                if run.returncode:
                    raise RuntimeError(f"{name} failed; inspect retained stdout/stderr")
                if a.power_log:
                    samples = [s for s in power_samples(a.power_log)
                               if started_utc-timedelta(seconds=10) <= datetime.fromisoformat(s["utc"]) <= finished_utc]
                    times = [datetime.fromisoformat(s["utc"]) for s in samples]
                    valid = bool(samples) and all(s["power"] == "Online" for s in samples)
                    valid = valid and (finished_utc-times[-1]).total_seconds() <= 20
                    valid = valid and all((b-a).total_seconds() <= 20 for a,b in zip(times,times[1:]))
                    (directory/"power.json").write_text(json.dumps({"started_utc":started_utc.isoformat(),
                        "finished_utc":finished_utc.isoformat(), "sampled_ac_valid":valid, "samples":samples},indent=2)+"\n")
                    if not valid:
                        raise RuntimeError("AC monitoring was interrupted or battery operation observed; results retained but not accepted")
                if a.mlockall and "mlockall: current and future pages locked" not in run.stderr:
                    raise RuntimeError("Requested memory locking was not acknowledged; benchmark invalid")
                if ssh and "sched: SCHED_FIFO priority 10" not in run.stderr:
                    raise RuntimeError("Requested FIFO scheduling was not acknowledged; benchmark invalid")
                rows = list(csv.DictReader(io.StringIO(latency.read_text())))
                assert len(rows) == a.frames, "missing timing records"
                assert [r["timestamp_ns"] for r in rows] == stamps, "frame order mismatch"
                assert not any(r["status"] in ("error", "DecodeError") for r in rows), "processing failure"
                work = [float(r["work_ms"]) for r in rows]
                late = [float(r["lateness_ms"]) for r in rows]
                assert all(math.isfinite(v) and v >= 0 for v in work + late)
                missed = re.search(r"\bmissed=(\d+)", run.stderr if a.telemetry else run.stdout)
                if missed is None:
                    raise RuntimeError("runner summary missing; cannot verify deadline count")
                # Use the runner's unrounded comparison, not rounded CSV values
                # or a guessed 50.000 ms period (timestamps have sub-ms precision).
                result = {"run": name, "frames": len(rows), "poses": len(trajectory.read_text().splitlines()),
                          "misses": int(missed.group(1)), "p95_work_ms": percentile(work, .95),
                          "p99_work_ms": percentile(work, .99), "max_lateness_ms": max(late),
                          "input_underruns": (sum(r["input_underrun"] == "true" for r in rows)
                                              if "input_underrun" in rows[0] else None),
                          "trajectory_sha256": digest(trajectory), "latency_sha256": digest(latency)}
                results.append(result)
                (a.output / "summary.json").write_text(json.dumps(results, indent=2)+"\n")
        print(json.dumps(results, indent=2))
    finally:
        if ssh:
            subprocess.run([*ssh, "rm -f /data/kornia-pipeline/qnx-slam; sync"], check=False)


if __name__ == "__main__":
    main()

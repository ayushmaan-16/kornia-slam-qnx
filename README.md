# kornia-slam-qnx

Real-time monocular SLAM in Rust, ported to **QNX 8.0** and demonstrated on a
QEMU x86_64 target.

[Upstream: kornia-slam](https://github.com/kornia/kornia-slam) · Apache-2.0 ·
QNX Global Hackathon 2026

> **Status: QNX real-time evaluation pass.** The monocular runner builds
> for `x86_64-pc-qnx` and runs in a QNX 8.0 QEMU target under `SCHED_FIFO`.
> On the full 2912-frame EuRoC `V1_01_easy` sequence at 20 Hz cadence
> (**0.5 scale / 400 keypoints**), QNX misses 12–17 warm-cache frames and 128
> on a cold-cache run (ATE 1.498–1.525 m). In an identical 4-vCPU / 2 GB QEMU
> guest, Linux misses 0 (ATE 1.282 m); bare-metal Linux misses 2. Under four
> CPU hogs, QNX `SCHED_FIFO` 20 misses 3/300; without it, the same load misses
> all 300 with a ~30 s lateness tail. Linux misses 17/300 with FIFO and
> 299/300 without.
> Live Rerun telemetry, `mlockall`, fault injection, and a same-process QNX
> message-passing benchmark are included.

## Demo

An opt-in bounded preparation/output pipeline is available on this branch.
See [buffered replay architecture and comparison instructions](docs/buffered-pipeline.md).
Use `--prefetch 4 --async-output`; sequential preparation and inline output
remain the default comparison mode. This is recorded-image read-ahead, not a
live-camera latency guarantee.

![Rerun telemetry from the QNX run](docs/img/rerun-demo.jpg)

Live Rerun view of the QNX run: map points, camera trajectory, the current
EuRoC frame with ORB keypoints, and per-frame latency. The QNX target is
headless; Rerun runs on the Linux host and receives telemetry over SSH.

## Why QNX

SLAM has a per-frame deadline. A late pose is a navigation failure, not a slow
frame. QNX provides strict priority scheduling, bounded interrupt latency, and
native message passing. This port runs the same kornia-slam estimator on QNX
and Linux so the accuracy can be compared like for like, then measures whether
the QNX run holds the sensor's 20 Hz deadline, and how it behaves at 25/30 Hz
stress rates. Windows is a planned host benchmark, not a measured row yet.

The demo replays a public EuRoC sequence instead of using a live camera. That
is deliberate: the sensor data is reproducible, and the interesting claim is
about the operating system, not the dataset.

## What runs

- `kornia-slam`'s `SlamSystem` with the monocular `OrbSlam` pipeline.
- A small EuRoC cam0 reader and TUM trajectory writer in `apps/qnx-slam`.
- Optional `SCHED_FIFO` (`--sched-fifo`) with per-frame latency logging.
- A QNX build that does not use GStreamer, turbojpeg, Rerun, or a camera stack.

The upstream `kornia-slam-app` is **not** part of the QNX build. Its Rerun/TUI
and live-camera dependencies are host-only and would add porting surface without
helping the demo.

## Target and toolchain

| Item | Value |
|---|---|
| QNX version | QNX SDP 8.0.x (exact build recorded in `PORTING.md`) |
| Target | QEMU x86_64 (`qemu-system-x86_64`), image built with `mkqnximage` |
| Rust | `nightly-2026-11-09`, `x86_64-pc-qnx` |
| Standard library | `-Zbuild-std=std,panic_abort` from `rust-src` |
| QNX compiler | `qcc` 12.2.0, `gcc_ntox86_64` |
| Upstream pin | `kornia-slam` `a2b672d568f50019fffb2ae3603a1dbb9f29fb2b` |

QNX's packaged Rust compiler is older than kornia-slam's MSRV (1.89 for the
libraries, 1.91 for the app), so the port uses upstream nightly and builds the
target standard library. Upstream names the QNX 8 target `x86_64-pc-qnx` and
sets `target_os = "qnx"`; the old `x86_64-pc-nto-qnx800` name belongs to QNX's
1.85 toolchain. We considered downgrading kornia-slam to fit that toolchain;
it was rejected because no released kornia-slam version fits and the current
API is what the runner uses. See `DECISIONS.md` D-033.

## Current results

EuRoC cam0 is a **20 Hz** stream. `--pace timestamps` is the native mode;
25/30 Hz are stress replays. `missed` means pose output arrived more than one
period late, or the frame failed to decode/process.

| Check | Result |
|---|---|
| Host build, Linux | pass |
| QNX cross-build, `x86_64-pc-qnx` | pass, QNX ELF |
| Native 20 Hz, full 2912 frames, Linux bare metal | 2 missed, p50 work 25.0 ms, ATE 1.282 m |
| Native 20 Hz, full 2912 frames, QNX QEMU | 12–17 warm / 128 cold missed, p50 work 30.5 ms, ATE 1.498–1.525 m |
| Native 20 Hz, full 2912 frames, Linux QEMU | 0 missed, p50 work 22.9 ms, ATE 1.282 m |
| QNX native 300 frames, `SCHED_FIFO` 10 + `mlockall` | 2 missed, p99 work 46.3 ms |
| QNX native 300 frames, 4 CPU hogs, FIFO 20 | 3 missed, p99 late 49.5 ms |
| QNX native 300 frames, 4 CPU hogs, no FIFO | 300 missed, p50 late 11.5 s |
| Linux QEMU 300 frames, 4 CPU hogs, FIFO 20 | 17 missed, p99 late 73.9 ms |
| Linux QEMU 300 frames, 4 CPU hogs, no FIFO | 299 missed, p50 late 17.6 s |
| QNX `MsgSend` round trip, same-process 64 B | p50 3.97–4.01 µs, p99 7.68–8.02 µs |
| Fault injection: drop / blank / +100 ms | 1 / 0 / 23 missed (295 / 300 / 300 processed) |

### Full-sequence benchmark

EuRoC `V1_01_easy`, all 2912 frames, monocular `OrbSlam`, no loop closure,
`--scale 0.5 --keypoints 400`.

| Platform | Mode | Missed | p50 work | p99 work | p50 late | p99 late | ATE SE(3) | Tracked |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Linux bare metal | native 20 Hz | 2 | 25.0 ms | 37.2 ms | 25.1 ms | 37.4 ms | 1.282 m | 95.57 % |
| QNX 8.0 QEMU | native 20 Hz | 12–128 | 30.5–31.6 ms | 46.5–57.1 ms | 31.1–32.6 ms | 47.4–83.2 ms | 1.498–1.525 m | 93.75–94.64 % |
| Linux QEMU | native 20 Hz, FIFO | 0 | 22.9 ms | 32.6 ms | 23.0 ms | 32.7 ms | 1.282 m | 95.57 % |
| Linux QEMU | native 20 Hz, CFS | 0 | 22.5 ms | 34.5 ms | 22.7 ms | 34.6 ms | 1.282 m | 95.57 % |
| Linux bare metal | fixed 25 Hz | 221 | 24.2 ms | 48.9 ms | 24.4 ms | 351.9 ms | 1.467 m | 95.57 % |
| Linux QEMU | fixed 25 Hz, FIFO | 0 | 21.9 ms | 32.7 ms | 22.0 ms | 32.9 ms | 1.282 m | 95.57 % |
| Linux bare metal | fixed 30 Hz | 41 | 22.6 ms | 34.0 ms | 22.7 ms | 34.2 ms | 1.262 m | 95.57 % |
| Linux QEMU | fixed 30 Hz, FIFO | 29 | 20.9 ms | 32.6 ms | 21.0 ms | 33.3 ms | 1.282 m | 95.57 % |
| QNX 8.0 QEMU | fixed 25 Hz | 290 | 31.0 ms | 45.4 ms | 31.4 ms | 59.5 ms | 1.414 m | 94.99 % |
| QNX 8.0 QEMU | fixed 30 Hz | 2401 | 34.2 ms | 82.1 ms | 222.2 ms | 18.5 s | 1.374 m | 95.50 % |

Fixed-rate runs do not drop late frames, so overruns can accumulate into a
backlog. The QNX 30 Hz row is a ~19 s backlog, not a 34 ms per-frame result.
`work` excludes backlog; `late` includes it. In the identical QEMU guest,
Linux produced the same trajectory at all four schedules. QNX native was run
three times: warm runs missed 12 and 17 frames, a cold-cache run missed 128.
The cold run’s decode p99 rose from 8.1 to 20.8 ms on the IDE disk. The
bare-metal fixed-rate rows are an earlier pass.

QNX’s per-frame gap is roughly 2 ms of disk decode (IDE vs virtio) and 5 ms of
worker/thread overhead. Deadline misses come from the tail, not the median. At
30 Hz the QNX p50 work already exceeds the 33.3 ms budget, so the 2401 count is
backlog. Under four CPU hogs, QNX FIFO is stronger than Linux FIFO (3 vs 17
missed). Full details, RPE, fault injection, and memory:
[`docs/results.md`](docs/results.md).

## Architecture

```
EuRoC cam0 PNGs + sensor.yaml
        │
        ▼
apps/qnx-slam  ──  Image<u8, 1>  ──►  SlamSystem::process_image
        │                                      │
        │                                      ▼
        │                              TrackingResult
        │                          pose_world_to_cam
        ▼                                      │
latency.csv  ◄── per-frame Instant        traj.txt (TUM)
```

The QNX-specific path is the scheduler and the deploy layer, not a fork of the
estimator: `.cargo/config.toml`, `scripts/qnx-build.sh`, `scripts/qnx-run.sh`,
and `apps/qnx-slam/src/rt.rs`.

## Repository layout

```
apps/qnx-slam/      EuRoC replay harness, TUM output, SCHED_FIFO, telemetry
apps/qnx-hog/       CPU hog for QNX scheduler stress tests
apps/qnx-msg/       QNX MsgSend/MsgReceive round-trip microbenchmark
tools/              host-side Rerun bridge and its tests
scripts/            QNX build, VM image, deploy, stress, dataset, Rerun demo
bench/              benchmark protocol and result tables
docs/               architecture and results
PORTINGPLAN.md      workstreams, milestones, benchmark matrix
PORTING.md          every QNX change and why
DECISIONS.md        development decision log: context, alternatives, consequences
```

## Build on the host (Linux or Windows)

The runner builds as a normal Rust binary; QNX is a separate target.

```bash
cargo build --release -p qnx-slam
```

Run a short native EuRoC window:

```bash
scripts/fetch-demo-data.sh V1_01_easy
cargo run --release -p qnx-slam -- \
  --data data/euroc/V1_01_easy \
  --max-frames 300 \
  --pace timestamps \
  --scale 0.5 \
  --keypoints 400 \
  --mlockall \
  --trajectory-out traj-linux.txt \
  --latency-out latency-linux.csv
```

`--pace timestamps` is the native EuRoC 20 Hz stream; `--pace fixed --rate
25/30` is a stress replay. `--rate 0` processes frames as fast as possible.
`--sched-fifo` requests `SCHED_FIFO` (root or `CAP_SYS_NICE` on Linux).
`--mlockall` locks pages; `--drop-every`, `--blank-every`, and `--delay-every`
inject sensor faults. `--scale` rescales the image and intrinsics together;
`--keypoints` sets the ORB budget. The demo profile is `--scale 0.5
--keypoints 400`; native 752×480 needs about 40 ms per frame.

## Build for QNX

Prerequisites: QNX SDP 8.0 installed at `~/qnx800`, and the nightly toolchain
from `rust-toolchain.toml`.

```bash
source ~/qnx800/qnxsdp-env.sh
scripts/qnx-build.sh
```

The binary lands in `target/x86_64-pc-qnx/release/qnx-slam`.

## Run in QEMU

Create the target image once:

```bash
source ~/qnx800/qnxsdp-env.sh
scripts/build-vm.sh
```

Boot it headless and deploy:

```bash
cd ~/qnxprojects/targets/qemu-qnx800-x86_64
mkqnximage --run=-h
grep 'Startup complete' output/qemu.out

cd -
scripts/qnx-run.sh target/x86_64-pc-qnx/release/qnx-slam \
  --data /data/euroc/V1_01_easy \
  --max-frames 300 \
  --pace timestamps \
  --scale 0.5 \
  --keypoints 400 \
  --sched-fifo \
  --priority 10 \
  --mlockall \
  --trajectory-out /data/traj-qnx.txt \
  --latency-out /data/latency-qnx.csv
```

If the host has no libvirt bridge, `scripts/qnx-vm-docker.sh` boots the same
image through a QEMU container with KVM and user-mode networking, and forwards
SSH to `localhost:2222`:

```bash
scripts/qnx-vm-docker.sh
QNX_HOST_IP=127.0.0.1 QNX_PORT=2222 scripts/qnx-run.sh \
  target/x86_64-pc-qnx/release/qnx-slam \
  --data /data/euroc/V1_01_easy --max-frames 300 --pace timestamps \
  --scale 0.5 --keypoints 400 --sched-fifo --mlockall
```

The container is built from `scripts/qemu-docker/Dockerfile`, gets `/dev/kvm`,
and is pinned to a CPU set (`QNX_VM_CPUSET`, default `4-11`). For a system QEMU,
`scripts/qnx-vm.sh` boots the image directly with QEMU user-mode networking.

Copy the dataset into the VM once with `scp` (the image script reserves a 4 GB
data partition and 20,000 data inodes), or use a shared path in your own QEMU
invocation:

```bash
mkdir -p /data/euroc
scp -P 2222 -r data/euroc/V1_01_easy root@127.0.0.1:/data/euroc/
```

For the full-sequence benchmark, use `--max-frames 0` and
`--data /data/euroc/V1_01_easy`. The default 3000 inodes are too few for the
2912 cam0 images plus the rest of the sequence; the image script now asks for
20,000.

## Live Rerun telemetry

QNX stays headless. The runner prints newline-delimited JSON on stdout; the
host bridge draws it in Rerun. The PNGs stay on the host, so only poses,
keypoints, map points, and timing cross the SSH link.

```bash
.venv/bin/pip install -r tools/requirements.txt
scripts/rerun-demo.sh
```

What appears in Rerun:

- `world/trajectory` — growing 3D camera path
- `world/camera` + `world/camera/pinhole` — current pose and intrinsics
- `image` + `image/keypoints` — the matching EuRoC frame and ORB points
- `world/map_points` — map points on keyframes
- `timing/process_ms`, `timing/work_ms`, `timing/lateness_ms` — estimator,
  work after the scheduled point, and schedule lateness
- `status` — `Tracked`, `KeyframeAccepted`, or `Skipped`

Useful controls:

```bash
DRY_RUN=1 scripts/rerun-demo.sh     # parse only, no viewer
MAX_FRAMES=100 scripts/rerun-demo.sh
NO_SPAWN=1 scripts/rerun-demo.sh    # log without opening a window
```

Files: `apps/qnx-slam/src/telemetry.rs`, `tools/rerun_bridge.py`,
`scripts/rerun-demo.sh`, and `scripts/test-telemetry.sh`.

## Benchmarks

The protocol is in [`bench/README.md`](bench/README.md) and
[`PORTINGPLAN.md`](PORTINGPLAN.md). The short version:

- **Native timing:** EuRoC 20 Hz with source-timestamp pacing; `work`,
  `lateness`, `missed`, and estimator-only `proc_misses`.
- **Stress timing:** fixed 25/30 Hz full-sequence replays; CPU-hog stress at
  native 20 Hz with and without `SCHED_FIFO`. Fixed-rate no-drop backlog is
  labelled.
- **Same-VM comparison:** QNX and Linux in identical 4-vCPU / 2 GB QEMU
  guests, same host CPU set, `SCHED_FIFO` 10 and `mlockall`; bare-metal Linux
  is kept as a reference.
- **Robustness:** dropped, blank, and delayed frames; recovery and missed
  deadlines.
- **QNX-specific:** same-process 64-byte `MsgSend` round trip, `mlockall`,
  `pidin` memory.
- **Accuracy:** ATE SE(3)/Sim(3), tracked %, and RPE 1 s/10 s.
- **Pipelines:** monocular `OrbSlam` on QNX; stereo/IMU `Vio` and loop closing
  are future work.
- **Fairness:** the primary comparison uses identical QEMU guests with the
  same vCPU count, RAM, host CPU set, scheduler, and `mlockall`. Residual
  differences: QNX disk is IDE while Linux uses virtio, and the guest kernels
  differ. Raw wall time is not presented as "QNX is faster".

Results are in `bench/results.csv`, `bench/qnx-msg.csv`, and
[`docs/results.md`](docs/results.md). Raw runs are under `bench/runs/`.

Telemetry is synchronous: a broken pipe disables it, but a slow reader can
backpressure the runner. The telemetry-on row used the fast local bridge; a
production design needs a bounded queue and a separate telemetry thread.

### QNX stress and IPC

```bash
# 4 CPU hogs with SCHED_FIFO priority 20
FIFO=1 PRIORITY=20 scripts/qnx-stress.sh
# same load without SCHED_FIFO
FIFO=0 scripts/qnx-stress.sh

# 10,000 MsgSend round trips on the QNX target
scripts/qnx-msg.sh
```

## Verify the QNX connection

Reviewers can check these files directly:

- `.cargo/config.toml` — QNX target, `qcc` linker, C toolchain environment.
- `rust-toolchain.toml` — pinned nightly plus `rust-src` for `build-std`.
- `scripts/qnx-build.sh` — the exact `x86_64-pc-qnx` build command.
- `scripts/build-vm.sh` — `mkqnximage` invocation for the QEMU target.
- `scripts/qnx-run.sh` — `scp` plus `ssh` deploy to the running QNX VM.
- `scripts/qnx-stress.sh` — CPU-hog stress with and without `SCHED_FIFO`.
- `apps/qnx-slam/src/rt.rs` — `SCHED_FIFO` and `mlockall` hooks.
- `apps/qnx-slam/src/main.rs` — EuRoC replay, native pacing, fault injection,
  end-to-end latency CSV.
- `apps/qnx-slam/src/telemetry.rs` — JSON telemetry for the Rerun bridge.
- `apps/qnx-hog/` — QNX CPU load generator.
- `apps/qnx-msg/` — QNX `MsgSend` / `MsgReceive` round-trip benchmark.
- `scripts/qnx-msg.sh` — deploy and run the IPC benchmark.
- `scripts/rerun-demo.sh`, `tools/rerun_bridge.py` — host-side Rerun path.
- `PORTING.md` — every QNX-specific change, with dates and reasons.
- `DECISIONS.md` — why the toolchain, pacing, and QNX features are what they are.
- `bench/runs/` — retained trajectories, latency CSVs, and stress logs.

The runtime evidence is the QEMU console (`Startup complete`, `uname -a`), the
`qnx-slam` binary running on QNX, `bench/runs/` raw artifacts, the stress pair
(`SCHED_FIFO` vs none), and the `qnx-msg` IPC numbers.

## Hackathon

- **Category:** Open-Source Contribution & Ports.
- **Upstream:** https://github.com/kornia/kornia-slam
- **Upstream PR:** _to be added if a QNX change is accepted upstream._
- **Demo video:** _to be added (under 3 minutes)._

## License

Apache-2.0. `kornia-slam` and `kornia-rs` are Apache-2.0; see [`NOTICE`](NOTICE).

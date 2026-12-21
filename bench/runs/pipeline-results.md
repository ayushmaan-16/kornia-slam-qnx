# First buffered-pipeline validation

These are development measurements on the user's laptop, **not** replacements
for the upstream maintainer's full-sequence results. The baseline is the new
runner's sequential mode, using the common pose-ready timing boundary documented
in `docs/buffered-pipeline.md`.

Runtime source: `e6ee1c1` (same runtime code as `1e2c184`; e6ee1c1 adds a test,
the comparison harness and documentation). Rust nightly 2026-11-09, release,
EuRoC V1_01_easy first 300 frames, half resolution, 400 keypoints, timestamp
pacing (about 20 Hz). No intentional frame drops, no telemetry, no mlockall.
Each mode ran once, sequentially, in the order listed. Cache/host background
load was uncontrolled. No software builds ran during the measurements.

Linux was Ubuntu in WSL2 on this laptop. QNX 8 ran with KVM, 2 guest vCPUs,
512 MiB RAM, an IDE disk, and FIFO 10 requested by the runner. This is not the
maintainer's 4-vCPU / 2-GB setup. Worker scheduling was inherited, not separately
measured. Raw commands, stdout/stderr, timings, trajectories and binary/input
hashes are preserved locally in ignored run directories; generated raw evidence
is excluded from this PR.

| Environment | Mode | Missed / 300 | p95 work | Maximum output age |
| --- | --- | ---: | ---: | ---: |
| Linux WSL2 | Sequential | 186 | 71.869 ms | 2029.093 ms |
| Linux WSL2 | Prefetch 4 | 181 | 72.770 ms | 1460.492 ms |
| Linux WSL2 | Async output | 186 | 70.462 ms | 1855.822 ms |
| Linux WSL2 | Both | 183 | 64.237 ms | 769.411 ms |
| QNX VM | Sequential | 224 | 99.223 ms | 6956.769 ms |
| QNX VM | Prefetch 4 | 179 | 74.031 ms | 2226.616 ms |
| QNX VM | Async output | 220 | 99.291 ms | 6511.762 ms |
| QNX VM | Both | 184 | 105.067 ms | 6213.716 ms |

Every mode retained 300 ordered timing rows, with no input/processing errors,
and produced 190 poses. Prefetch runs had zero input underruns. QNX startup
prefill cost 120.064 ms in prefetch-only and 100.639 ms with both options;
that cost precedes the replay clock and is reported separately.

Inline-output and async-output-only runs have identical trajectories to the
sequential baseline on both systems. Prefetch trajectories differ. Buffered
and sequential preparation use the same function; a pixel/order regression
test also checks identical prepared pixels, blank frames and error order.
However, these runs do **not** establish equivalent trajectory accuracy.
They need ground-truth evaluation and repeated full-sequence runs, especially
because the estimator has asynchronous mapping.

The implementation passed the initial queue, writer-failure, cancellation and
slow-writer unit tests and cross-compiled and ran on QNX. This first experiment
does **not** meet the near-zero-miss target. Output concurrency did not reliably
improve QNX tails. Keep both features opt-in; profile estimator/worker contention
and repeat controlled experiments before choosing a default configuration.

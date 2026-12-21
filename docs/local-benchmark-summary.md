# Local full-sequence benchmark summary

These are diagnostic measurements on a Windows laptop, not performance guarantees or a replacement for testing on the intended Linux/QNX host. Short feature comparisons are summarized in [pipeline-results.md](../bench/runs/pipeline-results.md).

## AC-powered unchanged-upstream baseline

Source: `489168a4e40d8cbacad5207bc77cbe5e42dfd14f`. Executable SHA-256: `873f835980c67394092a09c26a46f29762cfc3d408f728946ef21e3d9271677a`.

Full EuRoC V1_01_easy, 2,912 images, half resolution, 400 keypoints, timestamp pacing at approximately 20 Hz, telemetry off. Both runs acknowledged FIFO priority 10 and mlockall. Five-second Windows power samples remained online throughout each timed pass.

| Run | Misses / 2912 | Median work ms | p95 work ms | Poses | SE3 ATE RMSE m |
| --- | ---: | ---: | ---: | ---: | ---: |
| First after guest reboot | 2836 | 81.1 | 109.0 | 2749 | 1.4983 |
| Warm repeat | 2816 | 88.3 | 117.1 | 2802 | 1.3968 |

QNX 8 ran in isolated Debian QEMU 7.2.22 with some Ubuntu host libraries, KVM inside WSL2/Windows, four vCPUs, 2 GiB RAM, host CPU affinity 4-11 and a 1280 MiB IDE data partition. Host CPU was AMD Ryzen 7 7735HS; Windows Balanced was unchanged. Host filesystem cache and background activity were uncontrolled. This is not an exact reproduction of a direct Linux host.

Accuracy was evaluated after timing with the unchanged upstream evaluator, evo 1.38.1 and numpy 2.5.5, with RPE intervals 1 and 10. No builds, downloads or accuracy evaluations ran concurrently with timing.

Earlier battery/QEMU 8.2 passes missed all 2,912 deadlines. AC and QEMU version changed together, so their individual effects cannot be isolated. Even unchanged upstream remains behind schedule on this laptop.

## Feature comparison status

An executable labelled as a feature build was found to be a stale upstream binary reused from a shared Cargo target directory. Its serial telemetry run completed, but prefetch was rejected as an unsupported option. That attempt is not feature performance evidence.

The feature source was rebuilt; the resulting executable SHA-256 was `f9c795f359e1a5234346a550a2f3d1e801768ddc0f34ec073763ab98abfafa52`. Its QNX help confirmed both new options. The following full comparison was interrupted when the user requested pushing the branch for teammate testing. No completed full-sequence feature improvement is claimed.

The harness now verifies requested options before timing. Use a separate Cargo target directory when reproducing; see [teammate-validation.md](teammate-validation.md).

## Evidence retention

Generated timing CSVs, trajectories, manifests, package metadata, AC traces, telemetry indexes and recordings are preserved locally under ignored `bench/runs/pipeline-*`, `bench/runs/upstream-matched-laptop/` and `bench/runs/ac-qemu72-*` run directories. They are excluded from the PR diff to keep implementation review manageable. Summaries and reproduction scripts remain tracked. Earlier commits also retain previously committed evidence; history was not rewritten.

The owned VM and temporary sleep-prevention monitor were stopped at handoff. Near-zero misses remains a target, not a demonstrated result.

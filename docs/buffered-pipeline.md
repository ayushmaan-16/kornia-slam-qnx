# Buffered recorded-image replay

This change starts from upstream `489168a`. It keeps the estimator and its
dependency patches unchanged and adds two independent opt-in runner features:

```bash
# Sequential preparation and inline output (default comparison mode)
qnx-slam --data /data/euroc/V1_01_easy --pace timestamps --scale 0.5 --keypoints 400

# Prepare up to four images ahead and deliver output asynchronously
qnx-slam --data /data/euroc/V1_01_easy --pace timestamps --scale 0.5 --keypoints 400 \
  --prefetch 4 --async-output
```

## Ownership and bounds

```text
PNG files -> preparation worker -> bounded prepared-image queue
                                            |
                               one sequential SlamSystem owner
                                            |
                         +------------------+------------------+
                         |                                     |
                 essential evidence queue              telemetry batch queue
                         |                                     |
                  trajectory / CSV writer                stdout / Rerun writer
```

- `--prefetch 0` prepares in the main loop. A positive value (maximum 64)
  starts one preparation worker, with ordered results and decode errors.
  The same preparation function performs grayscale conversion, resizing and
  `Image` construction in both modes. Each queued item has its frame index;
  dropped frames are discarded without changing later image/timestamp pairing.
- The queue holds at most N prepared items. There can additionally be one image
  being prepared by the producer and one owned by SLAM. The frame/path list is
  loaded separately, as in upstream. Four half-resolution grayscale pixel
  buffers use about 0.35 MiB, excluding these additional images and allocations.
- Before the replay clock starts, startup waits for the queue to fill, or for
  all items in a shorter clip. `startup_preparation_ms` reports this cost.
  Startup is not free and the queue is not guaranteed to remain full.
- An empty queue at demand records `input_underrun=true`. Actual blocked time
  is `input_wait_ms` and remains inside the frame's scheduled latency.
- Essential output owns one small record per input frame. Async queue capacity
  equals the input frame count; every frame emits at most one record. This
  reserves O(frame count) memory before replay, not an unlimited live queue.
  Full/disconnected queues and write/flush failures fail the run. Shutdown
  disconnects and joins the writer, flushing all accepted records.
- Telemetry owns its copies; no estimator references cross the thread boundary.
  `--telemetry-capacity` defaults to 8 frame batches (range 1..64). One batch
  contains frame/optional keypoint/map events. Full queues drop entire batches
  with a counter. A failed sink disables writing and counts failed batches.
  No producer waits for the sink. Rerun may therefore skip display frames.
- Async telemetry shutdown allows two seconds to drain. A stuck writer is
  detached and reports `shutdown_timeout` plus incomplete pending updates;
  the process exits without waiting indefinitely for a blocked viewer. Essential
  files drain separately and are not discarded with visualization data.
- Keypoint/map snapshots are still copied by the estimator owner before
  enqueueing. Map snapshots remain capped at 5,000 points; taking the snapshot
  can still consume CPU and wait on map locks. This is not a complete removal
  of telemetry work from the main thread.

## Timing contract

Both new comparison modes measure the same **pose-ready** boundary: after the
SLAM call and conversion to a pose record, before evidence serialization and
telemetry export. This is local result readiness, not controller receipt or
completion of physical movement. Upstream included the buffered trajectory
write before its timestamp, so do not directly equate the old and new timings.

The first eight CSV columns retain their names and order; three are appended:

| Column | Meaning |
| --- | --- |
| `decode_ms` | File loading, PNG decoding and grayscale conversion, measured wherever preparation ran |
| `preparation_ms` | Entire preparation including resize and SLAM image construction |
| `process_ms` | The `process_image` call |
| `work_ms` | From actual frame start to pose readiness; includes synchronous preparation or input waiting |
| `lateness_ms` | From scheduled source release to pose readiness; includes backlog |
| `input_wait_ms` | Time waiting on the prepared-input queue |
| `input_underrun` | At least one demanded input item was not ready |

`preparation_ms` is not added to `work_ms` in buffered mode: the stages overlap.
Pose/CSV serialization is not included in current-frame readiness; inline
output can still postpone the next frame. Errors fail the run and are retained
in the CSV; dropped and `Skipped` frames are not evidence of fresh tracked poses.

This is **offline read-ahead**, not a live-camera latency claim. Recorded future
images exist before release. A camera cannot supply future images, so a live
pipeline must start its latency clock at capture and include preparation.

## Reproducible comparison

Build with the pinned nightly and SDK as documented in the main README. Run
tests with `cargo test --locked --release -p qnx-slam -j 2`. The comparison script
uses only Python's standard library and preserves every raw CSV, trajectory,
stdout, stderr, executable hash, command and input-timestamp identity.

```bash
python3 scripts/compare-pipeline.py \
  --binary "$HOME/qnx-work/target/release/qnx-slam" \
  --data "$HOME/qnx-work/data/euroc/V1_01_easy-demo" \
  --source-commit "$(git rev-parse HEAD)" \
  --output bench/runs/pipeline-host --repeat 3

# Existing localhost QNX VM; the same clip must already be deployed there.
python3 scripts/compare-pipeline.py \
  --binary "$HOME/qnx-work/target/x86_64-pc-qnx/release/qnx-slam" \
  --data "$HOME/qnx-work/data/euroc/V1_01_easy-demo" \
  --ssh-key "$HOME/qnx-work/ssh/id_ed25519" --remote-data /data/kornia-demo \
  --source-commit "$(git rev-parse HEAD)" \
  --output bench/runs/pipeline-qnx --repeat 3
```

On WSL with a Windows-created worktree, obtain the commit using Windows Git
and pass it literally; Linux Git cannot resolve the Windows `.git` pointer.
The script uses four modes: serial, prefetch only, async output only, and both.
Alternate rounds reverse order. These are uncontrolled-cache runs, not proof
of cold-cache performance. Do not build other software during measurements.
The script defaults to telemetry off and no memory locking. Use `--telemetry`
to exercise frame, keypoint and map output through a fast-draining host reader,
and `--mlockall` to request memory locking. QNX runs request FIFO 10; host runs
use the host default. `--power-log` accepts the live JSONL produced by
`scripts/watch-benchmark-power.ps1` and requires fresh AC samples before and
throughout each timed run. Label these settings when comparing results.
Telemetry stdout is retained losslessly as `telemetry.jsonl.gz`; its index
records event counts and any incomplete final event at bounded shutdown.
Run a separate telemetry-on slow-reader experiment before claiming that live
visualization cannot influence pose timing.

Retain trajectory accuracy/tracking coverage along with miss counts. Exact
trajectory equality is informative on a short clip but is not guaranteed by
asynchronous SLAM mapping across longer runs. Near-zero misses is a target,
not a result promised by this change.

## Remaining limits

Workers inherit scheduling policy; this change does not yet assign distinct
worker priorities or CPU affinity, or prove bounds on estimator/map-lock time.
The upstream atomic-wait spin fallback remains unchanged. Cancelling input
disconnects before joining so a full queue cannot deadlock shutdown; an OS file
read already in progress can still delay the join. Memory locking does not
prefault every future buffer or remove file I/O. The essential evidence queue
is appropriate for a finite benchmark; a continuous robot service needs a
separate bounded recording/overflow policy and a timely controller interface.

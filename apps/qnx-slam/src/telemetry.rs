//! Newline-delimited JSON telemetry for the host-side Rerun bridge.
//!
//! The QNX target has no display. This module lets the runner print a small
//! stream of events on stdout while the host draws them. A closed pipe
//! disables telemetry; a slow reader can backpressure the runner. This is
//! synchronous by design for the demo. `shortcut: move telemetry to a bounded
//! queue and a separate thread before production.`

use std::io::Write;

use kornia_3d::pose::Pose3d;
use kornia_algebra::SO3F64;
use serde::Serialize;

/// One telemetry event. `t` is the discriminator, so the stream is
/// self-describing and the host can ignore event kinds it does not know.
#[derive(Debug, Serialize)]
#[serde(tag = "t", rename_all = "snake_case")]
pub enum Event {
    /// Camera intrinsics and image size, sent once at startup.
    Rig {
        fx: f64,
        fy: f64,
        cx: f64,
        cy: f64,
        width: usize,
        height: usize,
    },
    /// One processed frame.
    Frame {
        i: usize,
        ts: u64,
        /// Camera-to-world translation.
        p: [f64; 3],
        /// Camera-to-world quaternion, xyzw.
        q: [f64; 4],
        /// Estimator time around `process_image`.
        ms: f64,
        /// Work after the scheduled point: decode + track + write.
        work_ms: f64,
        /// Output time minus the scheduled arrival; zero when unpaced.
        lateness_ms: f64,
        status: &'static str,
        kf: usize,
    },
    /// 2D keypoints in image pixels.
    Keypoints { i: usize, xy: Vec<[f32; 2]> },
    /// World-frame map points, usually sent on a keyframe.
    Map { i: usize, pts: Vec<[f32; 3]> },
    /// End-of-run counters.
    Summary {
        frames: usize,
        errors: usize,
        decode_errors: usize,
        missed: usize,
        proc_misses: usize,
        sensor_hz: f64,
        p50_work: f64,
        p95_work: f64,
        p99_work: f64,
        max_work: f64,
        p50_late: f64,
        p95_late: f64,
        p99_late: f64,
        max_late: f64,
        rss_kb: Option<i64>,
    },
}

/// Writes events as JSON lines and disables itself on the first I/O error.
pub struct Telemetry<W: Write> {
    out: W,
    enabled: bool,
}

impl<W: Write> Telemetry<W> {
    pub fn new(out: W) -> Self {
        Self { out, enabled: true }
    }

    pub fn send(&mut self, event: &Event) {
        if !self.enabled {
            return;
        }
        let ok = serde_json::to_writer(&mut self.out, event).is_ok()
            && self.out.write_all(b"\n").is_ok()
            && self.out.flush().is_ok();
        if !ok {
            // The operator station went away. Keep navigating; drop telemetry.
            self.enabled = false;
        }
    }
}

/// One bounded queue slot owns a whole frame's telemetry. Sending never waits
/// for the viewer. A blocked writer is detached after the shutdown grace period.
pub struct AsyncTelemetry {
    tx: std::sync::mpsc::SyncSender<Vec<Event>>,
    done: std::sync::mpsc::Receiver<usize>,
    worker: std::thread::JoinHandle<()>,
    pub dropped_batches: usize,
}

impl AsyncTelemetry {
    pub fn new<W: Write + Send + 'static>(out: W, capacity: usize) -> std::io::Result<Self> {
        let (tx, rx) = std::sync::mpsc::sync_channel::<Vec<Event>>(capacity);
        let (finished, done) = std::sync::mpsc::channel();
        let worker = std::thread::Builder::new()
            .name("telemetry-write".into())
            .spawn(move || {
                let mut telemetry = Telemetry::new(out);
                let mut failed = 0;
                for batch in rx {
                    if !telemetry.enabled {
                        failed += 1;
                        continue;
                    }
                    for event in batch {
                        telemetry.send(&event);
                    }
                    if !telemetry.enabled {
                        failed += 1;
                    }
                }
                let _ = finished.send(failed);
            })?;
        Ok(Self {
            tx,
            done,
            worker,
            dropped_batches: 0,
        })
    }
    pub fn send(&mut self, batch: Vec<Event>) {
        if self.tx.try_send(batch).is_err() {
            self.dropped_batches += 1;
        }
    }
    pub fn finish(self) {
        let Self {
            tx,
            done,
            worker,
            dropped_batches,
        } = self;
        drop(tx);
        match done.recv_timeout(std::time::Duration::from_secs(2)) {
            Ok(failed) => {
                let panicked = worker.join().is_err();
                eprintln!(
                    "telemetry: dropped_batches={dropped_batches} failed_batches={failed} worker_panicked={panicked}"
                );
            }
            Err(_) => {
                eprintln!(
                    "telemetry: dropped_batches={dropped_batches} shutdown_timeout=true pending_updates_incomplete=true"
                );
                drop(worker);
            }
        }
    }
}

pub enum Delivery {
    Inline(Telemetry<std::io::Stdout>),
    Async(AsyncTelemetry),
}

impl Delivery {
    pub fn new(asynchronous: bool, capacity: usize) -> std::io::Result<Self> {
        if asynchronous {
            Ok(Self::Async(AsyncTelemetry::new(
                std::io::stdout(),
                capacity,
            )?))
        } else {
            Ok(Self::Inline(Telemetry::new(std::io::stdout())))
        }
    }
    pub fn send_batch(&mut self, events: Vec<Event>) {
        match self {
            Self::Inline(t) => {
                for event in events {
                    t.send(&event);
                }
            }
            Self::Async(t) => t.send(events),
        }
    }
    pub fn send(&mut self, event: Event) {
        self.send_batch(vec![event]);
    }
    pub fn finish(self) {
        if let Self::Async(t) = self {
            t.finish();
        }
    }
}

/// Camera-to-world pose from the estimator's world-to-camera pose.
pub fn camera_to_world(pose_world_to_cam: &Pose3d) -> Pose3d {
    pose_world_to_cam.inverse()
}

/// Unit quaternion in xyzw order, matching Rerun's Python `Quaternion`.
pub fn quat_xyzw(pose: &Pose3d) -> [f64; 4] {
    let q = SO3F64::from_matrix(&pose.rotation).to_array();
    let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if norm == 0.0 {
        return [0.0, 0.0, 0.0, 1.0];
    }
    q.map(|v| v / norm)
}

#[cfg(test)]
mod tests {
    use std::io;

    use kornia_algebra::{Mat3F64, Vec3F64};

    use super::*;

    #[test]
    fn slow_writer_does_not_block_producer_and_overflow_is_counted() {
        use std::sync::{Arc, Mutex, mpsc};
        struct Blocked {
            started: Option<mpsc::Sender<()>>,
            release: mpsc::Receiver<()>,
            bytes: Arc<Mutex<Vec<u8>>>,
        }
        impl Write for Blocked {
            fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
                if let Some(started) = self.started.take() {
                    started.send(()).unwrap();
                    self.release.recv().unwrap();
                }
                self.bytes.lock().unwrap().extend_from_slice(bytes);
                Ok(bytes.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let (started, entered) = mpsc::channel();
        let (release, gate) = mpsc::channel();
        let bytes = Arc::new(Mutex::new(Vec::new()));
        let mut telemetry = AsyncTelemetry::new(
            Blocked {
                started: Some(started),
                release: gate,
                bytes: bytes.clone(),
            },
            1,
        )
        .unwrap();
        let batch = || {
            vec![Event::Keypoints {
                i: 3,
                xy: vec![[1.0, 2.0]],
            }]
        };
        telemetry.send(batch());
        entered
            .recv_timeout(std::time::Duration::from_secs(2))
            .unwrap();
        telemetry.send(batch()); // queue fills while first batch is blocked
        telemetry.send(batch()); // must return without unblocking the sink
        assert_eq!(telemetry.dropped_batches, 1);
        release.send(()).unwrap();
        telemetry.finish();
        let bytes = bytes.lock().unwrap();
        assert_eq!(bytes.iter().filter(|&&b| b == b'\n').count(), 2);
    }

    #[test]
    fn frame_serializes_with_discriminator() {
        let mut buf = Vec::new();
        let mut tel = Telemetry::new(&mut buf);
        tel.send(&Event::Frame {
            i: 42,
            ts: 123,
            p: [1.0, 2.0, 3.0],
            q: [0.0, 0.0, 0.0, 1.0],
            ms: 4.5,
            work_ms: 6.0,
            lateness_ms: 0.5,
            status: "Tracked",
            kf: 40,
        });
        let value: serde_json::Value = serde_json::from_slice(&buf).unwrap();
        assert_eq!(value["t"], "frame");
        assert_eq!(value["i"], 42);
        assert_eq!(value["status"], "Tracked");
        assert_eq!(value["p"][2], 3.0);
        assert_eq!(value["work_ms"], 6.0);
    }

    #[test]
    fn identity_rotation_is_xyzw_identity() {
        let pose = Pose3d::new(Mat3F64::IDENTITY, Vec3F64::ZERO);
        assert_eq!(quat_xyzw(&pose), [0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn camera_to_world_inverts_translation() {
        let pose = Pose3d::new(Mat3F64::IDENTITY, Vec3F64::new(1.0, 0.0, 0.0));
        let world = camera_to_world(&pose);
        assert_eq!(world.translation.x, -1.0);
    }

    #[test]
    fn summary_serializes() {
        let mut buf = Vec::new();
        let mut tel = Telemetry::new(&mut buf);
        tel.send(&Event::Summary {
            frames: 300,
            errors: 0,
            decode_errors: 0,
            missed: 0,
            proc_misses: 1,
            sensor_hz: 20.0,
            p50_work: 24.0,
            p95_work: 34.2,
            p99_work: 37.2,
            max_work: 40.2,
            p50_late: 25.0,
            p95_late: 35.0,
            p99_late: 38.0,
            max_late: 41.0,
            rss_kb: Some(64_000),
        });
        let value: serde_json::Value = serde_json::from_slice(&buf).unwrap();
        assert_eq!(value["t"], "summary");
        assert_eq!(value["missed"], 0);
        assert_eq!(value["sensor_hz"], 20.0);
        assert_eq!(value["p99_late"], 38.0);
    }

    #[test]
    fn a_broken_pipe_disables_telemetry_without_panicking() {
        struct Failing;
        impl Write for Failing {
            fn write(&mut self, _buf: &[u8]) -> io::Result<usize> {
                Err(io::Error::new(io::ErrorKind::BrokenPipe, "closed"))
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        let mut tel = Telemetry::new(Failing);
        tel.send(&Event::Frame {
            i: 0,
            ts: 0,
            p: [0.0; 3],
            q: [0.0, 0.0, 0.0, 1.0],
            ms: 1.0,
            work_ms: 1.2,
            lateness_ms: 0.0,
            status: "Tracked",
            kf: 0,
        });
        assert!(!tel.enabled);
        // A second send is a no-op, not another write attempt.
        tel.send(&Event::Summary {
            frames: 0,
            errors: 0,
            decode_errors: 0,
            missed: 0,
            proc_misses: 0,
            sensor_hz: 0.0,
            p50_work: 0.0,
            p95_work: 0.0,
            p99_work: 0.0,
            max_work: 0.0,
            p50_late: 0.0,
            p95_late: 0.0,
            p99_late: 0.0,
            max_late: 0.0,
            rss_kb: None,
        });
    }
}

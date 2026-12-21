//! Essential evidence is never silently dropped. Async capacity covers one
//! record per input frame, so even a stalled disk cannot fill it during replay.
use anyhow::{Context, Result};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::thread::{self, JoinHandle};

pub struct Record {
    pub frame: usize,
    pub timestamp_ns: u64,
    pub scheduled_ms: f64,
    pub decode_ms: f64,
    pub process_ms: f64,
    pub work_ms: f64,
    pub lateness_ms: f64,
    pub status: &'static str,
    pub preparation_ms: f64,
    pub input_wait_ms: f64,
    pub input_underrun: bool,
    pub pose: Option<[f64; 7]>,
}

pub struct Files {
    traj: BufWriter<File>,
    latency: BufWriter<File>,
}

impl Files {
    pub fn open(trajectory: &str, latency: &str) -> Result<Self> {
        let traj = BufWriter::new(File::create(trajectory).context("create trajectory")?);
        let mut latency = BufWriter::new(File::create(latency).context("create latency CSV")?);
        writeln!(
            latency,
            "frame,timestamp_ns,scheduled_ms,decode_ms,process_ms,work_ms,lateness_ms,status,preparation_ms,input_wait_ms,input_underrun"
        )?;
        Ok(Self { traj, latency })
    }
    fn write(&mut self, r: Record) -> Result<()> {
        if let Some([x, y, z, qx, qy, qz, qw]) = r.pose {
            writeln!(
                self.traj,
                "{} {x:.9} {y:.9} {z:.9} {qx:.9} {qy:.9} {qz:.9} {qw:.9}",
                r.timestamp_ns
            )?;
        }
        writeln!(
            self.latency,
            "{},{},{:.3},{:.3},{:.3},{:.3},{:.3},{},{:.3},{:.3},{}",
            r.frame,
            r.timestamp_ns,
            r.scheduled_ms,
            r.decode_ms,
            r.process_ms,
            r.work_ms,
            r.lateness_ms,
            r.status,
            r.preparation_ms,
            r.input_wait_ms,
            r.input_underrun
        )?;
        Ok(())
    }
    fn finish(mut self) -> Result<()> {
        self.traj.flush().context("flush trajectory")?;
        self.latency.flush().context("flush timing CSV")
    }
}

pub enum Output {
    Inline(Files),
    Async {
        tx: SyncSender<Record>,
        worker: JoinHandle<Result<()>>,
    },
}

impl Output {
    pub fn new(files: Files, asynchronous: bool, frames: usize) -> Result<Self> {
        if !asynchronous {
            return Ok(Self::Inline(files));
        }
        let (tx, rx) = mpsc::sync_channel(frames.max(1));
        let worker = thread::Builder::new()
            .name("evidence-write".into())
            .spawn(move || {
                let mut files = files;
                for record in rx {
                    files.write(record)?;
                }
                files.finish()
            })?;
        Ok(Self::Async { tx, worker })
    }
    pub fn write(&mut self, record: Record) -> Result<()> {
        match self {
            Self::Inline(files) => files.write(record),
            Self::Async { tx, .. } => tx.try_send(record).map_err(|err| match err {
                TrySendError::Full(_) => {
                    anyhow::anyhow!("evidence capacity exhausted; benchmark incomplete")
                }
                TrySendError::Disconnected(_) => {
                    anyhow::anyhow!("evidence writer failed; benchmark incomplete")
                }
            }),
        }
    }
    pub fn finish(self) -> Result<()> {
        match self {
            Self::Inline(files) => files.finish(),
            Self::Async { tx, worker } => {
                drop(tx);
                worker
                    .join()
                    .map_err(|_| anyhow::anyhow!("evidence writer panicked"))?
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(target_os = "linux")]
    #[test]
    fn evidence_flush_failure_invalidates_the_run() {
        let files = Files::open("/dev/full", "/dev/null").unwrap();
        let mut output = Output::new(files, true, 1).unwrap();
        output
            .write(Record {
                frame: 0,
                timestamp_ns: 0,
                scheduled_ms: 0.0,
                decode_ms: 0.0,
                process_ms: 0.0,
                work_ms: 0.0,
                lateness_ms: 0.0,
                status: "Tracked",
                preparation_ms: 0.0,
                input_wait_ms: 0.0,
                input_underrun: false,
                pose: Some([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]),
            })
            .unwrap();
        assert!(output.finish().is_err());
    }
    #[test]
    fn async_finish_drains_every_pose_and_timing_row() {
        let root = std::env::temp_dir().join(format!("qnx-output-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let trajectory = root.join("trajectory.txt");
        let latency = root.join("latency.csv");
        let files = Files::open(trajectory.to_str().unwrap(), latency.to_str().unwrap()).unwrap();
        let mut output = Output::new(files, true, 3).unwrap();
        for frame in 0..3 {
            output
                .write(Record {
                    frame,
                    timestamp_ns: frame as u64,
                    scheduled_ms: frame as f64 * 50.0,
                    decode_ms: 2.0,
                    process_ms: 10.0,
                    work_ms: 11.0,
                    lateness_ms: 11.0,
                    status: "Tracked",
                    preparation_ms: 3.0,
                    input_wait_ms: 0.0,
                    input_underrun: false,
                    pose: Some([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]),
                })
                .unwrap();
        }
        output.finish().unwrap();
        assert_eq!(
            std::fs::read_to_string(&trajectory)
                .unwrap()
                .lines()
                .count(),
            3
        );
        let csv = std::fs::read_to_string(&latency).unwrap();
        assert_eq!(csv.lines().count(), 4);
        assert!(csv.lines().last().unwrap().starts_with("2,2,100.000,"));
        std::fs::remove_file(trajectory).unwrap();
        std::fs::remove_file(latency).unwrap();
        std::fs::remove_dir(root).unwrap();
    }
}

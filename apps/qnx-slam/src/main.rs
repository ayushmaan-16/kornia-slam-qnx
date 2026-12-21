//! Monocular EuRoC replay on top of kornia-slam.
//!
//! This is the QNX port's harness, not a replacement for `kornia-slam-app`.
//! It loads one EuRoC cam0 stream, feeds the frames to `SlamSystem`, writes a
//! TUM trajectory, records end-to-end frame timing, and optionally emits JSON
//! telemetry for the host-side Rerun bridge.

mod output;
mod prefetch;
mod rt;
mod telemetry;

use std::fs::File;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use argh::FromArgs;
use image::{GrayImage, Luma};
use kornia_3d::camera::PinholeCamera;
use kornia_3d::pose::Pose3d;
use kornia_image::{Image, ImageSize};
use kornia_slam::system::FrontendConfig;
use kornia_slam::{SensorRig, SlamSystem, SystemConfig, TrackingStatus};
use serde::Deserialize;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pace {
    /// Fixed wall-clock cadence from `--rate`.
    Fixed,
    /// EuRoC timestamps: sleep until each frame's source time.
    Timestamps,
}

#[derive(FromArgs)]
/// Replay a EuRoC cam0 sequence through kornia-slam and write a TUM trajectory.
struct Args {
    /// euroc sequence directory (contains mav0/cam0)
    #[argh(option)]
    data: String,

    /// first frame to process
    #[argh(option, default = "0")]
    start_frame: usize,

    /// number of frames to process; 0 = all
    #[argh(option, default = "0")]
    max_frames: usize,

    /// pacing: fixed (use --rate) or timestamps (use the dataset clock)
    #[argh(option, default = "\"fixed\".to_string()")]
    pace: String,

    /// fixed replay rate in Hz; 0 = unpaced; ignored with --pace timestamps
    #[argh(option, default = "20.0")]
    rate: f64,

    /// image scale factor and intrinsic scale (1.0 = native, 0.5 = half)
    #[argh(option, default = "1.0")]
    scale: f64,

    /// ORB keypoints per frame; lower is faster
    #[argh(option, default = "1000")]
    keypoints: usize,

    /// trajectory output in TUM format
    #[argh(option, default = "\"traj.txt\".to_string()")]
    trajectory_out: String,

    /// per-frame end-to-end timing CSV
    #[argh(option, default = "\"latency.csv\".to_string()")]
    latency_out: String,

    /// emit newline-delimited json telemetry on stdout
    #[argh(switch)]
    telemetry: bool,

    /// include 2d keypoints in telemetry
    #[argh(switch)]
    telemetry_keypoints: bool,

    /// include map points in telemetry on keyframes
    #[argh(switch)]
    telemetry_map: bool,

    /// request sched_fifo for this process (QNX and Linux)
    #[argh(switch)]
    sched_fifo: bool,

    /// scheduling priority used with sched_fifo
    #[argh(option, default = "10")]
    priority: i32,

    /// lock current and future pages into memory
    #[argh(switch)]
    mlockall: bool,

    /// drop every Nth frame after the first (0 = never)
    #[argh(option, default = "0")]
    drop_every: usize,

    /// replace every Nth frame after the first with a black image (0 = never)
    #[argh(option, default = "0")]
    blank_every: usize,

    /// sleep before every Nth frame after the first (0 = never)
    #[argh(option, default = "0")]
    delay_every: usize,

    /// delay in milliseconds for --delay-every
    #[argh(option, default = "100.0")]
    delay_ms: f64,

    /// drop frames more than one period late instead of processing them
    #[argh(switch)]
    drop_late: bool,

    /// prepared-image queue capacity; 0 preserves sequential preparation
    #[argh(option, default = "0")]
    prefetch: usize,

    /// write evidence and telemetry outside the processing thread
    #[argh(switch)]
    async_output: bool,

    /// bounded telemetry queue capacity in frame batches
    #[argh(option, default = "8")]
    telemetry_capacity: usize,
}

#[derive(Debug, Deserialize)]
struct SensorYaml {
    resolution: [usize; 2],
    intrinsics: [f64; 4],
    distortion_coefficients: [f64; 4],
}

#[derive(Clone)]
struct Frame {
    timestamp_ns: u64,
    path: PathBuf,
}

fn load_euroc(data: &Path) -> Result<(PinholeCamera, ImageSize, Vec<Frame>)> {
    let cam = data.join("mav0").join("cam0");
    let sensor_path = cam.join("sensor.yaml");
    let sensor: SensorYaml = serde_yaml::from_reader(
        File::open(&sensor_path).with_context(|| format!("open {}", sensor_path.display()))?,
    )
    .with_context(|| format!("parse {}", sensor_path.display()))?;

    let [fx, fy, cx, cy] = sensor.intrinsics;
    let [k1, k2, p1, p2] = sensor.distortion_coefficients;
    let camera = PinholeCamera {
        fx,
        fy,
        cx,
        cy,
        k1,
        k2,
        p1,
        p2,
    };
    let [width, height] = sensor.resolution;
    let size = ImageSize { width, height };

    let csv_path = cam.join("data.csv");
    let file = File::open(&csv_path).with_context(|| format!("open {}", csv_path.display()))?;
    let mut frames = Vec::new();
    for line in BufReader::new(file).lines() {
        let line = line?;
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (stamp, name) = line
            .split_once(',')
            .with_context(|| format!("bad row in {}", csv_path.display()))?;
        frames.push(Frame {
            timestamp_ns: stamp.trim().parse().context("timestamp")?,
            path: cam.join("data").join(name.trim()),
        });
    }
    anyhow::ensure!(!frames.is_empty(), "no frames in {}", csv_path.display());
    anyhow::ensure!(
        frames
            .windows(2)
            .all(|pair| pair[0].timestamp_ns < pair[1].timestamp_ns),
        "timestamps in {} are not strictly increasing",
        csv_path.display()
    );
    Ok((camera, size, frames))
}

fn finite(pose: &Pose3d) -> bool {
    pose.rotation.is_finite()
        && pose.translation.x.is_finite()
        && pose.translation.y.is_finite()
        && pose.translation.z.is_finite()
}

fn pose_values(pose_world_to_cam: &Pose3d) -> Option<[f64; 7]> {
    let world_from_cam = telemetry::camera_to_world(pose_world_to_cam);
    if !finite(&world_from_cam) {
        return None;
    }
    let t = world_from_cam.translation;
    let [qx, qy, qz, qw] = telemetry::quat_xyzw(&world_from_cam);
    Some([t.x, t.y, t.z, qx, qy, qz, qw])
}

struct Prepared {
    image: Image<u8, 1>,
    decode_ms: f64,
    preparation_ms: f64,
}

fn prepare(frame: &Frame, size: ImageSize, scale: f64, blank: bool) -> Result<Prepared> {
    let started = Instant::now();
    let decoded = image::open(&frame.path)
        .with_context(|| format!("open {}", frame.path.display()))?
        .to_luma8();
    let decode_ms = started.elapsed().as_secs_f64() * 1000.0;
    let img = if blank {
        GrayImage::from_pixel(size.width as u32, size.height as u32, Luma([0]))
    } else if (scale - 1.0).abs() > f64::EPSILON {
        image::imageops::resize(
            &decoded,
            size.width as u32,
            size.height as u32,
            image::imageops::FilterType::Triangle,
        )
    } else {
        decoded
    };
    let image = Image::<u8, 1>::from_size_slice(
        ImageSize {
            width: img.width() as usize,
            height: img.height() as usize,
        },
        img.as_raw(),
    )?;
    Ok(Prepared {
        image,
        decode_ms,
        preparation_ms: started.elapsed().as_secs_f64() * 1000.0,
    })
}

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx]
}

fn status_str(status: TrackingStatus) -> &'static str {
    match status {
        TrackingStatus::Tracked => "Tracked",
        TrackingStatus::KeyframeAccepted => "KeyframeAccepted",
        TrackingStatus::Skipped => "Skipped",
    }
}

#[cfg(test)]
mod preparation_tests {
    use super::*;
    #[test]
    fn buffered_images_match_sequential_pixels_and_preserve_error_order() {
        let root = std::env::temp_dir().join(format!("qnx-prepare-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let path = root.join("frame.png");
        GrayImage::from_fn(8, 8, |x, y| Luma([(x * 17 + y * 3) as u8]))
            .save(&path)
            .unwrap();
        let frame = Frame {
            timestamp_ns: 123,
            path,
        };
        let missing = Frame {
            timestamp_ns: 124,
            path: root.join("missing.png"),
        };
        let size = ImageSize {
            width: 4,
            height: 4,
        };
        let cases = vec![
            (frame.clone(), false),
            (missing, false),
            (frame.clone(), true),
        ];
        let stream = prefetch::Prefetch::start(cases, 2, move |(frame, blank)| {
            (frame.timestamp_ns, prepare(&frame, size, 0.5, blank))
        })
        .unwrap();
        let ((stamp, normal), _, _) = stream.next().unwrap();
        assert_eq!(stamp, 123);
        assert_eq!(
            normal.unwrap().image.as_slice(),
            prepare(&frame, size, 0.5, false).unwrap().image.as_slice()
        );
        let ((stamp, error), _, _) = stream.next().unwrap();
        assert_eq!(stamp, 124);
        assert!(error.is_err());
        let ((stamp, blank), _, _) = stream.next().unwrap();
        assert_eq!(stamp, 123);
        assert_eq!(blank.unwrap().image.as_slice(), &[0; 16]);
        drop(stream);
        std::fs::remove_file(frame.path).unwrap();
        std::fs::remove_dir(root).unwrap();
    }
}

fn main() -> Result<()> {
    let args: Args = argh::from_env();

    let pace = match args.pace.as_str() {
        "fixed" => Pace::Fixed,
        "timestamps" => Pace::Timestamps,
        other => anyhow::bail!("--pace must be 'fixed' or 'timestamps', got {other:?}"),
    };
    anyhow::ensure!(
        args.scale.is_finite() && args.scale > 0.0,
        "--scale must be finite and positive"
    );
    anyhow::ensure!(
        args.rate.is_finite() && args.rate >= 0.0,
        "--rate must be finite and non-negative"
    );
    anyhow::ensure!(
        args.delay_ms.is_finite() && args.delay_ms >= 0.0,
        "--delay-ms must be finite and non-negative"
    );
    anyhow::ensure!(args.prefetch <= 64, "--prefetch must be 0..64");
    anyhow::ensure!(
        (1..=64).contains(&args.telemetry_capacity),
        "--telemetry-capacity must be 1..64"
    );
    anyhow::ensure!(args.keypoints > 0, "--keypoints must be positive");

    if args.mlockall {
        match rt::lock_memory() {
            Ok(()) => eprintln!("mlockall: current and future pages locked"),
            Err(err) => eprintln!("mlockall: failed: {err}"),
        }
    }

    if args.sched_fifo {
        match rt::set_realtime_priority(args.priority) {
            Ok(()) => eprintln!("sched: SCHED_FIFO priority {}", args.priority),
            Err(err) => eprintln!("sched: SCHED_FIFO failed: {err}"),
        }
    }

    let (mut camera, mut size, frames) = load_euroc(Path::new(&args.data))?;
    if (args.scale - 1.0).abs() > f64::EPSILON {
        camera.fx *= args.scale;
        camera.fy *= args.scale;
        camera.cx *= args.scale;
        camera.cy *= args.scale;
        size = ImageSize {
            width: (size.width as f64 * args.scale).round() as usize,
            height: (size.height as f64 * args.scale).round() as usize,
        };
    }
    let rig = (
        camera.fx,
        camera.fy,
        camera.cx,
        camera.cy,
        size.width,
        size.height,
    );
    anyhow::ensure!(
        size.width > 0 && size.height > 0,
        "scaled image must be nonempty"
    );

    let start = args.start_frame.min(frames.len());
    let end = if args.max_frames == 0 {
        frames.len()
    } else {
        start.saturating_add(args.max_frames).min(frames.len())
    };
    let frames = &frames[start..end];
    anyhow::ensure!(!frames.is_empty(), "empty frame window");

    let first_ts = frames[0].timestamp_ns;
    let period_ms = match pace {
        Pace::Timestamps => {
            if frames.len() >= 2 {
                (frames[1].timestamp_ns - frames[0].timestamp_ns) as f64 / 1e6
            } else if args.rate > 0.0 {
                1000.0 / args.rate
            } else {
                50.0
            }
        }
        Pace::Fixed if args.rate > 0.0 => 1000.0 / args.rate,
        Pace::Fixed => f64::INFINITY,
    };
    let sensor_hz = if period_ms.is_finite() && period_ms > 0.0 {
        1000.0 / period_ms
    } else {
        0.0
    };
    let has_schedule = pace == Pace::Timestamps || (pace == Pace::Fixed && args.rate > 0.0);

    let mut config = SystemConfig::default();
    if let Some(orb) = config.pipeline.orb_mut() {
        match &mut orb.frontend {
            FrontendConfig::Orb(frontend) => frontend.n_keypoints = args.keypoints,
        }
    }
    let mut system = SlamSystem::build(config, SensorRig::mono(camera, size))?;

    let prepared = if args.prefetch > 0 {
        let input: Vec<_> = frames.iter().cloned().enumerate().collect();
        let scale = args.scale;
        let blank_every = args.blank_every;
        Some(prefetch::Prefetch::start(
            input,
            args.prefetch,
            move |(idx, frame)| {
                let blank = blank_every > 0 && idx > 0 && idx % blank_every == 0;
                (idx, prepare(&frame, size, scale, blank))
            },
        )?)
    } else {
        None
    };
    let startup_ms = prepared.as_ref().map_or(0.0, |p| p.startup_ms);
    eprintln!(
        "pipeline: prefetch={} startup_preparation_ms={startup_ms:.3} async_output={} telemetry_capacity={}",
        args.prefetch, args.async_output, args.telemetry_capacity
    );

    let mut tel = if args.telemetry {
        let mut telemetry_out =
            telemetry::Delivery::new(args.async_output, args.telemetry_capacity)?;
        telemetry_out.send(telemetry::Event::Rig {
            fx: rig.0,
            fy: rig.1,
            cx: rig.2,
            cy: rig.3,
            width: rig.4,
            height: rig.5,
        });
        Some(telemetry_out)
    } else {
        None
    };

    let mut evidence = output::Output::new(
        output::Files::open(&args.trajectory_out, &args.latency_out)?,
        args.async_output,
        frames.len(),
    )?;

    let run_start = Instant::now();
    let mut work_times = Vec::with_capacity(frames.len());
    let mut process_times = Vec::with_capacity(frames.len());
    let mut lateness_times = Vec::with_capacity(frames.len());
    let mut missed = 0usize;
    let mut proc_misses = 0usize;
    let mut dropped = 0usize;
    let mut errors = 0usize;
    let mut decode_errors = 0usize;
    let mut input_underruns = 0usize;

    for (idx, frame) in frames.iter().enumerate() {
        let scheduled = if pace == Pace::Timestamps {
            run_start + Duration::from_nanos(frame.timestamp_ns - first_ts)
        } else if pace == Pace::Fixed && args.rate > 0.0 {
            run_start + Duration::from_secs_f64(idx as f64 / args.rate)
        } else {
            Instant::now()
        };

        if has_schedule {
            let now = Instant::now();
            if scheduled > now {
                std::thread::sleep(scheduled - now);
            }
        }

        let frame_start = Instant::now();
        let scheduled_ms = scheduled.saturating_duration_since(run_start).as_secs_f64() * 1000.0;
        let lateness_before_ms = if has_schedule {
            frame_start
                .saturating_duration_since(scheduled)
                .as_secs_f64()
                * 1000.0
        } else {
            0.0
        };
        let mut record = output::Record {
            frame: start + idx,
            timestamp_ns: frame.timestamp_ns,
            scheduled_ms,
            decode_ms: 0.0,
            process_ms: 0.0,
            work_ms: 0.0,
            lateness_ms: lateness_before_ms,
            status: "Skipped",
            preparation_ms: 0.0,
            input_wait_ms: 0.0,
            input_underrun: false,
            pose: None,
        };

        if args.drop_late && has_schedule && lateness_before_ms > period_ms {
            dropped += 1;
            record.status = "DroppedLate";
            evidence.write(record)?;
            continue;
        }

        if args.drop_every > 0 && idx > 0 && idx % args.drop_every == 0 {
            dropped += 1;
            record.status = "Dropped";
            evidence.write(record)?;
            continue;
        }

        if args.delay_every > 0 && idx > 0 && idx % args.delay_every == 0 {
            std::thread::sleep(Duration::from_secs_f64(args.delay_ms / 1000.0));
        }

        let blank = args.blank_every > 0 && idx > 0 && idx % args.blank_every == 0;
        let input = if let Some(prefetched) = prepared.as_ref() {
            loop {
                let ((prepared_idx, result), underrun, wait_ms) = prefetched.next()?;
                record.input_underrun |= underrun;
                record.input_wait_ms += wait_ms;
                if prepared_idx < idx {
                    continue;
                } // dropped frames need no estimator call
                anyhow::ensure!(prepared_idx == idx, "prefetch frame order mismatch");
                break result;
            }
        } else {
            prepare(frame, size, args.scale, blank)
        };
        if record.input_underrun {
            input_underruns += 1;
        }
        let prepared_image = match input {
            Ok(image) => image,
            Err(err) => {
                decode_errors += 1;
                errors += 1;
                missed += 1;
                let lateness_ms = if has_schedule {
                    Instant::now()
                        .saturating_duration_since(scheduled)
                        .as_secs_f64()
                        * 1000.0
                } else {
                    0.0
                };
                lateness_times.push(lateness_ms);
                eprintln!(
                    "frame {}: decode {}: {err}",
                    start + idx,
                    frame.path.display()
                );
                record.status = "DecodeError";
                record.lateness_ms = lateness_ms;
                evidence.write(record)?;
                continue;
            }
        };
        let decode_ms = prepared_image.decode_ms;
        record.decode_ms = decode_ms;
        record.preparation_ms = prepared_image.preparation_ms;

        let process_start = Instant::now();
        let result = system.process_image(frame.timestamp_ns as f64 * 1e-9, &prepared_image.image);
        let process_ms = process_start.elapsed().as_secs_f64() * 1000.0;
        if process_ms > period_ms {
            proc_misses += 1;
        }

        match result {
            Ok(result) => {
                if result.status != TrackingStatus::Skipped {
                    record.pose = pose_values(&result.pose_world_to_cam);
                }

                let output_time = Instant::now();
                let work_ms = output_time
                    .saturating_duration_since(frame_start)
                    .as_secs_f64()
                    * 1000.0;
                let lateness_ms = if has_schedule {
                    output_time
                        .saturating_duration_since(scheduled)
                        .as_secs_f64()
                        * 1000.0
                } else {
                    0.0
                };
                if has_schedule && lateness_ms > period_ms {
                    missed += 1;
                }
                work_times.push(work_ms);
                process_times.push(process_ms);
                lateness_times.push(lateness_ms);

                let world = telemetry::camera_to_world(&result.pose_world_to_cam);
                if let Some(t) = tel.as_mut() {
                    let mut events = Vec::with_capacity(3);
                    if finite(&world) {
                        events.push(telemetry::Event::Frame {
                            i: start + idx,
                            ts: frame.timestamp_ns,
                            p: [
                                world.translation.x,
                                world.translation.y,
                                world.translation.z,
                            ],
                            q: telemetry::quat_xyzw(&world),
                            ms: process_ms,
                            work_ms,
                            lateness_ms,
                            status: status_str(result.status),
                            kf: system.current_keyframe_idx().unwrap_or(start + idx),
                        });
                    }
                    if args.telemetry_keypoints {
                        let keypoints = system.frontend_observation().keypoints_xy.clone();
                        events.push(telemetry::Event::Keypoints {
                            i: start + idx,
                            xy: keypoints,
                        });
                    }
                    if args.telemetry_map && result.status == TrackingStatus::KeyframeAccepted {
                        let mut pts = Vec::new();
                        system.with_map_points(|map| {
                            pts.extend(map.iter().filter(|p| !p.culled).take(5000).map(|p| {
                                [
                                    p.position.x as f32,
                                    p.position.y as f32,
                                    p.position.z as f32,
                                ]
                            }));
                        });
                        events.push(telemetry::Event::Map {
                            i: start + idx,
                            pts,
                        });
                    }
                    t.send_batch(events);
                }

                record.process_ms = process_ms;
                record.work_ms = work_ms;
                record.lateness_ms = lateness_ms;
                record.status = status_str(result.status);
                evidence.write(record)?;
            }
            Err(err) => {
                errors += 1;
                missed += 1;
                let output_time = Instant::now();
                let work_ms = output_time
                    .saturating_duration_since(frame_start)
                    .as_secs_f64()
                    * 1000.0;
                let lateness_ms = if has_schedule {
                    output_time
                        .saturating_duration_since(scheduled)
                        .as_secs_f64()
                        * 1000.0
                } else {
                    0.0
                };
                lateness_times.push(lateness_ms);
                record.process_ms = process_ms;
                record.work_ms = work_ms;
                record.lateness_ms = lateness_ms;
                record.status = "error";
                evidence.write(record)?;
                eprintln!("frame {}: {err}", start + idx);
            }
        }
    }

    drop(prepared); // cancel unneeded preparation before draining outputs
    evidence.finish()?;
    eprintln!("pipeline: input_underruns={input_underruns} startup_preparation_ms={startup_ms:.3}");

    work_times.sort_by(|a, b| a.partial_cmp(b).unwrap());
    process_times.sort_by(|a, b| a.partial_cmp(b).unwrap());
    lateness_times.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let attempted = frames.len() - dropped;
    let p50_work = percentile(&work_times, 0.50);
    let p95_work = percentile(&work_times, 0.95);
    let p99_work = percentile(&work_times, 0.99);
    let max_work = work_times.last().copied().unwrap_or(0.0);
    let p50_late = percentile(&lateness_times, 0.50);
    let p95_late = percentile(&lateness_times, 0.95);
    let p99_late = percentile(&lateness_times, 0.99);
    let max_late = lateness_times.last().copied().unwrap_or(0.0);
    let proc_p50 = percentile(&process_times, 0.50);
    let proc_p99 = percentile(&process_times, 0.99);
    let rss_kb = rt::max_rss_kb();
    let rss = rss_kb
        .map(|kb| format!("{kb}"))
        .unwrap_or_else(|| "n/a".to_string());
    let summary = format!(
        "frames={attempted} errors={errors} decode_errors={decode_errors} dropped={dropped} \
         pace={:?} sensor_hz={sensor_hz:.1} period_ms={period_ms:.1} \
         missed={missed} proc_misses={proc_misses} \
         p50_work={p50_work:.1}ms p95_work={p95_work:.1}ms p99_work={p99_work:.1}ms \
         max_work={max_work:.1}ms p50_late={p50_late:.1}ms p95_late={p95_late:.1}ms \
         p99_late={p99_late:.1}ms max_late={max_late:.1}ms \
         p50_proc={proc_p50:.1}ms p99_proc={proc_p99:.1}ms rss_kb={rss}",
        pace
    );

    if let Some(t) = tel.as_mut() {
        t.send(telemetry::Event::Summary {
            frames: attempted,
            errors,
            decode_errors,
            missed,
            proc_misses,
            sensor_hz,
            p50_work,
            p95_work,
            p99_work,
            max_work,
            p50_late,
            p95_late,
            p99_late,
            max_late,
            rss_kb,
        });
        eprintln!("{summary}");
    } else {
        println!("{summary}");
    }
    if let Some(t) = tel {
        t.finish();
    }
    anyhow::ensure!(
        errors == 0,
        "{errors} input/processing errors; benchmark failed"
    );

    Ok(())
}

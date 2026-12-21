//! Bounded, ordered replay preparation. No estimator state crosses this boundary.
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

pub struct Prefetch<T> {
    receiver: Option<Receiver<T>>,
    worker: Option<JoinHandle<()>>,
    pub startup_ms: f64,
}

impl<T: Send + 'static> Prefetch<T> {
    pub fn start<I, F>(items: I, capacity: usize, mut prepare: F) -> std::io::Result<Self>
    where
        I: IntoIterator + Send + 'static,
        I::IntoIter: Send,
        I::Item: Send,
        F: FnMut(I::Item) -> T + Send + 'static,
    {
        assert!(capacity > 0);
        let started = Instant::now();
        let (tx, receiver) = mpsc::sync_channel(capacity);
        let (ready_tx, ready_rx) = mpsc::sync_channel(0);
        let worker = thread::Builder::new()
            .name("image-prepare".into())
            .spawn(move || {
                let mut ready = Some(ready_tx);
                for (idx, item) in items.into_iter().enumerate() {
                    if tx.send(prepare(item)).is_err() {
                        return;
                    }
                    if idx + 1 == capacity {
                        if let Some(ready) = ready.take() {
                            let _ = ready.send(());
                        }
                    }
                }
                // Short clips and empty streams must not deadlock startup.
                if let Some(ready) = ready.take() {
                    let _ = ready.send(());
                }
            })?;
        ready_rx
            .recv()
            .map_err(|_| std::io::Error::other("preparation worker failed during startup"))?;
        Ok(Self {
            receiver: Some(receiver),
            worker: Some(worker),
            startup_ms: started.elapsed().as_secs_f64() * 1000.0,
        })
    }

    /// A miss here records that an image was unavailable when requested.
    pub fn next(&self) -> anyhow::Result<(T, bool, f64)> {
        let receiver = self.receiver.as_ref().unwrap();
        match receiver.try_recv() {
            Ok(value) => Ok((value, false, 0.0)),
            Err(TryRecvError::Disconnected) => {
                anyhow::bail!("preparation stream ended unexpectedly")
            }
            Err(TryRecvError::Empty) => {
                let started = Instant::now();
                let value = receiver
                    .recv()
                    .map_err(|_| anyhow::anyhow!("preparation worker failed"))?;
                Ok((value, true, started.elapsed().as_secs_f64() * 1000.0))
            }
        }
    }
}

impl<T> Drop for Prefetch<T> {
    fn drop(&mut self) {
        // Disconnect before joining: a producer blocked on a full queue wakes.
        self.receiver.take();
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn short_clip_order_and_full_queue_cancellation() {
        let stream = Prefetch::start(0..2, 4, |i| i * 2).unwrap();
        assert_eq!(stream.next().unwrap().0, 0);
        assert_eq!(stream.next().unwrap().0, 2);
        drop(stream);
        let stream = Prefetch::start(0..100, 2, |i| i).unwrap();
        drop(stream); // used to deadlock if receiver was not disconnected first
    }
    #[test]
    fn underrun_wait_is_visible() {
        let (go, gate) = mpsc::channel();
        let stream = Prefetch::start(0..2, 1, move |i| {
            if i == 1 {
                gate.recv().unwrap();
            }
            i
        })
        .unwrap();
        assert_eq!(stream.next().unwrap().0, 0);
        let release = thread::spawn(move || {
            thread::sleep(std::time::Duration::from_millis(20));
            go.send(()).unwrap();
        });
        let (value, underrun, _) = stream.next().unwrap();
        assert_eq!(value, 1);
        assert!(underrun);
        release.join().unwrap();
    }
}

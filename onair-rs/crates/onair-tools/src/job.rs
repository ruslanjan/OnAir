// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A background job: one closure on its own thread, the result taken later
//! without waiting. A panic in the job gives an error, not a crash.

use crossbeam_channel::Receiver;

/// A running or finished job with a result of type `T`.
pub struct Job<T: Send + 'static> {
    rx: Receiver<Result<T, String>>,
    done: bool,
}

impl<T: Send + 'static> Job<T> {
    /// Start `f` on a new thread.
    pub fn spawn(name: &str, f: impl FnOnce() -> T + Send + 'static) -> Job<T> {
        let (tx, rx) = crossbeam_channel::bounded(1);
        let r = std::thread::Builder::new()
            .name(format!("tools-{name}"))
            .spawn(move || {
                let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f))
                    .map_err(|e| {
                        e.downcast_ref::<&str>()
                            .map(|s| s.to_string())
                            .or_else(|| e.downcast_ref::<String>().cloned())
                            .unwrap_or_else(|| "the job failed".into())
                    });
                let _ = tx.send(r);
            });
        let mut job = Job { rx, done: false };
        if r.is_err() {
            job.done = true;
        }
        job
    }

    /// The result, once (None while it runs, and after it was taken).
    pub fn poll(&mut self) -> Option<Result<T, String>> {
        if self.done {
            return None;
        }
        match self.rx.try_recv() {
            Ok(r) => {
                self.done = true;
                Some(r)
            }
            Err(crossbeam_channel::TryRecvError::Empty) => None,
            Err(crossbeam_channel::TryRecvError::Disconnected) => {
                self.done = true;
                Some(Err("the job ended without a result".into()))
            }
        }
    }

    /// True while the job runs.
    pub fn running(&self) -> bool {
        !self.done
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wait<T: Send>(j: &mut Job<T>) -> Result<T, String> {
        for _ in 0..1000 {
            if let Some(r) = j.poll() {
                return r;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        panic!("job did not end");
    }

    #[test]
    fn gives_the_result_once() {
        let mut j = Job::spawn("t", || 6 * 7);
        assert_eq!(wait(&mut j), Ok(42));
        assert!(j.poll().is_none());
        assert!(!j.running());
    }

    #[test]
    fn a_panic_is_an_error() {
        let mut j: Job<u32> = Job::spawn("t", || panic!("boom"));
        assert_eq!(wait(&mut j), Err("boom".to_string()));
    }
}

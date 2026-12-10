// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rig and rotator links on their own threads, for the UI: commands go into
//! a bounded queue (a full queue drops the command and counts it), the
//! state is a snapshot behind a mutex that is held only to copy.

use crate::cal::Calibration;
use crate::keeper::{Keeper, State};
use crate::{Mode, Position, Rotator};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

const QUEUE: usize = 16;

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// What the UI asks of the rig. PTT is not here: the rig is keyed only
/// through the transmitter's checks (`keeper::Keeper::ptt`).
#[derive(Debug, Clone, PartialEq)]
pub enum RigCmd {
    Connect(String),
    Disconnect,
    SetFreq(f64),
    SetMode(Mode),
}

#[derive(Debug, Clone, PartialEq)]
pub struct RigStatus {
    pub state: State,
    pub name: String,
    pub dial: f64,
    pub mode: Option<Mode>,
    /// Empty when fine.
    pub error: String,
    pub dropped: u64,
}

impl Default for RigStatus {
    fn default() -> Self {
        RigStatus {
            state: State::Off,
            name: String::new(),
            dial: 0.0,
            mode: None,
            error: String::new(),
            dropped: 0,
        }
    }
}

struct Shared<S> {
    status: Mutex<S>,
    stop: AtomicBool,
    dropped: AtomicU64,
}

/// A worker thread with a command queue.
struct Worker<C, S> {
    tx: SyncSender<C>,
    shared: Arc<Shared<S>>,
    thread: Option<JoinHandle<()>>,
}

impl<C: Send + 'static, S: Default + Clone + Send + 'static> Worker<C, S> {
    fn spawn(name: &str, body: impl FnOnce(Receiver<C>, Arc<Shared<S>>) + Send + 'static) -> Self {
        let (tx, rx) = sync_channel(QUEUE);
        let shared = Arc::new(Shared {
            status: Mutex::new(S::default()),
            stop: AtomicBool::new(false),
            dropped: AtomicU64::new(0),
        });
        let s2 = Arc::clone(&shared);
        let thread = std::thread::Builder::new()
            .name(name.into())
            .spawn(move || body(rx, s2))
            .ok();
        Worker { tx, shared, thread }
    }

    fn send(&self, c: C) -> bool {
        match self.tx.try_send(c) {
            Ok(()) => true,
            Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) => {
                self.shared.dropped.fetch_add(1, Ordering::Relaxed);
                false
            }
        }
    }

    fn status(&self) -> S {
        lock(&self.shared.status).clone()
    }
}

impl<C, S> Drop for Worker<C, S> {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// A rig on its own thread: watched, re-opened when it stops answering.
pub struct RigWorker(Worker<RigCmd, RigStatus>);

impl Default for RigWorker {
    fn default() -> Self {
        Self::new()
    }
}

impl RigWorker {
    pub fn new() -> RigWorker {
        RigWorker(Worker::spawn("rusty-air-sdr-rig", |rx, sh| {
            let t0 = Instant::now();
            let mut keeper: Option<Keeper> = None;
            let mut err = String::new();
            let mut mode = None;
            let mut last_mode = Instant::now() - Duration::from_secs(10);
            while !sh.stop.load(Ordering::Relaxed) {
                match rx.recv_timeout(Duration::from_millis(200)) {
                    Ok(RigCmd::Connect(spec)) => {
                        let mut k = Keeper::new(Box::new(move || crate::open_rig(&spec)));
                        err = k.connect().err().map(|e| e.to_string()).unwrap_or_default();
                        keeper = Some(k);
                        mode = None;
                        last_mode = Instant::now() - Duration::from_secs(10);
                    }
                    Ok(RigCmd::Disconnect) => {
                        if let Some(k) = keeper.as_mut() {
                            k.disconnect();
                        }
                        keeper = None;
                        err.clear();
                    }
                    Ok(RigCmd::SetFreq(hz)) => {
                        if let Some(k) = keeper.as_mut() {
                            err = k
                                .tune_for_tx(hz, None, 20.0)
                                .err()
                                .map(|e| e.to_string())
                                .unwrap_or_default();
                        }
                    }
                    Ok(RigCmd::SetMode(m)) => {
                        if let Some(r) = keeper.as_mut().and_then(Keeper::rig_mut) {
                            err = r
                                .set_mode(m)
                                .err()
                                .map(|e| e.to_string())
                                .unwrap_or_default();
                            last_mode = Instant::now() - Duration::from_secs(10);
                        }
                    }
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => break,
                }
                let Some(k) = keeper.as_mut() else {
                    *lock(&sh.status) = RigStatus {
                        error: err.clone(),
                        dropped: sh.dropped.load(Ordering::Relaxed),
                        ..RigStatus::default()
                    };
                    continue;
                };
                k.tick(t0.elapsed().as_secs_f64(), 2.0);
                if last_mode.elapsed() > Duration::from_secs(2)
                    && let Some(r) = k.rig_mut()
                {
                    mode = r.mode().ok();
                    last_mode = Instant::now();
                }
                *lock(&sh.status) = RigStatus {
                    state: k.state(),
                    name: k.rig_name().unwrap_or_default(),
                    dial: k.dial(),
                    mode,
                    error: if k.status().is_empty() {
                        err.clone()
                    } else {
                        k.status().to_owned()
                    },
                    dropped: sh.dropped.load(Ordering::Relaxed),
                };
            }
            if let Some(k) = keeper.as_mut() {
                k.disconnect();
            }
        }))
    }

    /// Queues a command; false when the queue is full (dropped and counted).
    pub fn send(&self, c: RigCmd) -> bool {
        self.0.send(c)
    }

    pub fn status(&self) -> RigStatus {
        self.0.status()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum RotCmd {
    Connect(String),
    Disconnect,
    /// True (corrected) azimuth and elevation.
    Goto(f64, f64),
    Stop,
    Park,
    Calibrate(Calibration),
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct RotStatus {
    pub connected: bool,
    pub name: String,
    /// Mechanical position as read.
    pub mechanical: Position,
    /// With the calibration applied.
    pub corrected: Position,
    /// The mechanical target last sent.
    pub target: Option<(f64, f64)>,
    pub moving: bool,
    pub error: String,
    pub dropped: u64,
}

/// A rotator on its own thread; the position is read every second.
pub struct RotatorWorker(Worker<RotCmd, RotStatus>);

impl Default for RotatorWorker {
    fn default() -> Self {
        Self::new()
    }
}

impl RotatorWorker {
    pub fn new() -> RotatorWorker {
        RotatorWorker(Worker::spawn("rusty-air-sdr-rotator", |rx, sh| {
            let mut rot: Option<Box<dyn Rotator>> = None;
            let mut cal = Calibration::default();
            let mut st = RotStatus::default();
            let mut last_poll = Instant::now() - Duration::from_secs(10);
            while !sh.stop.load(Ordering::Relaxed) {
                let cmd = match rx.recv_timeout(Duration::from_millis(200)) {
                    Ok(c) => Some(c),
                    Err(RecvTimeoutError::Timeout) => None,
                    Err(RecvTimeoutError::Disconnected) => break,
                };
                let r: rusty_air_sdr_core::Result<()> = match (cmd, rot.as_mut()) {
                    (None, _) => Ok(()),
                    (Some(RotCmd::Connect(spec)), _) => crate::open_rotator(&spec).map(|r| {
                        st = RotStatus {
                            connected: true,
                            name: r.name(),
                            ..RotStatus::default()
                        };
                        rot = Some(r);
                        last_poll = Instant::now() - Duration::from_secs(10);
                    }),
                    (Some(RotCmd::Disconnect), _) => {
                        rot = None;
                        st = RotStatus::default();
                        Ok(())
                    }
                    (Some(RotCmd::Calibrate(c)), _) => {
                        cal = c;
                        Ok(())
                    }
                    (Some(_), None) => Err(rusty_air_sdr_core::Error::Device(
                        "the rotator is not connected".into(),
                    )),
                    (Some(RotCmd::Goto(az, el)), Some(r)) => {
                        let (maz, mel) = (
                            cal.mechanical_az(az, st.mechanical.az),
                            cal.mechanical_el(el),
                        );
                        st.target = Some((maz, mel));
                        r.goto(maz, mel)
                    }
                    (Some(RotCmd::Stop), Some(r)) => {
                        st.target = None;
                        r.stop()
                    }
                    (Some(RotCmd::Park), Some(r)) => r.park().or_else(|_| {
                        let (maz, mel) = (
                            cal.mechanical_az(cal.park_az, st.mechanical.az),
                            cal.mechanical_el(cal.park_el),
                        );
                        st.target = Some((maz, mel));
                        r.goto(maz, mel)
                    }),
                };
                if let Err(e) = r {
                    st.error = e.to_string();
                }
                if let Some(r) = rot.as_mut()
                    && last_poll.elapsed() >= Duration::from_secs(1)
                {
                    last_poll = Instant::now();
                    match r.position() {
                        Ok(p) => {
                            st.mechanical = p;
                            st.corrected = Position {
                                az: p.az.map(|a| cal.corrected_az(a)),
                                el: p.el.map(|e| cal.corrected_el(e)),
                            };
                            st.moving = st.target.is_some_and(|(taz, tel)| {
                                let daz = p.az.map_or(0.0, |a| {
                                    let d = (crate::norm_az(a - taz)).abs();
                                    d.min(360.0 - d)
                                });
                                let del = p.el.map_or(0.0, |e| (e - tel).abs());
                                daz > 2.0 || del > 2.0
                            });
                            if !st.moving {
                                st.target = None;
                            }
                            st.error.clear();
                        }
                        Err(e) => st.error = e.to_string(),
                    }
                }
                st.dropped = sh.dropped.load(Ordering::Relaxed);
                *lock(&sh.status) = st.clone();
            }
        }))
    }

    pub fn send(&self, c: RotCmd) -> bool {
        self.0.send(c)
    }

    pub fn status(&self) -> RotStatus {
        self.0.status()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::fake::line_server;

    fn wait<T>(mut f: impl FnMut() -> Option<T>) -> T {
        let t = Instant::now();
        loop {
            if let Some(v) = f() {
                return v;
            }
            assert!(t.elapsed() < Duration::from_secs(10), "timed out");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    #[test]
    fn rig_worker_over_rigctld() {
        let freq = Arc::new(Mutex::new(14_074_000.0f64));
        let f2 = Arc::clone(&freq);
        let port = line_server(move |l| {
            let mut g = f2.lock().unwrap();
            match l.split_whitespace().collect::<Vec<_>>().as_slice() {
                ["f"] => format!("{}\n", *g),
                ["F", hz] => {
                    *g = hz.parse().unwrap();
                    "RPRT 0\n".into()
                }
                ["m"] => "USB\n2400\n".into(),
                _ => "RPRT -4\n".into(),
            }
        });
        let w = RigWorker::new();
        assert!(w.send(RigCmd::Connect(format!(
            "kind=rigctld,host=127.0.0.1,port={port}"
        ))));
        let s = wait(|| Some(w.status()).filter(|s| s.state == State::Up && s.mode.is_some()));
        assert_eq!((s.dial, s.mode), (14_074_000.0, Some(Mode::Usb)));
        w.send(RigCmd::SetFreq(7_074_000.0));
        wait(|| (w.status().dial == 7_074_000.0).then_some(()));
        assert_eq!(*freq.lock().unwrap(), 7_074_000.0);
        // a rig that refuses: the error shows, the worker goes on
        w.send(RigCmd::SetMode(Mode::Fm));
        wait(|| (!w.status().error.is_empty()).then_some(()));
        w.send(RigCmd::Disconnect);
        wait(|| (w.status().state == State::Off).then_some(()));
        // nothing listens: an error, not a hang
        w.send(RigCmd::Connect("kind=rigctld,host=127.0.0.1,port=1".into()));
        wait(|| (w.status().state == State::Down).then_some(()));
    }

    #[test]
    fn rotator_worker_calibrated() {
        let pos = Arc::new(Mutex::new((0.0f64, 0.0f64)));
        let p2 = Arc::clone(&pos);
        let port = line_server(move |l| {
            let mut g = p2.lock().unwrap();
            match l.split_whitespace().collect::<Vec<_>>().as_slice() {
                ["p"] => format!("{}\n{}\n", g.0, g.1),
                ["P", a, e] => {
                    *g = (a.parse().unwrap(), e.parse().unwrap());
                    "RPRT 0\n".into()
                }
                _ => "RPRT 0\n".into(),
            }
        });
        let w = RotatorWorker::new();
        w.send(RotCmd::Calibrate(Calibration {
            az_offset: 10.0,
            ..Calibration::default()
        }));
        w.send(RotCmd::Connect(format!(
            "kind=rotctld,host=127.0.0.1,port={port}"
        )));
        wait(|| w.status().connected.then_some(()));
        w.send(RotCmd::Goto(100.0, 30.0));
        let s = wait(|| Some(w.status()).filter(|s| s.mechanical.az == Some(90.0)));
        assert_eq!(
            s.corrected,
            Position {
                az: Some(100.0),
                el: Some(30.0)
            }
        );
        assert!(!s.moving);
        w.send(RotCmd::Disconnect);
        wait(|| (!w.status().connected).then_some(()));
        w.send(RotCmd::Stop);
        wait(|| (!w.status().error.is_empty()).then_some(()));
    }
}

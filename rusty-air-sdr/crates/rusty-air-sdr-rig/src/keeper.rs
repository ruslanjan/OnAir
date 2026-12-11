// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The watched CAT link (port of `RigKeeper` in `rig_control.cpp`): reads
//! the dial every few seconds while up; when the rig stops answering the
//! link is closed and opened again after 1, 2, 4 .. 30 s. Never while
//! keyed. PTT goes off again when keying fails, and a failed release is
//! tried once more, then the link is closed (that drops RTS / DTR).
//!
//! The clock is a parameter (seconds), so the tests drive it.

use crate::{Mode, Rig};
use rusty_air_sdr_core::{Error, Result};

/// Opens the rig (a connection or a serial port).
pub type Opener = Box<dyn FnMut() -> Result<Box<dyn Rig>> + Send>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Off,
    Up,
    Down,
}

/// How the transmitter is keyed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PttBy {
    Cat,
    /// The rig keys itself from the audio: nothing is sent.
    Vox,
}

pub struct Keeper {
    open: Opener,
    rig: Option<Box<dyn Rig>>,
    pub ptt_by: PttBy,
    pub split: bool,
    state: State,
    status: String,
    dial: f64,
    last_ping: f64,
    retry_at: f64,
    backoff: f64,
    now: f64,
    keyed: bool,
    wanted: bool,
}

impl Keeper {
    pub fn new(open: Opener) -> Keeper {
        Keeper {
            open,
            rig: None,
            ptt_by: PttBy::Cat,
            split: false,
            state: State::Off,
            status: String::new(),
            dial: 0.0,
            last_ping: -1e9,
            retry_at: 0.0,
            backoff: 1.0,
            now: 0.0,
            keyed: false,
            wanted: false,
        }
    }

    pub fn state(&self) -> State {
        self.state
    }
    /// Empty when fine, else the error.
    pub fn status(&self) -> &str {
        &self.status
    }
    pub fn dial(&self) -> f64 {
        self.dial
    }
    pub fn keyed(&self) -> bool {
        self.keyed
    }
    /// The rig while the link is up.
    pub fn rig_mut(&mut self) -> Option<&mut Box<dyn Rig>> {
        if self.state == State::Up {
            self.rig.as_mut()
        } else {
            None
        }
    }
    pub fn rig_name(&self) -> Option<String> {
        self.rig.as_ref().map(|r| r.name())
    }

    fn fail(&mut self, e: &str, now: f64) {
        self.rig = None;
        self.state = State::Down;
        self.status = if e.is_empty() {
            "the rig stopped answering".into()
        } else {
            e.to_owned()
        };
        self.retry_at = now + self.backoff;
    }

    /// Opens now; a port that opens is not yet a rig: it must answer a read.
    pub fn connect(&mut self) -> Result<()> {
        self.wanted = true;
        self.rig = None;
        let r = (self.open)().and_then(|mut r| r.freq().map(|f| (r, f)));
        match r {
            Ok((r, f)) => {
                self.rig = Some(r);
                self.dial = f;
                self.state = State::Up;
                self.status.clear();
                self.backoff = 1.0;
                self.last_ping = self.now;
                Ok(())
            }
            Err(e) => {
                let now = self.now;
                self.fail(&e.to_string(), now);
                Err(Error::Device(self.status.clone()))
            }
        }
    }

    pub fn disconnect(&mut self) {
        self.wanted = false;
        if self.keyed
            && self.ptt_by == PttBy::Cat
            && let Some(r) = self.rig.as_mut()
        {
            let _ = r.set_ptt(false);
        }
        self.keyed = false;
        self.rig = None;
        self.state = State::Off;
        self.status.clear();
    }

    /// Call often (every 200 ms, say) with the time in seconds.
    pub fn tick(&mut self, now: f64, ping: f64) {
        self.now = now;
        if !self.wanted || self.keyed {
            return;
        }
        if self.state == State::Up && now - self.last_ping >= ping {
            self.last_ping = now;
            match self.rig.as_mut().map(|r| r.freq()) {
                Some(Ok(f)) => self.dial = f,
                Some(Err(e)) => self.fail(&e.to_string(), now),
                None => self.fail("", now),
            }
        } else if self.state == State::Down && now >= self.retry_at {
            match (self.open)() {
                Ok(r) => {
                    self.rig = Some(r);
                    self.state = State::Up;
                    self.status.clear();
                    self.backoff = 1.0;
                    self.last_ping = -1e9;
                }
                Err(e) => {
                    self.backoff = (self.backoff * 2.0).min(30.0);
                    self.fail(&e.to_string(), now);
                }
            }
        }
    }

    fn up(&mut self) -> Result<&mut Box<dyn Rig>> {
        if self.state != State::Up {
            let s = if self.status.is_empty() {
                String::new()
            } else {
                format!(": {}", self.status)
            };
            return Err(Error::Device(format!("the rig is not connected{s}")));
        }
        self.rig
            .as_mut()
            .ok_or_else(|| Error::Device("the rig is not connected".into()))
    }

    /// Sets the dial (or the TX VFO in split) and the mode, then reads it
    /// back: an error when the rig is not within `tol` Hz.
    pub fn tune_for_tx(&mut self, hz: f64, mode: Option<Mode>, tol: f64) -> Result<()> {
        let split = self.split;
        let r = self.up()?;
        let back = if split {
            r.set_split(true, hz).and_then(|_| r.split_freq())
        } else {
            r.set_freq(hz).and_then(|_| r.freq())
        };
        let back = match back {
            Ok(b) => b,
            Err(e) => {
                let now = self.now;
                self.fail(&e.to_string(), now);
                return Err(Error::Device(self.status.clone()));
            }
        };
        if !split {
            self.dial = back;
        }
        if (back - hz).abs() > tol {
            return Err(Error::Device(format!(
                "the rig is at {back:.0} Hz, not at {hz:.0} Hz: not sent (check the rig's VFO and band)"
            )));
        }
        if let Some(m) = mode {
            let r = self.up()?;
            // a rig without a data mode: plain USB carries the same audio
            if r.set_mode(m).is_err() && (m == Mode::Usb || r.set_mode(Mode::Usb).is_err()) {
                return Err(Error::Device(format!("the rig did not take the mode {m}")));
            }
        }
        Ok(())
    }

    pub fn ptt(&mut self, on: bool) -> Result<()> {
        if self.ptt_by == PttBy::Vox {
            self.keyed = on;
            return Ok(());
        }
        if on {
            let r = self.up()?;
            if let Err(e) = r.set_ptt(true) {
                let _ = r.set_ptt(false);
                return Err(Error::Device(format!(
                    "the rig refused to key the transmitter ({e})"
                )));
            }
            self.keyed = true;
            return Ok(());
        }
        self.keyed = false;
        if let Some(r) = self.rig.as_mut()
            && (r.set_ptt(false).is_ok() || r.set_ptt(false).is_ok())
        {
            return Ok(());
        }
        self.rig = None;
        self.state = State::Down;
        self.status = "PTT release failed: switch the rig to receive by hand".into();
        self.retry_at = self.now + self.backoff;
        Err(Error::Device(self.status.clone()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::{Arc, Mutex};

    struct FakeRig {
        alive: Arc<AtomicBool>,
        freq: Arc<Mutex<f64>>,
        ptt: Arc<Mutex<bool>>,
        clamp: f64,
    }

    impl Rig for FakeRig {
        fn name(&self) -> String {
            "fake".into()
        }
        fn freq(&mut self) -> Result<f64> {
            if !self.alive.load(Ordering::SeqCst) {
                return Err(Error::Device("timeout".into()));
            }
            Ok(*self.freq.lock().unwrap())
        }
        fn set_freq(&mut self, hz: f64) -> Result<()> {
            *self.freq.lock().unwrap() = hz.min(self.clamp);
            Ok(())
        }
        fn mode(&mut self) -> Result<Mode> {
            Ok(Mode::Usb)
        }
        fn set_mode(&mut self, m: Mode) -> Result<()> {
            if m == Mode::PktUsb {
                Err(Error::Unsupported("no data mode".into()))
            } else {
                Ok(())
            }
        }
        fn ptt(&mut self) -> Result<bool> {
            Ok(*self.ptt.lock().unwrap())
        }
        fn set_ptt(&mut self, on: bool) -> Result<()> {
            *self.ptt.lock().unwrap() = on;
            Ok(())
        }
    }

    #[test]
    fn watch_reconnect_and_key() {
        let alive = Arc::new(AtomicBool::new(true));
        let opens = Arc::new(AtomicUsize::new(0));
        let freq = Arc::new(Mutex::new(7_074_000.0));
        let ptt = Arc::new(Mutex::new(false));
        let (a, o, f, p) = (alive.clone(), opens.clone(), freq.clone(), ptt.clone());
        let mut k = Keeper::new(Box::new(move || {
            o.fetch_add(1, Ordering::SeqCst);
            if !a.load(Ordering::SeqCst) {
                return Err(Error::Device("port gone".into()));
            }
            Ok(Box::new(FakeRig {
                alive: a.clone(),
                freq: f.clone(),
                ptt: p.clone(),
                clamp: 30e6,
            }) as Box<dyn Rig>)
        }));
        k.connect().unwrap();
        assert_eq!((k.state(), k.dial()), (State::Up, 7_074_000.0));
        *freq.lock().unwrap() = 7_076_000.0;
        k.tick(1.0, 2.0);
        assert_eq!(k.dial(), 7_074_000.0); // not yet time
        k.tick(2.5, 2.0);
        assert_eq!(k.dial(), 7_076_000.0);
        // the rig stops answering: down, retries after 1 s, then 2 s, ...
        alive.store(false, Ordering::SeqCst);
        k.tick(5.0, 2.0);
        assert_eq!(k.state(), State::Down);
        let n = opens.load(Ordering::SeqCst);
        k.tick(5.5, 2.0);
        assert_eq!(opens.load(Ordering::SeqCst), n);
        k.tick(6.0, 2.0);
        assert_eq!(opens.load(Ordering::SeqCst), n + 1);
        k.tick(7.5, 2.0);
        assert_eq!(opens.load(Ordering::SeqCst), n + 1); // backoff 2 s now
        alive.store(true, Ordering::SeqCst);
        k.tick(8.0, 2.0);
        assert_eq!(k.state(), State::Up);
        // tune for TX: the data mode falls back to USB; a rig that stops short is an error
        k.tune_for_tx(14_074_000.0, Some(Mode::PktUsb), 20.0)
            .unwrap();
        assert!(k.tune_for_tx(50_313_000.0, None, 20.0).is_err());
        k.ptt(true).unwrap();
        assert!(*ptt.lock().unwrap() && k.keyed());
        // no watching while keyed
        alive.store(false, Ordering::SeqCst);
        k.tick(100.0, 2.0);
        assert_eq!(k.state(), State::Up);
        alive.store(true, Ordering::SeqCst);
        k.ptt(false).unwrap();
        assert!(!*ptt.lock().unwrap());
        k.disconnect();
        assert_eq!(k.state(), State::Off);
        assert!(k.ptt(true).is_err());
        // VOX: nothing is sent
        k.ptt_by = PttBy::Vox;
        k.ptt(true).unwrap();
        assert!(k.keyed());
    }
}

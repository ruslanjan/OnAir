// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The IQ tap, its bounded queue, and the worker thread that runs the
//! [`Bank`].
//!
//! The tap runs on the engine thread: it copies each source block into a
//! buffer (reused from a pool) and puts it in a bounded queue. When the
//! queue is full (more blocks or more samples than the limit) the block is
//! dropped and counted; the engine never waits. While the bank has no
//! channel, the tap copies nothing.

use crate::auto::{Auto, AutoConfig, AutoEntry};
use crate::bank::{Bank, BankView, ChannelId, ChannelSpec, DecodeOut};
use crossbeam_channel::{Receiver as ChanRx, Sender as ChanTx, bounded};
use rusty_air_sdr_core::{Complex32, Hz, ModeId, Param, Station};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Settings of the worker.
#[derive(Debug, Clone, Copy)]
pub struct WideConfig {
    /// Most blocks waiting for the worker.
    pub queue_blocks: usize,
    /// Most samples waiting for the worker (all blocks together).
    pub queue_samples: usize,
}

impl Default for WideConfig {
    fn default() -> Self {
        WideConfig {
            queue_blocks: 64,
            queue_samples: 1 << 21,
        }
    }
}

/// One copied source block.
#[derive(Debug)]
pub struct IqBlock {
    pub samples: Vec<Complex32>,
    pub center: Hz,
    pub rate: f64,
    /// `Tuning::dc_shift` of the block.
    pub dc_shift: Hz,
}

/// What the tap sends to the worker.
#[derive(Debug)]
pub enum Msg {
    Block(IqBlock),
    /// The engine started a source: forget the old signal.
    Started,
    /// The input ended (a file): flush the receivers.
    End,
}

/// The counts of the queue (shared by the tap, the worker and the handle).
#[derive(Debug, Default)]
pub struct Counters {
    pub blocks: AtomicU64,
    pub dropped_blocks: AtomicU64,
    pub dropped_samples: AtomicU64,
    pub queued_samples: AtomicUsize,
    /// Channels in the bank (the tap copies nothing while it is 0 and the
    /// automatic search is off).
    pub channels: AtomicUsize,
    /// The automatic search is on.
    pub auto: AtomicBool,
}

/// The engine tap of the wideband receivers. Make it with [`crate::Wide::tap`].
pub struct WideTap {
    tx: ChanTx<Msg>,
    pool: ChanRx<Vec<Complex32>>,
    counters: Arc<Counters>,
    max_samples: usize,
}

impl WideTap {
    /// A tap on its own queue (for tests): the tap and the receiving end.
    pub fn with_queue(cfg: WideConfig) -> (WideTap, ChanRx<Msg>, Arc<Counters>) {
        let (tx, rx) = bounded(cfg.queue_blocks.max(1));
        let (_ptx, prx) = bounded(1);
        let counters = Arc::new(Counters::default());
        counters.channels.store(1, Ordering::Relaxed);
        (
            WideTap {
                tx,
                pool: prx,
                counters: counters.clone(),
                max_samples: cfg.queue_samples,
            },
            rx,
            counters,
        )
    }

    fn push(&self, m: Msg) -> bool {
        self.tx.try_send(m).is_ok()
    }
}

impl Tap for WideTap {
    fn name(&self) -> &str {
        "wide"
    }

    fn wants(&self) -> TapMask {
        TapMask::IQ | TapMask::STATE
    }

    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Iq { samples, tuning } => {
                let c = &self.counters;
                if (c.channels.load(Ordering::Relaxed) == 0 && !c.auto.load(Ordering::Relaxed))
                    || samples.is_empty()
                {
                    return;
                }
                c.blocks.fetch_add(1, Ordering::Relaxed);
                let n = samples.len();
                if c.queued_samples.load(Ordering::Relaxed) + n > self.max_samples {
                    c.dropped_blocks.fetch_add(1, Ordering::Relaxed);
                    c.dropped_samples.fetch_add(n as u64, Ordering::Relaxed);
                    return;
                }
                let mut buf = self.pool.try_recv().unwrap_or_default();
                buf.clear();
                buf.extend_from_slice(samples);
                c.queued_samples.fetch_add(n, Ordering::Relaxed);
                let b = IqBlock {
                    samples: buf,
                    center: tuning.center,
                    rate: tuning.source_rate,
                    dc_shift: tuning.dc_shift,
                };
                if !self.push(Msg::Block(b)) {
                    c.queued_samples.fetch_sub(n, Ordering::Relaxed);
                    c.dropped_blocks.fetch_add(1, Ordering::Relaxed);
                    c.dropped_samples.fetch_add(n as u64, Ordering::Relaxed);
                }
            }
            TapEvent::Started => {
                let _ = self.push(Msg::Started);
            }
            TapEvent::EndOfInput => {
                let _ = self.push(Msg::End);
            }
            _ => {}
        }
    }
}

/// Requests from the handle to the worker.
pub(crate) enum Control {
    Add(ChannelId, ChannelSpec),
    Remove(ChannelId),
    Update(ChannelId, ChannelSpec),
    Clear,
    Output(Option<Box<dyn DecodeOut>>),
    Station(Station),
    Params(ChannelId, ChanTx<Vec<Param>>),
    Auto(Option<AutoConfig>),
    AutoEnable(u32, bool),
    AutoMode(u32, Option<ModeId>),
    Shutdown,
}

/// What the panel reads: the bank's view and the queue's counts.
#[derive(Debug, Clone, Default)]
pub struct WideStatus {
    pub bank: BankView,
    pub blocks: u64,
    pub dropped_blocks: u64,
    pub dropped_samples: u64,
    /// True while the worker thread runs.
    pub alive: bool,
    /// The automatic search is on.
    pub auto_on: bool,
    /// The carriers of the automatic search, strongest first.
    pub auto: Vec<AutoEntry>,
    /// Noise floor of the span (automatic search), dB full scale.
    pub noise_db: f64,
}

/// Most requests waiting for the worker.
pub const CONTROL_QUEUE: usize = 256;

/// The wideband receivers: a worker thread with a [`Bank`], fed by
/// [`WideTap`]s. Dropping the handle stops the thread.
pub struct Wide {
    ctl: ChanTx<Control>,
    data_tx: ChanTx<Msg>,
    pool_rx: ChanRx<Vec<Complex32>>,
    counters: Arc<Counters>,
    cfg: WideConfig,
    status: Arc<Mutex<Arc<WideStatus>>>,
    next_id: AtomicU64,
    thread: Option<JoinHandle<()>>,
}

impl Wide {
    /// Start the worker thread.
    pub fn spawn(cfg: WideConfig) -> Wide {
        let (ctl, ctl_rx) = bounded(CONTROL_QUEUE);
        let (data_tx, data_rx) = bounded(cfg.queue_blocks.max(1));
        let (pool_tx, pool_rx) = bounded(cfg.queue_blocks.max(1) + 4);
        let counters = Arc::new(Counters::default());
        let status = Arc::new(Mutex::new(Arc::new(WideStatus::default())));
        let w = Worker {
            bank: Bank::new(),
            auto: None,
            ctl: ctl_rx,
            data: data_rx,
            pool: pool_tx,
            counters: counters.clone(),
            status: status.clone(),
            dirty: true,
        };
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-wide".into())
            .spawn(move || w.run())
            .map_err(|e| log::error!("wide: cannot start the worker thread: {e}"))
            .ok();
        Wide {
            ctl,
            data_tx,
            pool_rx,
            counters,
            cfg,
            status,
            next_id: AtomicU64::new(1),
            thread,
        }
    }

    /// A new tap for an engine (one per engine; all feed this worker).
    pub fn tap(&self) -> WideTap {
        WideTap {
            tx: self.data_tx.clone(),
            pool: self.pool_rx.clone(),
            counters: self.counters.clone(),
            max_samples: self.cfg.queue_samples,
        }
    }

    fn send(&self, c: Control) -> bool {
        self.ctl.try_send(c).is_ok()
    }

    /// Add a channel. Its id, or an error (an unknown mode, a full queue).
    /// The worker may still refuse it (too many channels): see the notes.
    pub fn add(&self, spec: ChannelSpec) -> Result<ChannelId, String> {
        if rusty_air_sdr_modes::registry::get(spec.mode).is_none() {
            return Err(format!("unknown mode \"{}\"", spec.mode));
        }
        let id = ChannelId(self.next_id.fetch_add(1, Ordering::Relaxed) as u32);
        if self.send(Control::Add(id, spec)) {
            self.counters.channels.fetch_add(1, Ordering::Relaxed);
            Ok(id)
        } else {
            Err("the wide worker is busy".into())
        }
    }

    pub fn remove(&self, id: ChannelId) -> bool {
        self.send(Control::Remove(id))
    }

    pub fn update(&self, id: ChannelId, spec: ChannelSpec) -> bool {
        self.send(Control::Update(id, spec))
    }

    pub fn clear(&self) -> bool {
        self.send(Control::Clear)
    }

    /// Where the decodes go (the engine's `DecodeInjector`).
    pub fn set_output(&self, out: Option<Box<dyn DecodeOut>>) -> bool {
        self.send(Control::Output(out))
    }

    pub fn set_station(&self, st: Station) -> bool {
        self.send(Control::Station(st))
    }

    /// Switch the automatic search on (with these settings) or off. Off
    /// removes the automatic channels.
    pub fn set_auto(&self, cfg: Option<AutoConfig>) -> bool {
        self.counters.auto.store(cfg.is_some(), Ordering::Relaxed);
        self.send(Control::Auto(cfg))
    }

    /// Switch an entry of the automatic search off or on.
    pub fn auto_enable(&self, carrier: u32, on: bool) -> bool {
        self.send(Control::AutoEnable(carrier, on))
    }

    /// Give an entry of the automatic search a mode (None: identify again).
    pub fn auto_mode(&self, carrier: u32, mode: Option<ModeId>) -> bool {
        self.send(Control::AutoMode(carrier, mode))
    }

    /// The settings of a channel's receiver. Waits at most `timeout`.
    pub fn params(&self, id: ChannelId, timeout: Duration) -> Vec<Param> {
        let (tx, rx) = bounded(1);
        if !self.send(Control::Params(id, tx)) {
            return Vec::new();
        }
        rx.recv_timeout(timeout).unwrap_or_default()
    }

    /// The latest status (cheap).
    pub fn status(&self) -> Arc<WideStatus> {
        self.status
            .lock()
            .map(|s| s.clone())
            .unwrap_or_else(|e| e.into_inner().clone())
    }

    /// Wait until the worker has taken every queued block and request
    /// (tests, the end of a file). False on timeout.
    pub fn wait_idle(&self, timeout: Duration) -> bool {
        let end = Instant::now() + timeout;
        while Instant::now() < end {
            if self.data_tx.is_empty()
                && self.ctl.is_empty()
                && self.counters.queued_samples.load(Ordering::Acquire) == 0
            {
                // the last block may still be in work: one more status round
                std::thread::sleep(Duration::from_millis(20));
                if self.data_tx.is_empty() && self.ctl.is_empty() {
                    return true;
                }
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        false
    }
}

impl Drop for Wide {
    fn drop(&mut self) {
        let _ = self.ctl.try_send(Control::Shutdown);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

struct Worker {
    bank: Bank,
    auto: Option<Auto>,
    ctl: ChanRx<Control>,
    data: ChanRx<Msg>,
    pool: ChanTx<Vec<Complex32>>,
    counters: Arc<Counters>,
    status: Arc<Mutex<Arc<WideStatus>>>,
    dirty: bool,
}

/// How often the worker publishes its status.
const PUBLISH: Duration = Duration::from_millis(100);

impl Worker {
    fn run(mut self) {
        let stop = AtomicBool::new(false);
        let mut last = Instant::now();
        while !stop.load(Ordering::Relaxed) {
            crossbeam_channel::select! {
                recv(self.ctl) -> c => match c {
                    Ok(c) => { if !self.control(c) { stop.store(true, Ordering::Relaxed); } }
                    Err(_) => stop.store(true, Ordering::Relaxed),
                },
                recv(self.data) -> m => if let Ok(m) = m { self.data(m) },
                default(Duration::from_millis(50)) => {},
            }
            if self.dirty || last.elapsed() >= PUBLISH {
                self.publish(true);
                last = Instant::now();
                self.dirty = false;
            }
        }
        self.publish(false);
    }

    fn control(&mut self, c: Control) -> bool {
        self.dirty = true;
        match c {
            Control::Add(id, spec) => {
                let label = spec.label();
                if let Err(e) = self.bank.add(id, spec) {
                    self.bank_note(format!("channel \"{label}\" not added: {e}"));
                }
            }
            Control::Remove(id) => {
                self.bank.remove(id);
            }
            Control::Update(id, spec) => {
                if let Err(e) = self.bank.update(id, spec) {
                    self.bank_note(e);
                }
            }
            Control::Clear => self.bank.clear(),
            Control::Output(o) => self.bank.set_output(o),
            Control::Station(s) => self.bank.set_station(&s),
            Control::Params(id, tx) => {
                let _ = tx.try_send(self.bank.params(id));
            }
            Control::Auto(cfg) => match (cfg, self.auto.as_mut()) {
                (Some(cfg), Some(a)) => a.set_config(cfg, &mut self.bank),
                (Some(cfg), None) => self.auto = Some(Auto::new(cfg)),
                (None, Some(a)) => {
                    a.clear(&mut self.bank);
                    self.auto = None;
                }
                (None, None) => {}
            },
            Control::AutoEnable(id, on) => {
                if let Some(a) = self.auto.as_mut() {
                    a.set_enabled(id, on, &mut self.bank);
                }
            }
            Control::AutoMode(id, m) => {
                if let Some(a) = self.auto.as_mut() {
                    a.set_mode(id, m, &mut self.bank);
                }
            }
            Control::Shutdown => return false,
        }
        self.counters
            .channels
            .store(self.bank.len(), Ordering::Relaxed);
        true
    }

    fn bank_note(&mut self, s: String) {
        self.bank.note(s);
    }

    fn data(&mut self, m: Msg) {
        match m {
            Msg::Block(b) => {
                self.counters
                    .queued_samples
                    .fetch_sub(b.samples.len(), Ordering::AcqRel);
                self.bank.set_dc_shift(b.dc_shift);
                if let Some(a) = self.auto.as_mut() {
                    a.process(&b.samples, b.center, b.rate, &mut self.bank);
                }
                self.bank.process(&b.samples, b.center, b.rate);
                let _ = self.pool.try_send(b.samples);
            }
            Msg::Started => {
                if let Some(a) = self.auto.as_mut() {
                    a.clear(&mut self.bank);
                }
                self.bank.reset();
            }
            Msg::End => {
                self.bank.flush();
                self.dirty = true;
            }
        }
        self.counters
            .channels
            .store(self.bank.len(), Ordering::Relaxed);
    }

    fn publish(&mut self, alive: bool) {
        let c = &self.counters;
        let bank = self.bank.view();
        let st = WideStatus {
            bank,
            blocks: c.blocks.load(Ordering::Relaxed),
            dropped_blocks: c.dropped_blocks.load(Ordering::Relaxed),
            dropped_samples: c.dropped_samples.load(Ordering::Relaxed),
            alive,
            auto_on: self.auto.is_some(),
            auto: self.auto.as_ref().map(|a| a.entries()).unwrap_or_default(),
            noise_db: self.auto.as_ref().map(|a| a.noise_db()).unwrap_or(-200.0),
        };
        if let Ok(mut s) = self.status.lock() {
            *s = Arc::new(st);
        }
    }
}

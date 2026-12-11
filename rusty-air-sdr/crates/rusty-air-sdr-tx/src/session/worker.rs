// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Stop every running session now (the emergency stop). Works without a handle.
pub fn stop_all() {
    STOP_EPOCH.fetch_add(1, Ordering::SeqCst);
}

impl Default for SessionConfig {
    fn default() -> Self {
        SessionConfig {
            target: Target::DummyLoad,
            label: String::new(),
            offset_hz: 0.0,
            time_limit_s: None,
            ramp_ms: 2.0,
            trim_db: 0.0,
            id: None,
            audit: None,
            callsign: String::new(),
        }
    }
}

impl Shared {
    fn note(&self, s: String) {
        let mut l = self.log.lock().unwrap_or_else(|e| e.into_inner());
        if l.len() >= 200 {
            l.remove(0);
        }
        l.push(s);
    }
}

impl StopHandle {
    pub fn stop(&self) {
        self.0.stop.store(true, Ordering::SeqCst);
    }
}

impl TxSession {
    /// Start sending `payload` into `sink`. This does not run the safety check: use [`start_checked`].
    pub fn start(sink: Box<dyn Sink>, payload: Box<dyn Payload>, cfg: SessionConfig) -> TxSession {
        let rate = sink.sample_rate();
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            stats: Mutex::new(Stats {
                rate_hz: rate,
                running: true,
                ..Stats::default()
            }),
            log: Mutex::new(Vec::new()),
            tap: Mutex::new(Vec::new()),
        });
        let sh = shared.clone();
        let epoch = STOP_EPOCH.load(Ordering::SeqCst);
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-tx".into())
            .spawn(move || run(sink, payload, cfg, sh, epoch))
            .ok();
        if thread.is_none() {
            let mut s = shared.stats.lock().unwrap_or_else(|e| e.into_inner());
            s.running = false;
            s.error = Some("the transmit thread could not start".into());
        }
        TxSession {
            shared,
            thread,
            rate,
        }
    }

    /// Stop now and wait for the thread: no sample is written after this returns. Safe to call twice.
    pub fn stop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    /// Wait until the session ends by itself (payload end or time limit) or `timeout` passes.
    /// True when it ended.
    pub fn wait(&mut self, timeout: Duration) -> bool {
        let until = Instant::now() + timeout;
        while Instant::now() < until {
            if !self.running() {
                if let Some(t) = self.thread.take() {
                    let _ = t.join();
                }
                return true;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        false
    }

    pub fn stop_handle(&self) -> StopHandle {
        StopHandle(self.shared.clone())
    }

    pub fn running(&self) -> bool {
        self.stats().running
    }

    pub fn stats(&self) -> Stats {
        self.shared
            .stats
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// What happened, oldest first.
    pub fn log(&self) -> Vec<String> {
        self.shared
            .log
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// The last 0.5 s of samples written to the sink, and their rate.
    pub fn tap(&self) -> (Vec<Complex32>, f64) {
        (
            self.shared
                .tap
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .clone(),
            self.rate,
        )
    }
}

impl Drop for TxSession {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Run the safety check, then start. The plan's target must match the config's. A refusal is written to the
/// audit log and nothing is sent; a radio sink is closed unused.
pub fn start_checked(
    safety_cfg: &SafetyConfig,
    plan: &TxPlan,
    sink: Box<dyn Sink>,
    payload: Box<dyn Payload>,
    mut cfg: SessionConfig,
) -> Result<TxSession, Refusal> {
    let audit = cfg.audit.clone();
    let now = unix_now();
    let bursts = audit.as_ref().map(|a| a.radio_bursts()).unwrap_or_default();
    let plan = TxPlan {
        target: cfg.target,
        ..plan.clone()
    };
    match safety::check(safety_cfg, &plan, &bursts, now) {
        Err(r) => {
            if let Some(a) = &audit {
                a.add(AuditEntry {
                    utc: now,
                    path: path_name(cfg.target).into(),
                    mode: plan.label.clone(),
                    result: "refused".into(),
                    reason: r.to_string(),
                    center_hz: (plan.lo_hz + plan.hi_hz) / 2.0,
                    seconds: 0.0,
                    call: safety_cfg.callsign.clone(),
                });
            }
            Err(r)
        }
        Ok(c) => {
            cfg.time_limit_s = match (cfg.time_limit_s, c.time_limit_s) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
            if let Some(d) = plan.duration_s {
                cfg.time_limit_s = Some(cfg.time_limit_s.map_or(d, |t| t.min(d)));
            }
            if c.must_identify {
                cfg.id = Some(IdConfig {
                    callsign: safety_cfg.callsign.clone(),
                    wpm: safety_cfg.id_wpm,
                    interval_s: safety_cfg.id_interval_s.clamp(10.0, 600.0),
                    tone_hz: cfg.id.as_ref().map_or(0.0, |i| i.tone_hz),
                });
            }
            cfg.callsign = safety_cfg.callsign.clone();
            Ok(TxSession::start(sink, payload, cfg))
        }
    }
}

fn path_name(t: Target) -> &'static str {
    match t {
        Target::DummyLoad => "dummy",
        Target::IqFile => "file",
        Target::Network => "network",
        Target::SoundCard => "sound card",
        Target::Radio => "radio",
    }
}

fn unix_now() -> f64 {
    SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn run(
    mut sink: Box<dyn Sink>,
    payload: Box<dyn Payload>,
    cfg: SessionConfig,
    sh: Arc<Shared>,
    epoch: u64,
) {
    let rate = sink.sample_rate();
    let started = unix_now();
    let stopped = || sh.stop.load(Ordering::SeqCst) || STOP_EPOCH.load(Ordering::SeqCst) != epoch;
    sh.note(format!(
        "start: {} into {}",
        payload.describe(),
        sink.describe()
    ));
    let mut main: Box<dyn Payload> =
        if (payload.sample_rate() - rate).abs() > 1e-6 || cfg.offset_hz != 0.0 {
            Box::new(Placed::new(payload, rate, cfg.offset_hz))
        } else {
            payload
        };
    let mut id = cfg
        .id
        .as_ref()
        .filter(|i| !i.callsign.trim().is_empty())
        .map(|i| {
            let cw = CwId::new(&i.callsign, i.wpm, rate, cfg.offset_hz + i.tone_hz, 0.7);
            (cw, ((i.interval_s.max(1.0)) * rate) as u64)
        });
    let id_len = id.as_ref().map_or(0, |(c, _)| c.len() as u64);
    // the total, with room for the last identification
    let limit = cfg
        .time_limit_s
        .filter(|t| t.is_finite() && *t > 0.0)
        .map(|t| (t * rate) as u64);
    let main_limit = limit.map(|l| l.saturating_sub(id_len));
    if let Some(t) = cfg.time_limit_s {
        sh.note(format!("time limit: the transmission ends after {t:.0} s"));
    }
    let block = ((rate * BLOCK_S) as usize).clamp(64, 1 << 16);
    let ramp = ((cfg.ramp_ms.max(0.0) * 1e-3 * rate) as u64).min(rate as u64);
    let trim = 10f32.powf(
        (if cfg.trim_db.is_finite() {
            cfg.trim_db
        } else {
            0.0
        })
        .min(6.0) as f32
            / 20.0,
    );
    let tap_len = (rate * 0.5).clamp(1024.0, 4e6) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut sent: u64 = 0;
    let mut since_id: u64 = 0;
    let mut limited: u64 = 0;
    let mut phase = Phase::Main;
    let mut error = None;
    let mut ended_by_limit = false;
    let mut ids = 0u32;
    'outer: loop {
        if stopped() {
            break;
        }
        // what comes next
        let (n, last) = match phase {
            Phase::Main => {
                let mut want = block;
                if let Some(ml) = main_limit {
                    want = want.min(ml.saturating_sub(sent) as usize);
                }
                if let Some((_, every)) = &id {
                    want = want.min(every.saturating_sub(since_id).max(1) as usize);
                }
                let n = if want == 0 {
                    0
                } else {
                    main.fill(&mut buf[..want])
                };
                since_id += n as u64;
                let payload_end = n < want;
                let limit_end = main_limit.is_some_and(|ml| sent + n as u64 >= ml);
                ended_by_limit |= limit_end && !payload_end;
                let end = payload_end || limit_end;
                match &mut id {
                    // no second identification right after one
                    Some((cw, every)) if (end && since_id > 0) || since_id >= *every => {
                        cw.rewind();
                        phase = Phase::Id { then_end: end };
                        sh.stats
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .sending_id = true;
                        (n, false)
                    }
                    _ => (n, end),
                }
            }
            Phase::Id { then_end } => {
                let (cw, _) = id.as_mut().expect("the ID phase has an ID");
                let n = cw.fill(&mut buf);
                let done = n < block;
                if done {
                    ids += 1;
                    since_id = 0;
                    phase = Phase::Main;
                    sh.note(format!("identified: {}", cw.describe()));
                    let mut s = sh.stats.lock().unwrap_or_else(|e| e.into_inner());
                    s.sending_id = false;
                    s.ids_sent = ids;
                }
                (n, done && then_end)
            }
        };
        let x = &mut buf[..n];
        // output stage: key-up fade, trim, key-down fade at a known end, soft limiter
        for (i, v) in x.iter_mut().enumerate() {
            let k = sent + i as u64;
            let mut g = trim;
            if k < ramp {
                g *= 0.5 - 0.5 * (std::f64::consts::PI * k as f64 / ramp as f64).cos() as f32;
            }
            if last && ramp > 0 {
                let left = (n - i) as u64;
                if left <= ramp {
                    g *= 0.5
                        - 0.5
                            * (std::f64::consts::PI * (left as f64 - 0.5) / ramp as f64).cos()
                                as f32;
                }
            }
            *v *= g;
        }
        let (_, lim) = soft_limit(x);
        limited += lim as u64;
        let (pk, rms) = level(x);
        let mut done = 0;
        while done < n {
            if stopped() {
                break 'outer;
            }
            match sink.write(&x[done..]) {
                Ok(0) => std::thread::sleep(Duration::from_millis(1)),
                Ok(k) => done += k.min(n - done),
                Err(e) => {
                    error = Some(e.to_string());
                    break 'outer;
                }
            }
        }
        sent += n as u64;
        {
            let mut t = sh.tap.lock().unwrap_or_else(|e| e.into_inner());
            t.extend_from_slice(x);
            if t.len() > tap_len {
                let cut = t.len() - tap_len;
                t.drain(..cut);
            }
        }
        {
            let mut s = sh.stats.lock().unwrap_or_else(|e| e.into_inner());
            s.samples = sent;
            s.seconds = sent as f64 / rate;
            s.peak = pk;
            s.rms = rms;
            s.limited_pct = if sent > 0 {
                100.0 * limited as f64 / sent as f64
            } else {
                0.0
            };
        }
        if last {
            break;
        }
        if n == 0 && matches!(phase, Phase::Main) && id.is_none() {
            break;
        }
    }
    let was_stopped = stopped();
    if let Err(e) = sink.finish() {
        error.get_or_insert(e.to_string());
    }
    let seconds = sent as f64 / rate;
    let result = if error.is_some() {
        "failed"
    } else if was_stopped {
        "stopped"
    } else {
        "sent"
    };
    sh.note(format!(
        "{result}: {seconds:.1} s{}{}",
        if ended_by_limit { " (time limit)" } else { "" },
        error.as_ref().map(|e| format!(": {e}")).unwrap_or_default()
    ));
    if let Some(a) = &cfg.audit {
        a.add(AuditEntry {
            utc: started,
            path: path_name(cfg.target).into(),
            mode: cfg.label.clone(),
            result: result.into(),
            reason: error.clone().unwrap_or_default(),
            center_hz: sink.center_frequency() + cfg.offset_hz,
            seconds,
            call: cfg.callsign.clone(),
        });
    }
    let mut s = sh.stats.lock().unwrap_or_else(|e| e.into_inner());
    s.running = false;
    s.sending_id = false;
    s.finished = !was_stopped && error.is_none();
    s.stopped = was_stopped;
    s.timed_out = ended_by_limit;
    s.error = error;
}

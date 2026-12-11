// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl WsjtRx {
    /// The receiver of `id` (ft8 ft4 ft2 wspr jt65 jt9 q65 fst4 msk144 jt4): system clock, worker thread.
    pub fn new(id: ModeId) -> WsjtRx {
        let mode = match id.as_str() {
            "ft4" => Mode::Ft4,
            "ft2" => Mode::Ft2,
            "wspr" => Mode::Wspr,
            "jt65" => Mode::Jt65,
            "jt9" => Mode::Jt9,
            "q65" => Mode::Q65,
            "fst4" => Mode::Fst4,
            "msk144" => Mode::Msk144,
            "jt4" => Mode::Jt4,
            _ => Mode::Ft8,
        };
        let period = spec_cfg(mode, 0, 0.0).period;
        let demod = SsbDemod::new(AUDIO_RATE as f32, Sideband::Upper, AUDIO_LO, AUDIO_HI);
        // the demodulator's low-pass (same design as SsbDemod::new) delays the audio by half its length
        let fs = AUDIO_RATE as f32;
        let half = (AUDIO_HI - AUDIO_LO) / 2.0;
        let taps = rusty_air_sdr_dsp::fir::lowpass_taps(half / fs, (250.0 / fs).max(0.002)).len();
        WsjtRx {
            id,
            cfg: Cfg {
                mode,
                sub: 0,
                period,
                mirrored: mode.is_ftx() && mode != Mode::Wspr,
            },
            clock: SlotClock::System,
            threaded: true,
            demod,
            delay: (taps.saturating_sub(1)) as f64 / 2.0,
            tmp: Vec::new(),
            audio: Vec::new(),
            buf: Vec::new(),
            base: 0,
            n_audio: 0,
            first: true,
            follow: true,
            anchor_utc: 0.0,
            err_ema: 0.0,
            next_slot: f64::NAN,
            engine: None,
            stations: Vec::new(),
            seq: 0,
            tuned: None,
            decodes: 0,
            dropped: 0,
            last_snr: None,
            last_decode_utc: f64::NEG_INFINITY,
            level_db: -120.0,
        }
    }

    /// Uses this slot clock (from the next sample on: the receiver is reset).
    pub fn with_clock(mut self, clock: SlotClock) -> WsjtRx {
        self.clock = clock;
        self.reset();
        self
    }

    /// Decodes in `process` itself instead of on a worker thread (tests: the decodes of a slot come out of the call
    /// that completes it). `process` then takes as long as the decoder.
    pub fn inline(mut self) -> WsjtRx {
        self.threaded = false;
        self.engine = None;
        self
    }

    /// Slots waiting for the decoder or being decoded.
    pub fn pending(&self) -> usize {
        match &self.engine {
            Some(Engine::Thread(sh)) => {
                let g = lock(sh);
                g.jobs.len() + usize::from(g.busy)
            }
            _ => 0,
        }
    }

    /// Waits until the worker has decoded every queued slot, at most `timeout` (tests and tools; never called by
    /// `process`). True when idle.
    pub fn wait_idle(&self, timeout: Duration) -> bool {
        let Some(Engine::Thread(sh)) = &self.engine else {
            return true;
        };
        let t_end = std::time::Instant::now() + timeout;
        let mut g = lock(sh);
        while g.busy || !g.jobs.is_empty() {
            let now = std::time::Instant::now();
            if now >= t_end {
                return false;
            }
            g = match sh.1.wait_timeout(g, t_end - now) {
                Ok((g, _)) => g,
                Err(e) => e.into_inner().0,
            };
        }
        true
    }

    pub(super) fn utc_of(&self, k: f64) -> f64 {
        self.anchor_utc + (k - self.delay) / AUDIO_RATE
    }

    pub(super) fn now(&self) -> f64 {
        match &self.clock {
            SlotClock::Func(f) => f(),
            _ => system_utc(),
        }
    }

    pub(super) fn engine(&mut self) -> &mut Engine {
        if self.engine.is_none() {
            let mut e = None;
            if self.threaded {
                let sh: SharedRef = Arc::new((Mutex::new(Shared::default()), Condvar::new()));
                let s2 = sh.clone();
                match std::thread::Builder::new()
                    .name(format!("rusty-air-sdr-{}", self.id.as_str()))
                    .spawn(move || worker(s2))
                {
                    Ok(_) => e = Some(Engine::Thread(sh)),
                    Err(err) => log::warn!("wsjt: no decoder thread ({err}); decoding inline"),
                }
            }
            self.engine =
                Some(e.unwrap_or_else(|| Engine::Inline(Box::default(), VecDeque::new())));
        }
        self.engine
            .get_or_insert_with(|| Engine::Inline(Box::default(), VecDeque::new()))
    }

    pub(super) fn submit(&mut self, s: Slot) {
        let mut dropped = 0;
        match self.engine() {
            Engine::Thread(sh) => {
                let mut g = lock(sh);
                // a slow computer: never more than a few slots waiting; the oldest are given up
                while g.jobs.len() >= MAX_JOBS {
                    g.jobs.pop_front();
                    dropped += 1;
                }
                g.jobs.push_back(s);
                sh.1.notify_one();
            }
            Engine::Inline(st, done) => {
                for d in decode_guarded(&s, st) {
                    if done.len() >= MAX_DONE {
                        done.pop_front();
                    }
                    done.push_back(d);
                }
            }
        }
        self.dropped += dropped;
    }

    pub(super) fn take_done(&mut self) -> Vec<FtxDecode> {
        match &mut self.engine {
            Some(Engine::Thread(sh)) => lock(sh).done.drain(..).collect(),
            Some(Engine::Inline(_, done)) => done.drain(..).collect(),
            None => Vec::new(),
        }
    }

    /// Queues every slot whose window the audio has passed, and trims the buffer.
    pub(super) fn schedule(&mut self) {
        let p = self.cfg.period();
        if self.buf.is_empty() || !(p > 0.0) {
            return;
        }
        let (a, b, dt_min, dt_max) = self.cfg.window();
        let u_start = self.utc_of(self.base as f64);
        let u_end = self.utc_of((self.base + self.buf.len() as i64) as f64);
        if !u_start.is_finite() || !u_end.is_finite() {
            return;
        }
        if self.next_slot.is_nan() {
            // start mid-slot: a transmission missing more than its first second waits for the next slot
            let mut s = (u_start / p).floor() * p;
            let over =
                u_start - s - spec_cfg(self.cfg.mode, self.cfg.sub, self.cfg.period).t0 - 1.0;
            if over > 0.0 {
                s += p * (over / p).ceil();
            }
            self.next_slot = s;
        }
        // the clock jumped far ahead: skip straight to the last slots, never slot by slot
        let complete = ((u_end - b - self.next_slot) / p).floor() + 1.0;
        if complete > MAX_JOBS as f64 {
            self.next_slot += (complete - MAX_JOBS as f64) * p;
            if !self.next_slot.is_finite() {
                self.next_slot = f64::NAN;
                return;
            }
        }
        for _ in 0..MAX_JOBS {
            let s = self.next_slot;
            if u_end < s + b {
                break;
            }
            self.next_slot = s + p;
            let ja = (s + a - self.anchor_utc) * AUDIO_RATE + self.delay;
            let i0 = ja.floor();
            let nwin = ((b - a) * AUDIO_RATE).ceil().max(0.0) as usize;
            let x0 = a + (i0 - ja) / AUDIO_RATE;
            let i0 = i0 as i64;
            let mut x = vec![0f32; nwin];
            for (i, v) in x.iter_mut().enumerate() {
                let k = i0 + i as i64 - self.base;
                if k >= 0 && (k as usize) < self.buf.len() {
                    *v = self.buf[k as usize];
                }
            }
            let mut sl = Slot::new(self.cfg.mode, x, x0);
            sl.sub = self.cfg.sub;
            sl.period = p;
            sl.dt_min = dt_min;
            sl.dt_max = dt_max;
            sl.slot_utc = s;
            sl.mirrored = self.cfg.mirrored;
            self.submit(sl);
        }
        // keep what the next slot needs, never more than five minutes (or a period and a minute)
        if self.next_slot.is_finite() {
            let keep =
                ((self.next_slot + a - 1.0 - self.anchor_utc) * AUDIO_RATE + self.delay).floor();
            if keep.is_finite() {
                let drop = (keep as i64 - self.base).clamp(0, self.buf.len() as i64) as usize;
                self.buf.drain(..drop);
                self.base += drop as i64;
            }
        }
        let cap = (300f64.max(p + 60.0) * AUDIO_RATE) as usize;
        if self.buf.len() > cap {
            let d = self.buf.len() - cap;
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }

    pub(super) fn emit(&mut self, d: FtxDecode, out: &mut RxOutput) {
        self.decodes += 1;
        self.last_snr = Some(d.snr_db);
        self.last_decode_utc = d.slot_utc;
        let utc = hms(d.slot_utc);
        let mut summary = format!(
            "{utc} {:+3} dB {:+.1} s {:>4.0} Hz  {}",
            d.snr_db, d.dt, d.hz, d.msg
        );
        if d.mirrored {
            summary.push_str("  (mirrored)");
        }
        let mut dec = Decode::new(self.id, summary)
            .field("mode", self.cfg.label())
            .field("message", &d.msg)
            .field("snr_db", d.snr_db)
            .field("dt_s", format!("{:.2}", d.dt))
            .field("audio_hz", format!("{:.1}", d.hz))
            .field("slot_utc", &utc);
        if let Some(c) = self.tuned {
            dec = dec.field("rf_hz", format!("{:.0}", c + f64::from(d.hz)));
        }
        if !d.call.is_empty() {
            dec = dec.field("call", &d.call);
        }
        if !d.grid.is_empty() {
            dec = dec.field("grid", &d.grid);
        }
        if let Some(p) = d.dbm {
            dec = dec.field("dbm", p);
        }
        if d.cq {
            dec = dec.field("cq", true);
        }
        if d.mirrored {
            dec = dec.field("mirrored", true);
        }
        if self.follow && d.slot_utc.is_finite() && d.slot_utc > 0.0 {
            dec.time = UNIX_EPOCH + Duration::from_secs_f64(d.slot_utc);
        }
        if let Some((lat, lon)) = grid_to_lat_lon(&d.grid) {
            dec = dec.at(lat, lon);
        }
        out.decodes.push(dec);
        out.text.push(TextOut {
            channel: "decodes".to_owned(),
            text: format!(
                "{utc} {:+3} {:+.1} {:>4.0} {}\n",
                d.snr_db, d.dt, d.hz, d.msg
            ),
        });
        self.note_station(&d);
    }

    pub(super) fn note_station(&mut self, d: &FtxDecode) {
        if d.call.is_empty() || d.call.starts_with('<') {
            return;
        }
        self.seq += 1;
        if let Some(r) = self.stations.iter_mut().find(|r| r.call == d.call) {
            if !d.grid.is_empty() {
                r.grid = d.grid.clone();
            }
            r.snr = d.snr_db;
            r.hz = d.hz;
            r.slot_utc = d.slot_utc;
            r.count = r.count.saturating_add(1);
            r.msg = d.msg.clone();
            r.seq = self.seq;
            return;
        }
        if self.stations.len() >= MAX_STATIONS
            && let Some(i) = self
                .stations
                .iter()
                .enumerate()
                .min_by_key(|(_, r)| r.seq)
                .map(|(i, _)| i)
        {
            self.stations.swap_remove(i);
        }
        self.stations.push(StationRow {
            call: d.call.clone(),
            grid: d.grid.clone(),
            snr: d.snr_db,
            hz: d.hz,
            slot_utc: d.slot_utc,
            count: 1,
            msg: d.msg.clone(),
            seq: self.seq,
        });
    }

    pub(super) fn table(&self) -> TableOut {
        let mut rows: Vec<&StationRow> = self.stations.iter().collect();
        rows.sort_by_key(|r| std::cmp::Reverse(r.seq));
        TableOut {
            key: format!("{}-stations", self.id.as_str()),
            title: format!("{} stations heard", self.cfg.mode.name()),
            columns: [
                "Call",
                "Grid",
                "SNR dB",
                "Audio Hz",
                "Last UTC",
                "Heard",
                "Last message",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: rows
                .iter()
                .map(|r| {
                    vec![
                        r.call.clone(),
                        r.grid.clone(),
                        format!("{:+}", r.snr),
                        format!("{:.0}", r.hz),
                        hms(r.slot_utc),
                        r.count.to_string(),
                        r.msg.clone(),
                    ]
                })
                .collect(),
        }
    }

    /// The stations heard, newest first, as (call, grid).
    pub fn stations(&self) -> Vec<(String, String)> {
        self.table()
            .rows
            .into_iter()
            .map(|r| (r[0].clone(), r[1].clone()))
            .collect()
    }

    pub(super) fn clear_stream(&mut self) {
        self.demod.reset();
        self.buf.clear();
        self.base = 0;
        self.n_audio = 0;
        self.first = true;
        self.err_ema = 0.0;
        self.next_slot = f64::NAN;
        match &mut self.engine {
            Some(Engine::Thread(sh)) => {
                let mut g = lock(sh);
                g.jobs.clear();
                g.done.clear();
                g.clear = true;
            }
            Some(Engine::Inline(st, done)) => {
                **st = DecState::default();
                done.clear();
            }
            None => {}
        }
    }
}

/// "HHMMSS" of a UTC time in seconds.
pub(super) fn hms(t: f64) -> String {
    if !t.is_finite() {
        return "------".to_owned();
    }
    let s = t.rem_euclid(86_400.0).floor() as u32;
    format!("{:02}{:02}{:02}", s / 3600, s / 60 % 60, s % 60)
}

pub(super) const SUBS_JT65: [&str; 3] = ["A", "B", "C"];
pub(super) const SUBS_Q65: [&str; 5] = ["A", "B", "C", "D", "E"];
pub(super) const SUBS_JT4: [&str; 7] = ["A", "B", "C", "D", "E", "F", "G"];

pub(super) fn period_text(p: f64) -> String {
    format!("{}", p.round() as i64)
}

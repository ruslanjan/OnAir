// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Bank {
    pub fn new() -> Bank {
        Bank {
            chans: Vec::new(),
            center: 0.0,
            rate: 0.0,
            pfb: None,
            wanted: Vec::new(),
            bin_out: Vec::new(),
            station: Station::default(),
            out: None,
            notes: VecDeque::new(),
            dropped_decodes: 0,
            scratch: Vec::new(),
            rx_out: RxOutput::default(),
            load: 0.0,
            replan: true,
            last_report: None,
            dc_shift: 0.0,
        }
    }

    /// Where the decodes go (None: they are only counted and shown).
    pub fn set_output(&mut self, out: Option<Box<dyn DecodeOut>>) {
        self.out = out;
        self.last_report = None;
    }

    pub fn set_station(&mut self, st: &Station) {
        self.station = st.clone();
        for c in &mut self.chans {
            let rx = &mut c.rx;
            let _ = catch_unwind(AssertUnwindSafe(|| rx.set_station(st)));
        }
    }

    pub fn len(&self) -> usize {
        self.chans.len()
    }

    pub fn is_empty(&self) -> bool {
        self.chans.is_empty()
    }

    /// Add a channel. Errors: an unknown mode, too many channels, a used id,
    /// a bad frequency.
    pub fn add(&mut self, id: ChannelId, spec: ChannelSpec) -> Result<(), String> {
        let def = rusty_air_sdr_modes::registry::get(spec.mode)
            .ok_or_else(|| format!("unknown mode \"{}\"", spec.mode))?;
        let rx = catch_unwind(AssertUnwindSafe(def.receiver))
            .map_err(|_| "the receiver failed to start".to_owned())?;
        self.add_receiver(id, spec, &def.info, rx)
    }

    /// Add a channel with a receiver made elsewhere (a receiver that is not
    /// in the registry). `info` gives its rate and band.
    pub fn add_receiver(
        &mut self,
        id: ChannelId,
        spec: ChannelSpec,
        info: &'static ModeInfo,
        mut rx: Box<dyn Receiver>,
    ) -> Result<(), String> {
        if self.chans.len() >= MAX_CHANNELS {
            return Err(format!("at most {MAX_CHANNELS} channels"));
        }
        if self.chans.iter().any(|c| c.id == id) {
            return Err(format!("channel {} exists", id.0));
        }
        if !(spec.freq_hz.is_finite() && spec.freq_hz >= 0.0) {
            return Err("bad frequency".into());
        }
        if !(info.sample_rate.is_finite() && info.sample_rate > 0.0) {
            return Err("bad receiver rate".into());
        }
        let station = &self.station;
        let bad = catch_unwind(AssertUnwindSafe(|| {
            let mut bad = Vec::new();
            for (k, v) in &spec.params {
                if let Err(e) = rx.set_param(k, v) {
                    bad.push(format!("{k}: {e}"));
                }
            }
            rx.set_station(station);
            bad
        }))
        .map_err(|_| "the receiver failed to start".to_owned())?;
        self.chans.push(Chan {
            id,
            spec,
            info,
            rx,
            path: None,
            slot: 0,
            state: ChannelState::Waiting,
            offset: 0.0,
            level: -200.0,
            status: RxStatus::default(),
            voice: false,
            decodes: 0,
            recent: VecDeque::new(),
            text: String::new(),
            tables: Vec::new(),
            image: None,
            note: bad.join("; "),
        });
        self.replan = true;
        Ok(())
    }

    /// Remove a channel. False when there is none with this id.
    pub fn remove(&mut self, id: ChannelId) -> bool {
        let n = self.chans.len();
        self.chans.retain(|c| c.id != id);
        self.replan = true;
        self.chans.len() != n
    }

    pub fn clear(&mut self) {
        self.chans.clear();
        self.replan = true;
    }

    /// Change a channel. A new mode makes a new receiver; a new frequency
    /// or new settings keep it.
    pub fn update(&mut self, id: ChannelId, spec: ChannelSpec) -> Result<(), String> {
        let Some(i) = self.chans.iter().position(|c| c.id == id) else {
            return Err(format!("no channel {}", id.0));
        };
        if self.chans[i].spec.mode != spec.mode {
            let old = self.chans.remove(i);
            return match self.add(id, spec) {
                Ok(()) => Ok(()),
                Err(e) => {
                    self.chans.insert(i, old);
                    Err(e)
                }
            };
        }
        if !(spec.freq_hz.is_finite() && spec.freq_hz >= 0.0) {
            return Err("bad frequency".into());
        }
        let c = &mut self.chans[i];
        let mut bad = Vec::new();
        for (k, v) in &spec.params {
            if c.spec.params.iter().any(|(k2, v2)| k2 == k && v2 == v) {
                continue;
            }
            let rx = &mut c.rx;
            match catch_unwind(AssertUnwindSafe(|| rx.set_param(k, v))) {
                Ok(Ok(())) => {}
                Ok(Err(e)) => bad.push(format!("{k}: {e}")),
                Err(_) => bad.push(format!("{k}: the receiver failed")),
            }
        }
        c.note = bad.join("; ");
        if c.spec.freq_hz != spec.freq_hz || c.spec.enabled != spec.enabled {
            self.replan = true;
        }
        c.spec = spec;
        Ok(())
    }

    /// The parameters of a channel's receiver.
    pub fn params(&self, id: ChannelId) -> Vec<rusty_air_sdr_core::Param> {
        self.chans
            .iter()
            .find(|c| c.id == id)
            .and_then(|c| catch_unwind(AssertUnwindSafe(|| c.rx.params())).ok())
            .unwrap_or_default()
    }

    /// Forget the signal (a new source): filters and receivers start again,
    /// the counts and the lists stay.
    pub fn reset(&mut self) {
        if let Some(p) = &mut self.pfb {
            p.reset();
        }
        for c in &mut self.chans {
            if let Some(p) = &mut c.path {
                p.reset();
            }
            let rx = &mut c.rx;
            let _ = catch_unwind(AssertUnwindSafe(|| rx.reset()));
        }
    }

    /// Add a note for the panel (a refused request, an error).
    pub fn note(&mut self, s: String) {
        log::warn!("wide: {s}");
        self.notes.push_back(s);
        while self.notes.len() > MAX_NOTES {
            self.notes.pop_front();
        }
    }

    /// Build the paths again after a change of the span or of the channels.
    fn plan(&mut self) {
        self.replan = false;
        let rate = self.rate;
        // the bank's bins: the fewest that the narrow channels allow
        let mut m: Option<usize> = None;
        for c in &self.chans {
            if c.spec.enabled
                && let Some(b) = bins_for(rate, c.info.sample_rate, need_bw(c.info))
            {
                m = Some(m.map_or(b, |x: usize| x.min(b)));
            }
        }
        match m {
            Some(m) if rate > 0.0 => {
                if self
                    .pfb
                    .as_ref()
                    .is_none_or(|p| p.bins() != m || p.rate() != rate)
                {
                    self.pfb = Some(Pfb::new(m, rate));
                }
            }
            _ => self.pfb = None,
        }
        self.wanted.clear();
        let center = self.center;
        let (lo, hi) = self.usable_span();
        for c in &mut self.chans {
            let offset = c.spec.freq_hz - center;
            let half = c.info.bandwidth.abs() * 0.5;
            c.state = if !c.spec.enabled {
                ChannelState::Disabled
            } else if rate <= 0.0 {
                ChannelState::Waiting
            } else if offset - half < lo || offset + half > hi {
                ChannelState::OutOfSpan
            } else {
                ChannelState::Running
            };
            if c.state != ChannelState::Running {
                c.path = None;
                continue;
            }
            let fits = bins_for(rate, c.info.sample_rate, need_bw(c.info)).is_some();
            let (source, in_rate) = match (&self.pfb, fits) {
                (Some(p), true) => {
                    let (index, centre_hz) = p.nearest_bin(offset);
                    let slot = match self.wanted.iter().position(|&w| w == index) {
                        Some(s) => s,
                        None => {
                            self.wanted.push(index);
                            self.wanted.len() - 1
                        }
                    };
                    c.slot = slot;
                    (Source::Bin { index, centre_hz }, p.bin_rate())
                }
                _ => (Source::Direct, rate),
            };
            let same = c
                .path
                .as_ref()
                .is_some_and(|p| p.source == source && p.in_rate() == in_rate);
            if same {
                if let Some(p) = &mut c.path {
                    p.retune(offset);
                }
            } else {
                c.path = Some(ChannelPath::new(
                    source,
                    in_rate,
                    offset,
                    c.info.sample_rate,
                ));
            }
            if c.offset != offset || !same {
                c.offset = offset;
                let rx = &mut c.rx;
                let _ = catch_unwind(AssertUnwindSafe(|| rx.set_tuning(center, offset)));
            }
        }
        self.bin_out.resize_with(self.wanted.len(), Vec::new);
    }

    /// Feed one block of the span (DC = `center`, at `rate`).
    pub fn process(&mut self, samples: &[Complex32], center: Hz, rate: f64) {
        if !(rate.is_finite() && rate > 0.0 && center.is_finite()) {
            return;
        }
        if center != self.center || rate != self.rate {
            self.center = center;
            self.rate = rate;
            self.replan = true;
        }
        if self.replan {
            self.plan();
        }
        if self.chans.is_empty() || samples.is_empty() {
            self.report(None);
            return;
        }
        let t0 = Instant::now();
        if let Some(p) = &mut self.pfb
            && !self.wanted.is_empty()
        {
            self.bin_out.iter_mut().for_each(Vec::clear);
            p.process(samples, &self.wanted, &mut self.bin_out);
        }
        let mut failed = Vec::new();
        let mut retunes = Vec::new();
        for i in 0..self.chans.len() {
            let c = &mut self.chans[i];
            if c.state != ChannelState::Running {
                continue;
            }
            let Some(path) = &mut c.path else { continue };
            let input: &[Complex32] = match path.source {
                Source::Bin { .. } => match self.bin_out.get(c.slot) {
                    Some(v) => v,
                    None => continue,
                },
                Source::Direct => samples,
            };
            path.process(input, &mut self.scratch);
            if self.scratch.is_empty() {
                continue;
            }
            let p =
                self.scratch.iter().map(|x| x.norm_sqr()).sum::<f32>() / self.scratch.len() as f32;
            let db = 10.0 * p.max(1e-20).log10();
            c.level = if c.level < -190.0 {
                db
            } else {
                c.level + 0.2 * (db - c.level)
            };
            self.rx_out.clear();
            let rx = &mut c.rx;
            let out = &mut self.rx_out;
            let iq = &self.scratch;
            let ok = catch_unwind(AssertUnwindSafe(|| {
                rx.process(iq, out);
                (rx.status(), rx.voice_active())
            }));
            match ok {
                Ok((st, voice)) => {
                    c.status = st;
                    c.voice = voice;
                }
                Err(_) => {
                    failed.push(i);
                    continue;
                }
            }
            if let Some(r) = self.rx_out.retune.take() {
                retunes.push((i, r));
            }
            take_output(
                c,
                &mut self.rx_out,
                self.out.as_deref(),
                &mut self.dropped_decodes,
            );
        }
        for (i, r) in retunes {
            self.apply_retune(i, r);
        }
        self.drop_failed(failed);
        if self.out.is_some() {
            self.report(self.best_locked());
        }
        let spent = t0.elapsed().as_secs_f64();
        let covers = samples.len() as f64 / rate;
        if covers > 0.0 {
            self.load += 0.1 * (spent / covers - self.load);
        }
    }

    fn apply_retune(&mut self, i: usize, r: RetuneRequest) {
        let center = self.center;
        let Some(c) = self.chans.get_mut(i) else {
            return;
        };
        let f = match r {
            RetuneRequest::Channel(f) => f,
            RetuneRequest::Offset(o) => center + o,
            RetuneRequest::Center(_) => {
                c.note = "a wide channel cannot retune the radio".into();
                return;
            }
        };
        if f.is_finite() && f >= 0.0 && f != c.spec.freq_hz {
            c.spec.freq_hz = f;
            self.replan = true;
        }
    }

    fn drop_failed(&mut self, failed: Vec<usize>) {
        for &i in failed.iter().rev() {
            let c = self.chans.remove(i);
            self.note(format!(
                "channel \"{}\" removed: its receiver ({}) failed",
                c.spec.label(),
                c.spec.mode
            ));
            self.replan = true;
        }
    }

    /// The end of the input: give what the receivers still hold.
    pub fn flush(&mut self) {
        let mut failed = Vec::new();
        for i in 0..self.chans.len() {
            let c = &mut self.chans[i];
            if c.state != ChannelState::Running {
                continue;
            }
            let rx = &mut c.rx;
            match catch_unwind(AssertUnwindSafe(|| rx.flush())) {
                Ok(mut o) => take_output(c, &mut o, self.out.as_deref(), &mut self.dropped_decodes),
                Err(_) => failed.push(i),
            }
        }
        self.drop_failed(failed);
    }

    /// The locked channel with the best SNR (the strongest when none has
    /// one) and the count of locked channels.
    pub fn best_locked(&self) -> Option<rusty_air_sdr_engine::SpanStatus> {
        let locked = || {
            self.chans
                .iter()
                .filter(|c| c.state == ChannelState::Running && c.status.locked)
        };
        let key = |c: &Chan| (c.status.snr_db.unwrap_or(-1000.0), c.level);
        let best = locked().max_by(|a, b| {
            key(a)
                .partial_cmp(&key(b))
                .unwrap_or(std::cmp::Ordering::Equal)
        })?;
        Some(rusty_air_sdr_engine::SpanStatus {
            freq_hz: best.spec.freq_hz,
            status: best.status.clone(),
            locked: locked().count(),
        })
    }

    /// The state for the panel.
    pub fn view(&self) -> BankView {
        BankView {
            center: self.center,
            rate: self.rate,
            bins: self.pfb.as_ref().map_or(0, |p| p.bins()),
            load: self.load,
            dropped_decodes: self.dropped_decodes,
            notes: self.notes.iter().cloned().collect(),
            channels: self
                .chans
                .iter()
                .map(|c| ChannelView {
                    id: c.id,
                    spec: c.spec.clone(),
                    state: c.state.clone(),
                    path: match c.path.as_ref().map(|p| p.source) {
                        Some(Source::Bin { index, .. }) => format!(
                            "bin {index} of {}",
                            self.pfb.as_ref().map_or(0, |p| p.bins())
                        ),
                        Some(Source::Direct) => "direct".into(),
                        None => "-".into(),
                    },
                    level_db: c.level,
                    status: c.status.clone(),
                    voice: c.voice,
                    decodes: c.decodes,
                    recent: c.recent.iter().cloned().collect(),
                    text: c.text.clone(),
                    tables: c.tables.clone(),
                    image: c.image.clone(),
                    note: c.note.clone(),
                })
                .collect(),
        }
    }
}

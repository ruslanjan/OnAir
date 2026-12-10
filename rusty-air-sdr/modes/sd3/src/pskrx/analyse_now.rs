// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PskReceiver {
    pub fn new(rate: f64) -> Self {
        Self::with(rate, Settings::default())
    }

    pub fn with(rate: f64, cfg: Settings) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            RATE
        };
        let span = if cfg.span_hz > 0.0 {
            cfg.span_hz.min(rate * 0.9)
        } else {
            (200e3f64).min(rate * 0.8)
        };
        let front = (span < 0.75 * rate).then(|| Channeliser::new(rate, 0.0, span, 0.0));
        let front_rate = front.as_ref().map_or(rate, |f| f.out_rate());
        let sync_bits = parse_bits_or_hex(&cfg.sync);
        PskReceiver {
            rate,
            sync_bits,
            front,
            front_rate,
            span,
            hist_f: Hist {
                v: Vec::new(),
                cap: (2.0 * front_rate).min(2.5e6) as usize,
            },
            zoom_on: false,
            zoom_misses: 0,
            zoom: Channeliser::default(),
            zoom_rate: 0.0,
            zoom_offset: 0.0,
            zoom_pass: 0.0,
            hist_z: Hist::default(),
            locked: false,
            via_zoom: false,
            chan: Channeliser::default(),
            demod: Demod::default(),
            bitdec: BitDecoder::default(),
            order: Order::Bpsk,
            baud: 0.0,
            bad_checks: 0,
            n_in: 0,
            next_analyse: (0.4 * rate) as u64,
            next_track: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            next_tab: 0.0,
            state: 0,
            status: "searching for a signal".into(),
            cfo_hz: 0.0,
            ebn0_db: 0.0,
            evm: 0.0,
            analyses: 0,
            last: None,
            symbols: 0,
            bits_total: 0,
            syncs: 0,
            tail: Bits::new(),
            frame: None,
            frames: 0,
            events: Vec::new(),
            budget: 20.0,
            budget_t: 0.0,
            s_f: Vec::new(),
            s_z: Vec::new(),
            s_c: Vec::new(),
            cfg,
        }
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    pub fn order(&self) -> Order {
        self.order
    }

    pub fn baud(&self) -> f64 {
        self.baud
    }

    pub fn cfo_hz(&self) -> f64 {
        self.cfo_hz
    }

    pub fn syncs(&self) -> u64 {
        self.syncs
    }

    pub fn analysis(&self) -> Option<&Analysis> {
        self.last.as_ref()
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    pub(super) fn unlock(&mut self, say: bool) {
        if self.locked && say {
            self.events
                .push(Decode::new(ModeId(ID), "Lock lost: searching again").field("event", "lost"));
        }
        if self.locked && self.via_zoom {
            self.zoom_on = false;
            self.hist_z.clear();
        }
        self.locked = false;
        self.via_zoom = false;
        self.bad_checks = 0;
        self.state = 0;
        self.frame = None;
    }

    pub(super) fn options(&self, max_sec: f64, near_max: f64, band: f64) -> AnalyseOptions {
        AnalyseOptions {
            band_hz: band,
            force_order: self.cfg.order,
            force_baud: self.cfg.baud,
            force_alpha: self.cfg.alpha,
            snap_standard: self.cfg.snap,
            near_centre: true,
            near_max_hz: near_max,
            max_seconds: max_sec,
        }
    }

    pub(super) fn analyse_now(&mut self) {
        if self.locked {
            return;
        }
        if self.zoom_on {
            let z = self.hist_z.tail();
            if (z.len() as f64) < 0.5 * self.zoom_rate {
                return;
            }
            let a = analyse(
                z,
                self.zoom_rate,
                &self.options(30.0, (0.25 * self.zoom_pass).max(200.0), self.zoom_pass),
            );
            self.analyses += 1;
            self.status = a.status.clone();
            if a.signal {
                self.cfo_hz = self.zoom_offset + a.carrier.offset_hz;
            }
            if a.locked {
                let c = a.carrier_hz;
                self.lock_on(a, c, true);
                return;
            }
            self.state = a.signal as u8;
            if !a.signal {
                self.zoom_misses += 1;
                if self.zoom_misses >= 4 {
                    self.zoom_on = false;
                    self.hist_z.clear();
                }
            }
            self.last = Some(a);
            return;
        }
        let f = self.hist_f.tail();
        if (f.len() as f64) < 0.25 * self.front_rate {
            return;
        }
        let a = analyse(
            f,
            self.front_rate,
            &self.options(2.0, self.span / 2.0, self.span),
        );
        self.analyses += 1;
        self.status = a.status.clone();
        if !a.signal {
            self.state = 0;
            self.last = Some(a);
            return;
        }
        self.state = 1;
        self.cfo_hz = a.carrier.offset_hz;
        if a.locked {
            let c = a.carrier_hz;
            self.lock_on(a, c, false);
            return;
        }
        let w = a
            .carrier
            .occ_hz
            .max(a.carrier.bw10_hz)
            .max(a.carrier.bw3_hz * 1.5);
        if w < self.span / 6.0 || !a.rate_found {
            let pass = (w * 2.5).max(a.carrier.bw3_hz * 4.0).max(400.0);
            if pass < self.front_rate * 0.5 {
                self.zoom_offset = a.carrier.offset_hz;
                self.zoom = Channeliser::new(self.front_rate, self.zoom_offset, pass, 0.0);
                self.zoom_pass = pass;
                self.zoom_rate = self.zoom.out_rate();
                self.hist_z = Hist {
                    v: Vec::new(),
                    cap: (30.0 * self.zoom_rate).min(4e6) as usize,
                };
                let mut z = Vec::new();
                let f = self.hist_f.tail().to_vec();
                self.zoom.process(&f, &mut z);
                self.hist_z.push(&z);
                self.zoom_on = true;
                self.zoom_misses = 0;
                log::debug!(
                    "PSK: narrow signal at {:+.1} Hz: zooming in ({pass:.0} Hz wide channel)",
                    self.zoom_offset
                );
            }
        }
        self.last = Some(a);
    }

    pub(super) fn lock_on(&mut self, a: Analysis, carrier: f64, from_zoom: bool) {
        self.order = a.order;
        self.baud = a.baud;
        self.via_zoom = from_zoom;
        let carrier_front = if from_zoom { self.zoom_offset } else { 0.0 } + carrier;
        let occ = if a.rect {
            2.4 * self.baud
        } else {
            (1.0 + a.alpha) * self.baud * 1.25
        };
        let in_rate = if from_zoom {
            self.zoom_rate
        } else {
            self.front_rate
        };
        self.chan = Channeliser::new(in_rate, carrier, occ.max(self.baud * 1.3), 6.0 * self.baud);
        self.demod = Demod::new(DemodConfig {
            order: self.order,
            sps: self.chan.out_rate() / self.baud,
            alpha: if a.rect { 0.0 } else { a.alpha },
            ..Default::default()
        });
        self.bitdec = BitDecoder::new(
            self.order,
            BitOptions {
                diff: self.cfg.diff,
                scr: self.cfg.scr,
                sync: self.sync_bits.clone(),
                invert: self.cfg.invert,
                auto_ambiguity: true,
                ..Default::default()
            },
        );
        self.tail.clear();
        self.frame = None;
        self.locked = true;
        self.bad_checks = 0;
        self.evm = a.evm;
        self.ebn0_db = a.ebn0_db;
        self.state = 2;
        self.cfo_hz = carrier_front;
        self.events.push(
            Decode::new(
                ModeId(ID),
                format!(
                    "Locked: {} {:.2} Bd ({}) at {:+.1} Hz, Eb/N0 about {:.1} dB",
                    self.order.name(),
                    self.baud,
                    a.shape,
                    carrier_front,
                    a.ebn0_db
                ),
            )
            .field("event", "lock")
            .field("order", self.order.name())
            .field("baud", format!("{:.0}", self.baud))
            .field("shape", &a.shape),
        );
        let h = if from_zoom {
            self.hist_z.tail().to_vec()
        } else {
            self.hist_f.tail().to_vec()
        };
        let mut y = Vec::new();
        self.chan.process(&h, &mut y);
        self.demodulate(&y);
        if from_zoom {
            self.hist_z.clear();
        } else {
            self.zoom_on = false;
            self.hist_z.clear();
        }
        self.last = Some(a);
    }

    pub(super) fn demodulate(&mut self, y: &[Cf]) {
        let mut syms = Vec::new();
        self.demod.process(y, &mut syms);
        if syms.is_empty() {
            return;
        }
        self.symbols += syms.len() as u64;
        let mut nb = Bits::new();
        self.bitdec.push(&syms, &mut nb);
        self.add_bits(&nb);
    }

    pub(super) fn add_bits(&mut self, nb: &[u8]) {
        if nb.is_empty() {
            return;
        }
        self.bits_total += nb.len() as u64;
        if self.sync_bits.is_empty() {
            return;
        }
        let mut want = self.sync_bits.clone();
        if self.cfg.invert {
            want.iter_mut().for_each(|v| *v ^= 1);
        }
        let l = want.len();
        let mut w = std::mem::take(&mut self.tail);
        let old = w.len();
        w.extend_from_slice(nb);
        let mut from = old;
        for at in find_sync(&w, &want, l / 12) {
            if at <= old {
                continue;
            }
            // the bits before this sync word close the frame in progress
            if let Some(mut f) = self.frame.take() {
                let end = at - l;
                if end > from {
                    f.extend_from_slice(&w[from..end]);
                }
                if end < from {
                    f.truncate(f.len().saturating_sub(from - end));
                }
                self.emit_frame(f);
            }
            self.syncs += 1;
            self.frame = Some(Bits::new());
            from = at;
        }
        if let Some(f) = self.frame.as_mut() {
            f.extend_from_slice(&w[from.max(old)..]);
            if f.len() > 1 << 16 {
                let f = self.frame.take().unwrap_or_default();
                self.emit_frame(f);
            }
        }
        let keep = w.len().min(l.saturating_sub(1));
        self.tail = w[w.len() - keep..].to_vec();
    }

    pub(super) fn emit_frame(&mut self, f: Bits) {
        if f.len() < 8 {
            return;
        }
        self.frames += 1;
        let now = self.now();
        self.budget = (self.budget + (now - self.budget_t) * 20.0).min(20.0);
        self.budget_t = now;
        if self.budget < 1.0 {
            return;
        }
        self.budget -= 1.0;
        let bytes = pack_bits(&f[..f.len() / 8 * 8]);
        let hex: String = bytes.iter().map(|b| format!("{b:02X}")).collect();
        let ascii: String = bytes
            .iter()
            .map(|&b| {
                if (32..127).contains(&b) {
                    b as char
                } else {
                    '.'
                }
            })
            .collect();
        let shown = &hex[..hex.len().min(64)];
        self.events.push(
            Decode::new(
                ModeId(ID),
                format!(
                    "Frame {}: {} bytes, {shown}{}",
                    self.frames,
                    bytes.len(),
                    if hex.len() > 64 { "..." } else { "" }
                ),
            )
            .field("frame", self.frames)
            .field("bits", f.len())
            .field("hex", &hex)
            .field("ascii", &ascii),
        );
    }

    pub(super) fn track(&mut self) {
        if !self.locked {
            return;
        }
        let st = self.demod.stats();
        self.evm = st.evm;
        let mer = if st.evm > 0.0 {
            -20.0 * st.evm.log10()
        } else {
            60.0
        };
        self.ebn0_db = mer - 10.0 * (self.order.bits() as f64).log10();
        let f_hz = st.freq * self.chan.out_rate() / (2.0 * PI);
        self.cfo_hz =
            if self.via_zoom { self.zoom_offset } else { 0.0 } + self.chan.offset() + f_hz;
        if self.cfg.follow && f_hz.abs() > 0.01 * self.baud {
            let off = self.chan.offset() + f_hz;
            self.chan.set_offset(off);
            self.demod.add_freq(-st.freq);
        }
        if self.cfg.follow && self.via_zoom && self.chan.offset().abs() > 0.2 * self.zoom_pass {
            self.zoom_offset += self.chan.offset();
            self.zoom.set_offset(self.zoom_offset);
            self.chan.set_offset(0.0);
        }
        if st.symbols > 200 && st.evm > 1.4 * lock_evm(self.order) {
            self.bad_checks += 1;
        } else {
            self.bad_checks = 0;
        }
        let need = (400.0 / self.baud.max(1.0) / 0.1).max(20.0);
        if self.bad_checks as f64 > need {
            self.unlock(true);
            self.next_analyse = self.n_in;
            self.status = "signal lost, searching".into();
        }
    }

    pub(super) fn chunk(&mut self, x: &[Cf]) {
        for v in x {
            if v.re.is_finite() && v.im.is_finite() {
                self.power += v.norm_sqr() as f64;
            }
        }
        self.n_power += x.len() as u64;
        self.s_f.clear();
        match &mut self.front {
            Some(f) => f.process(x, &mut self.s_f),
            None => self.s_f.extend(x.iter().map(|v| {
                if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Cf::default()
                }
            })),
        }
        let sf = std::mem::take(&mut self.s_f);
        self.hist_f.push(&sf);
        self.s_z.clear();
        if self.zoom_on {
            self.zoom.process(&sf, &mut self.s_z);
            if !self.locked {
                let z = std::mem::take(&mut self.s_z);
                self.hist_z.push(&z);
                self.s_z = z;
            }
        }
        if self.locked {
            self.s_c.clear();
            let src = if self.via_zoom {
                std::mem::take(&mut self.s_z)
            } else {
                sf.clone()
            };
            let mut c = std::mem::take(&mut self.s_c);
            self.chan.process(&src, &mut c);
            self.demodulate(&c);
            self.s_c = c;
            if self.via_zoom {
                self.s_z = src;
            }
        }
        self.s_f = sf;
        self.n_in += x.len() as u64;
        if self.locked && self.n_in >= self.next_track {
            self.next_track = self.n_in + (0.1 * self.rate) as u64;
            self.track();
        }
        if !self.locked && self.n_in >= self.next_analyse {
            self.next_analyse = self.n_in + (0.5 * self.rate) as u64;
            self.analyse_now();
        }
    }
}

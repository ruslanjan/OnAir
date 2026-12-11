// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub struct EczasRx {
    pub(super) n_in: i64,
    pub(super) lo: Complex32,
    pub(super) st: (f64, f64),
    pub(super) afc_hz: f64,
    pub(super) res_hz: f64,
    pub(super) afc_count: u32,
    pub(super) k8: u64,
    pub(super) narrow: Lp4,
    pub(super) wide: Lp4,
    pub(super) w_prev: (f64, f64),
    pub(super) w_cor: (f64, f64),
    pub(super) w_pow: f64,
    pub(super) w_count: u32,
    pub(super) prev: (f64, f64),
    pub(super) have_prev: bool,
    pub(super) dphi: Vec<f64>,
    pub(super) dp_pos: usize,
    pub(super) dp_sum: f64,
    pub(super) p_all: f64,
    pub(super) p_nar: f64,
    pub(super) snr_db: f64,
    pub(super) level_db: f64,
    pub(super) carrier: bool,
    pub(super) slicer: Slicer,
    pub(super) coh: Slicer,
    pub(super) ref_c: (f64, f64),
    pub(super) res_ph: f64,
    pub(super) recent_utc: [i64; 4],
    pub(super) recent_pos: usize,
    pub(super) next_report: f64,
    // results
    pub(super) log: VecDeque<FrameLog>,
    pub(super) have_pkt: bool,
    pub(super) pkt: Option<TimePacket>,
    pub(super) pkt_stream: f64,
    pub(super) pkt_utc: f64,
    pub(super) agree: i32,
    pub(super) cand: Option<(f64, f64)>,
    pub(super) ok: u64,
    pub(super) bad: u64,
    pub(super) clock: ClockMode,
    pub(super) wall_win: f64,
    pub(super) wall_min_cur: f64,
    pub(super) wall_min_prev: f64,
    pub(super) offset_ms: Option<f64>,
    pub(super) off_avg: VecDeque<f64>,
    pub(super) rx_lat: f64,
    pub(super) rx_lon: f64,
    pub(super) pending: Vec<Decode>,
    pub(super) table_due: bool,
}

impl Default for EczasRx {
    fn default() -> Self {
        Self::new()
    }
}

pub(super) fn wall_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

impl EczasRx {
    pub fn new() -> EczasRx {
        let mut r = EczasRx {
            n_in: 0,
            lo: Complex32::new(1.0, 0.0),
            st: (1.0, 0.0),
            afc_hz: 0.0,
            res_hz: 0.0,
            afc_count: 0,
            k8: 0,
            narrow: Lp4::new(LP_HZ),
            wide: Lp4::new(WIDE_HZ),
            w_prev: (0.0, 0.0),
            w_cor: (0.0, 0.0),
            w_pow: 0.0,
            w_count: 0,
            prev: (0.0, 0.0),
            have_prev: false,
            dphi: vec![0.0; BIT_SAMPLES],
            dp_pos: 0,
            dp_sum: 0.0,
            p_all: 0.0,
            p_nar: 0.0,
            snr_db: -50.0,
            level_db: -200.0,
            carrier: false,
            slicer: Slicer::new(false),
            coh: Slicer::new(true),
            ref_c: (0.0, 0.0),
            res_ph: 0.0,
            recent_utc: [0; 4],
            recent_pos: 0,
            next_report: 0.0,
            log: VecDeque::new(),
            have_pkt: false,
            pkt: None,
            pkt_stream: 0.0,
            pkt_utc: 0.0,
            agree: 0,
            cand: None,
            ok: 0,
            bad: 0,
            clock: ClockMode::Computer,
            wall_win: 0.0,
            wall_min_cur: f64::INFINITY,
            wall_min_prev: f64::INFINITY,
            offset_ms: None,
            off_avg: VecDeque::new(),
            rx_lat: 52.23,
            rx_lon: 21.01,
            pending: Vec::new(),
            table_due: false,
        };
        r.reset_state();
        r
    }

    pub(super) fn reset_state(&mut self) {
        self.n_in = 0;
        self.lo = Complex32::new(1.0, 0.0);
        self.k8 = 0;
        self.afc_hz = 0.0;
        self.res_hz = 0.0;
        self.afc_count = 0;
        self.narrow = Lp4::new(LP_HZ);
        self.wide = Lp4::new(WIDE_HZ);
        self.w_prev = (0.0, 0.0);
        self.w_cor = (0.0, 0.0);
        self.w_pow = 0.0;
        self.w_count = 0;
        self.have_prev = false;
        self.dphi.iter_mut().for_each(|v| *v = 0.0);
        self.dp_pos = 0;
        self.dp_sum = 0.0;
        self.p_all = 0.0;
        self.p_nar = 0.0;
        self.snr_db = -50.0;
        self.level_db = -200.0;
        self.carrier = false;
        self.slicer = Slicer::new(false);
        self.coh = Slicer::new(true);
        self.ref_c = (0.0, 0.0);
        self.res_ph = 0.0;
        self.recent_utc = [0; 4];
        self.recent_pos = 0;
        self.next_report = 0.0;
        self.have_pkt = false;
        self.agree = 0;
        self.cand = None;
        self.wall_win = 0.0;
        self.wall_min_cur = f64::INFINITY;
        self.wall_min_prev = f64::INFINITY;
        self.update_step();
    }

    /// Compare the received time with a clock (see [`ClockMode`]).
    pub fn set_clock_mode(&mut self, m: ClockMode) {
        self.clock = m;
    }
    pub fn set_location(&mut self, lat: f64, lon: f64) {
        if lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0 {
            self.rx_lat = lat;
            self.rx_lon = lon;
        }
    }

    pub(super) fn update_step(&mut self) {
        let w = -2.0 * PI * self.afc_hz / RATE;
        self.st = (w.cos(), w.sin());
    }

    pub(super) fn t_now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    /// The frame log, newest first.
    pub fn log(&self) -> impl Iterator<Item = &FrameLog> {
        self.log.iter()
    }
    /// The last accepted time packet.
    pub fn packet(&self) -> Option<TimePacket> {
        self.pkt
    }
    pub fn snr_db(&self) -> f64 {
        self.snr_db
    }
    pub fn level_db(&self) -> f64 {
        self.level_db
    }
    /// The carrier offset the frequency loop follows (Hz).
    pub fn cfo_hz(&self) -> f64 {
        self.afc_hz + self.res_hz
    }
    /// The computer clock minus the received time, after the propagation delay (ms).
    pub fn clock_offset_ms(&self) -> Option<f64> {
        self.offset_ms
    }
    /// Frames of other slots seen.
    pub fn other_frames(&self) -> u64 {
        self.slicer.stats.other_type
    }
    pub fn carrier(&self) -> bool {
        self.carrier
    }

    pub(super) fn sample8(&mut self, re: f64, im: f64) {
        self.k8 += 1;
        self.p_all += (re * re + im * im - self.p_all) * (1.0 / 8000.0);
        // coarse frequency: the carrier through a wide filter, every half second
        {
            let (wr, wi) = self.wide.run(re, im);
            let (pr, pi) = self.w_prev;
            self.w_cor.0 += wr * pr + wi * pi;
            self.w_cor.1 += wi * pr - wr * pi;
            self.w_pow += wr * wr + wi * wi;
            self.w_prev = (wr, wi);
            self.w_count += 1;
            if self.w_count >= 4000 {
                let strength = self.w_cor.0.hypot(self.w_cor.1) / (self.w_pow + 1e-30);
                let f = self.w_cor.1.atan2(self.w_cor.0) * RATE / (2.0 * PI);
                if strength > 0.6 && f.abs() > 12.0 {
                    self.afc_hz = (self.afc_hz + f).clamp(-250.0, 250.0);
                    self.update_step();
                    self.have_prev = false;
                    self.res_hz = 0.0;
                }
                self.w_cor = (0.0, 0.0);
                self.w_pow = 0.0;
                self.w_count = 0;
            }
        }
        let (ar, ai) = self.narrow.run(re, im);
        self.p_nar += (ar * ar + ai * ai - self.p_nar) * (1.0 / 8000.0);
        let mut d = 0.0;
        if self.have_prev {
            let (pr, pi) = self.prev;
            d = (ai * pr - ar * pi).atan2(ar * pr + ai * pi);
        }
        self.prev = (ar, ai);
        self.have_prev = true;
        // frequency loop: the residual after the mixer, averaged over about a second
        let step_hz = d * RATE / (2.0 * PI);
        self.res_hz += (step_hz.clamp(-20.0, 20.0) - self.res_hz) * (1.0 / 4000.0);
        self.afc_count += 1;
        if self.afc_count >= 800 {
            self.afc_count = 0;
            if self.carrier {
                self.afc_hz = (self.afc_hz + 0.5 * self.res_hz).clamp(-250.0, 250.0);
                self.update_step();
                self.res_hz *= 0.5;
            }
        }
        let dp = d - 2.0 * PI * self.res_hz / RATE;
        self.res_ph += 2.0 * PI * self.res_hz / RATE;
        if self.res_ph > PI {
            self.res_ph -= 2.0 * PI;
        } else if self.res_ph < -PI {
            self.res_ph += 2.0 * PI;
        }
        self.dp_sum += dp - self.dphi[self.dp_pos];
        self.dphi[self.dp_pos] = dp;
        self.dp_pos = (self.dp_pos + 1) % BIT_SAMPLES;
        if self.k8.is_multiple_of(DECIM) {
            // the phase change over the last bit period in units of a full +-36 degree step
            let s = if self.carrier {
                self.dp_sum / RAMP_RAD * SYMBOL_SCALE
            } else {
                0.0
            };
            self.slicer.push(s.round().clamp(-32768.0, 32767.0) as i16);
            // the coherent detector: the carrier turned back by the residual not yet in the mixer, against a
            // reference that follows the midpoint of the two keying phases
            let (c, sn) = (self.res_ph.cos(), self.res_ph.sin());
            let (yr, yi) = (ar * c + ai * sn, ai * c - ar * sn);
            let (rr, ri) = self.ref_c;
            let r2 = rr * rr + ri * ri;
            let mut q = if r2 > 1e-30 {
                (yi * rr - yr * ri) / (r2 * (RAMP_RAD / 2.0).sin())
            } else {
                0.0
            };
            if !self.carrier {
                q = 0.0;
            }
            let h = if q >= 0.0 {
                -RAMP_RAD / 2.0
            } else {
                RAMP_RAD / 2.0
            };
            let (hc, hs) = (h.cos(), h.sin());
            self.ref_c.0 += ((yr * hc - yi * hs) - rr) * (1.0 / 125.0);
            self.ref_c.1 += ((yr * hs + yi * hc) - ri) * (1.0 / 125.0);
            self.coh
                .push((q * SYMBOL_SCALE).round().clamp(-32768.0, 32767.0) as i16);
            self.drain();
        }
    }

    pub(super) fn seen(&self, u: i64) -> bool {
        self.recent_utc.contains(&u)
    }

    pub(super) fn drain(&mut self) {
        // the coherent slicer adds time packets only; the frame counts and other packets stay the phase-step slicer's
        while let Some(p) = self.coh.pop() {
            if p.time.is_ok_and(|t| !self.seen(t.utc_sec)) {
                self.take(p);
            }
        }
        while let Some(p) = self.slicer.pop() {
            if p.time.is_ok_and(|t| self.seen(t.utc_sec)) {
                continue;
            }
            self.take(p);
        }
    }

    pub(super) fn add_log(
        &mut self,
        kind: u8,
        ok: bool,
        text: String,
        f: &[u8; FRAME_BYTES],
        start: f64,
    ) {
        let hex = f
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        self.log.push_front(FrameLog {
            stream_sec: start,
            kind,
            ok,
            text,
            hex,
        });
        self.log.truncate(LOG_MAX);
        self.table_due = true;
    }

    pub(super) fn take(&mut self, p: RxPacket) {
        // stream time of the first bit of the frame: the symbol of bit 0 is 964 symbols before the newest one
        let bit0_end = (p.end_idx as f64 - 963.0) / 500.0;
        match p.time {
            Ok(t) => {
                self.ok += 1;
                self.recent_utc[self.recent_pos] = t.utc_sec;
                self.recent_pos = (self.recent_pos + 1) % 4;
                let utc_start = t.utc_sec as f64 - STAMP_AFTER_FRAME_START;
                let start = bit0_end - 0.02 - FRONT_END_DELAY;
                // an 8-bit check byte lets about one in 256 damaged frames through: once the time is established a
                // packet that disagrees is kept apart until a second one confirms it
                let mut take = true;
                if self.have_pkt {
                    let agrees = |s0: f64, u0: f64| {
                        ((start - s0) - (utc_start - u0)).abs() < 2.0 && utc_start > u0
                    };
                    if agrees(self.pkt_stream, self.pkt_utc) {
                        self.agree += 1;
                        self.cand = None;
                    } else if self.agree < 2 {
                        self.agree = 0;
                    } else if self.cand.is_some_and(|(s, u)| agrees(s, u)) {
                        self.agree = 1;
                        self.cand = None;
                    } else {
                        self.cand = Some((start, utc_start));
                        take = false;
                    }
                }
                if take {
                    self.pkt = Some(t);
                    self.have_pkt = true;
                    self.pkt_stream = start;
                    self.pkt_utc = utc_start;
                    let text = format!("{} UTC, +{} h", utc_text(t.utc_sec), t.tz_hours);
                    self.add_log(0, true, text, &p.frame, start);
                    // the computer clock against the received time
                    let w0 = match self.clock {
                        ClockMode::None => None,
                        ClockMode::Computer => Some(self.wall_min_cur.min(self.wall_min_prev))
                            .filter(|m| m.is_finite()),
                        ClockMode::Origin(o) => Some(o),
                    };
                    if let Some(w0) = w0 {
                        let prop = haversine_km(self.rx_lat, self.rx_lon, TX_LAT, TX_LON) / PATH_C
                            * 1000.0;
                        let off = (w0 + start - utc_start) * 1000.0 - prop;
                        self.offset_ms = Some(off);
                        self.off_avg.push_back(off);
                        if self.off_avg.len() > 10 {
                            self.off_avg.pop_front();
                        }
                    }
                    let (y, mo, d, h, mi, s) = civil(t.local_sec);
                    let mut dec = Decode::new(
                        ID,
                        format!(
                            "{} UTC (Poland {y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}, UTC+{}){}{}",
                            utc_text(t.utc_sec),
                            t.tz_hours,
                            if t.leap_announce { ", leap second announced" } else { "" },
                            if t.dst_change_soon { ", time zone change soon" } else { "" }
                        ),
                    )
                    .field("utc", utc_text(t.utc_sec))
                    .field("local", format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}"))
                    .field("utc_offset_h", t.tz_hours)
                    .field("leap_second_announced", t.leap_announce)
                    .field("leap_second_subtract", t.leap_subtract)
                    .field("dst_change_soon", t.dst_change_soon)
                    .field("transmitter", tx_state_text(t.tx_state))
                    .field("confirmed", self.agree >= 1)
                    .field("sync_quality", format!("{:.2}", p.sync_quality))
                    .field("frame", self.log.front().map(|l| l.hex.clone()).unwrap_or_default());
                    if let Some(o) = self.offset_ms {
                        dec = dec.field("clock_offset_ms", format!("{o:+.1}"));
                    }
                    self.pending.push(dec);
                } else {
                    let text = format!(
                        "{} UTC: disagrees with the time already received",
                        utc_text(t.utc_sec)
                    );
                    self.add_log(3, false, text, &p.frame, start);
                }
            }
            Err(Status::BadCrc) => {
                self.bad += 1;
                self.add_log(1, false, "CRC failed".into(), &p.frame, bit0_end - 0.02);
            }
            Err(_) => {
                let text = format!("slot packet 0x{:02X} (not the time packet)", p.frame[2]);
                self.add_log(2, false, text, &p.frame, bit0_end - 0.02);
            }
        }
    }

    pub(super) fn measure_snr(&mut self) {
        // noise density from what is outside the channel filter; the carrier is what is left inside
        let bn = 2.0 * 1.026 * LP_HZ;
        let n0 = ((self.p_all - self.p_nar) / (RATE - bn)).max(1e-30);
        let c = (self.p_nar - n0 * bn).max(1e-30);
        self.level_db = 10.0 * c.log10();
        self.snr_db = (10.0 * (c / (n0 * BANDWIDTH_REF)).log10()).clamp(-50.0, 80.0);
        if !self.carrier && self.snr_db > 6.0 {
            self.carrier = true;
        } else if self.carrier && self.snr_db < 3.0 {
            self.carrier = false;
        }
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "eczas.frames".into(),
            title: "e-Czas frames (newest first)".into(),
            columns: ["Stream s", "Kind", "Text", "Frame"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .log
                .iter()
                .map(|l| {
                    vec![
                        format!("{:.2}", l.stream_sec),
                        ["time", "bad check", "other slot", "disagrees"][(l.kind as usize).min(3)]
                            .to_string(),
                        l.text.clone(),
                        l.hex.clone(),
                    ]
                })
                .collect(),
        }
    }
}

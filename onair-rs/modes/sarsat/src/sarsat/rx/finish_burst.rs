// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Burst finder: the input is averaged down to 128 kHz and cut into blocks of 4096 samples (32 ms); a Hann-windowed FFT of each
// block is searched for one line that stands out from the median bin (the 160 ms unmodulated preamble) and that was not already
// there a moment ago. A weaker line is found on the sum of the last 4 spectra, and near the carrier of a beacon heard before (its
// next burst is expected) a lower threshold applies. A burst runs at least 0.62 s from its first line. Its carrier is the median
// of the first lines; the burst is mixed to 0 Hz, averaged to 32 kHz and demodulated (`demod.rs`). Bursts that fail are kept and
// summed with the next bursts of the same beacon (repeat combining, 47.5 - 52.5 s apart); a message that needed more than one
// repaired bit is held until a later burst confirms its identification. Second-generation bursts are found by the SGB detector on
// a 153.6 kHz stream mixed from 406.050 MHz.

use super::*;

impl SarsatReceiver {
    pub fn new(mode: ModeId, rate: f64) -> Self {
        let win = (0..BLOCK)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / BLOCK as f64).cos()) as f32
            })
            .collect();
        SarsatReceiver {
            mode,
            front: Averager::new(rate, DET, 0.0),
            sgb_mix: Averager::new(rate, SGB_FS, OFFSET_HZ),
            sgb: SgbDetector::new(),
            sgb_on: rate >= 153_000.0,
            ring: vec![Complex32::default(); RING],
            n32: 0,
            win,
            fft: FftBox::new(BLOCK),
            buf: vec![Complex32::default(); BLOCK],
            bg: vec![0.0; BLOCK],
            warm: 0,
            active: false,
            miss: 0,
            dets: 0,
            false_bank: 0.0,
            bank_t: 0.0,
            false_limit: 1.0,
            false_skipped: 0,
            first_block_start: 0,
            last_det_end: 0,
            line_pow: Vec::new(),
            peaks: Vec::new(),
            peak_snr: -200.0,
            peak_level: -200.0,
            last_decode_sec: -1e9,
            kept: Vec::new(),
            held: Vec::new(),
            held_bursts: 0,
            expect: Vec::new(),
            combine_on: true,
            coherent_on: true,
            cost_per_bit: REPAIR_COST_PER_BIT,
            last4: Vec::new(),
            last4i: 0,
            last4n: 0,
            weak_burst: false,
            per_min: 47.5,
            per_max: 52.5,
            log: Vec::new(),
            blocks_ok: 0,
            blocks_bad: 0,
            bursts: 0,
            cfo_hz: 0.0,
            snr_db: 0.0,
            level_db: -200.0,
            table_dirty: false,
        }
    }

    pub(super) fn time_sec(&self) -> f64 {
        self.n32 as f64 / DET
    }

    /// The decoded log, newest first.
    pub fn log(&self) -> &[Entry] {
        &self.log
    }

    /// Repeat combining interval (seconds): tests use a shorter one.
    pub fn set_repeat_period(&mut self, min: f64, max: f64) {
        self.per_min = min.max(1.0);
        self.per_max = max.max(self.per_min);
    }

    pub(super) fn reset_state(&mut self) {
        self.front.reset();
        self.sgb_mix.reset();
        self.sgb.reset();
        self.n32 = 0;
        self.bg.fill(0.0);
        self.warm = 0;
        self.active = false;
        self.miss = 0;
        self.dets = 0;
        self.peaks.clear();
        self.line_pow.clear();
        self.last_decode_sec = -1e9;
        self.kept.clear();
        self.expect.clear();
        self.held.clear();
        self.last4.clear();
        self.last4i = 0;
        self.last4n = 0;
        self.weak_burst = false;
        self.false_bank = 0.0;
        self.bank_t = 0.0;
    }

    pub(super) fn corr(a: &[f32], b: &[f32]) -> f64 {
        let (mut ab, mut aa, mut bb) = (0.0f64, 0.0f64, 0.0f64);
        for (x, y) in a.iter().zip(b) {
            ab += *x as f64 * *y as f64;
            aa += *x as f64 * *x as f64;
            bb += *y as f64 * *y as f64;
        }
        if aa > 0.0 && bb > 0.0 {
            ab / (aa * bb).sqrt()
        } else {
            0.0
        }
    }

    /// A failed burst: summed with the kept bursts of the same beacon. Returns the bursts in the sum that decoded (0: kept).
    pub(super) fn combine(
        &mut self,
        t: f64,
        carrier: f64,
        mine: Vec<Vec<f32>>,
    ) -> (i32, Option<Beacon>) {
        let keep_for = 4.0 * self.per_max + 2.0;
        self.kept.retain(|k| t - k.t <= keep_for);
        let (pmin, pmax) = (self.per_min, self.per_max);
        let periodic =
            |dt: f64| (1..=4).any(|m| dt >= m as f64 * pmin - 0.5 && dt <= m as f64 * pmax + 0.5);
        let mut matched: Vec<usize> = (0..self.kept.len())
            .filter(|&i| {
                (self.kept[i].carrier - carrier).abs() <= 150.0 && periodic(t - self.kept[i].t)
            })
            .collect();
        matched.sort_by(|&a, &b| self.kept[b].t.total_cmp(&self.kept[a].t));
        matched.truncate(3);
        const MIN_CORR: f64 = 0.3;
        let mut bi = 0;
        let mut best_tot = -1.0;
        for (i, m_i) in mine.iter().enumerate() {
            let mut tot = 0.0;
            for &m in &matched {
                let best = self.kept[m]
                    .cands
                    .iter()
                    .map(|kc| Self::corr(m_i, kc))
                    .fold(0.0, f64::max);
                if best >= MIN_CORR {
                    tot += best;
                }
            }
            if tot > best_tot {
                best_tot = tot;
                bi = i;
            }
        }
        if !mine.is_empty() && !matched.is_empty() {
            let mut sum = mine[bi].clone();
            let mut used = Vec::new();
            for &m in &matched {
                let (bj, best) = self.kept[m]
                    .cands
                    .iter()
                    .enumerate()
                    .map(|(j, kc)| (j, Self::corr(&mine[bi], kc)))
                    .fold((0, -1.0), |a, b| if b.1 > a.1 { b } else { a });
                if best < MIN_CORR {
                    continue;
                }
                let o = &self.kept[m].cands[bj];
                for (k, v) in sum.iter_mut().enumerate() {
                    *v += o.get(k).copied().unwrap_or(0.0);
                }
                used.push(m);
                if let Some(b) = decode_combined(&sum, self.cost_per_bit) {
                    used.sort_unstable_by(|a, b| b.cmp(a));
                    let n = used.len() as i32 + 1;
                    for u in used {
                        self.kept.remove(u);
                    }
                    return (n, Some(b));
                }
            }
        }
        self.kept.push(Kept {
            t,
            carrier,
            cands: mine,
        });
        if self.kept.len() > 16 {
            self.kept.remove(0);
        }
        (0, None)
    }

    pub(super) fn report(&mut self, e: Entry, out: &mut RxOutput) {
        let b = &e.b;
        let mut summary = format!("Beacon {} {}", b.hex_id, b.beacon_type);
        if !b.country.is_empty() {
            summary += &format!(", {}", b.country);
        }
        if b.has_pos {
            summary += &format!(" at {:.4}, {:.4}", b.lat, b.lon);
        }
        let mut d = Decode::new(self.mode, summary)
            .field(
                "generation",
                if b.second {
                    "second (C/S T.018)"
                } else {
                    "first (C/S T.001)"
                },
            )
            .field("hex_id", &b.hex_id)
            .field("protocol", &b.proto_name)
            .field("type", &b.beacon_type)
            .field("country", format!("{} ({})", b.country, b.mid))
            .field("identification", &b.id_text);
        if !b.second {
            d = d
                .field(
                    "message",
                    if b.long_msg {
                        "long (144 bits)"
                    } else {
                        "short (112 bits)"
                    },
                )
                .field(
                    "bch2",
                    if !b.bch2_present {
                        "-"
                    } else if b.bch2_ok {
                        "good"
                    } else {
                        "failed"
                    },
                );
        }
        if b.has_pos {
            d = d
                .field("position", format!("{:.5}, {:.5}", b.lat, b.lon))
                .field("precision_deg", format!("{:.5}", b.pos_precision_deg))
                .at(b.lat, b.lon);
        }
        d = d
            .field("homing_121_5", b.homing)
            .field("self_test", b.self_test)
            .field("bits_repaired", b.corrected)
            .field("snr_db", format!("{:.1}", e.snr_db))
            .field("carrier_hz", format!("{:+.0}", e.cfo_hz));
        if e.combined > 0 {
            d = d.field("combined_bursts", e.combined);
        }
        if e.confirmed_by_repeat {
            d = d.field("confirmed_by_repeat", true);
        }
        if b.second {
            d = d.field("rotating_field", b.rot_id).field("rls", b.rls);
        }
        d = d.field("raw_hex", &b.raw_hex);
        if !b.fixed_bits.is_empty() {
            d = d.field("rx_hex", &b.rx_hex).field(
                "fixed_bits",
                b.fixed_bits
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(" "),
            );
        }
        out.decodes.push(d);
        self.log.insert(0, e);
        self.log.truncate(LOG_MAX);
        self.blocks_ok += 1;
        self.last_decode_sec = self.time_sec();
        self.table_dirty = true;
    }

    pub(super) fn finish_burst(&mut self, out: &mut RxOutput) {
        self.active = false;
        let weak = self.weak_burst;
        self.weak_burst = false;
        if self.dets >= 4 && (self.peak_snr >= 10.0 || weak) && !self.peaks.is_empty() {
            let mut plausible = self.last_det_end > self.first_block_start
                && (self.last_det_end - self.first_block_start) as f64 >= 0.30 * DET
                && self.line_pow.len() >= 8;
            if plausible {
                let mx = self.peaks.iter().copied().fold(f64::MIN, f64::max);
                let mn = self.peaks.iter().copied().fold(f64::MAX, f64::min);
                plausible = mx - mn <= 600.0;
            }
            if plausible {
                let mut pre = self.line_pow[..5].to_vec();
                let mut post = self.line_pow[5..].to_vec();
                let a = nth(&mut pre, 2);
                let k = post.len() / 2;
                let b = nth(&mut post, k);
                plausible = b <= 0.7 * a;
            }
            // CPU guard: a burst that does not look like a beacon is charged a fixed search time, paid back 0.08 s per second
            let now = self.time_sec();
            self.false_bank = (self.false_bank - 0.08 * (now - self.bank_t)).max(0.0);
            self.bank_t = now;
            if !plausible && self.false_bank > self.false_limit {
                self.false_skipped += 1;
                self.clear_burst();
                return;
            }
            let start = self.first_block_start.saturating_sub(8192);
            let from = if self.n32 > (RING - 4096) as u64 && start < self.n32 - (RING - 4096) as u64
            {
                self.n32 - (RING - 4096) as u64
            } else {
                start
            };
            let mut pk: Vec<f64> = self.peaks.iter().take(4).copied().collect();
            pk.sort_by(|a, b| a.total_cmp(b));
            let carrier = pk[pk.len() / 2];
            // mix the carrier to 0 and average 4:1 to 32 kHz
            let mut y = Vec::with_capacity(((self.n32 - from) / 4 + 1) as usize);
            {
                let w = -2.0 * std::f64::consts::PI * carrier / DET;
                let mut ph = 0.0f64;
                let mut acc = Complex32::default();
                for (j, i) in (from..self.n32).enumerate() {
                    let (s, c) = ph.sin_cos();
                    acc +=
                        self.ring[(i % RING as u64) as usize] * Complex32::new(c as f32, s as f32);
                    ph += w;
                    if ph.abs() > 1e4 {
                        ph %= 2.0 * std::f64::consts::PI;
                    }
                    if j & 3 == 3 {
                        y.push(acc * 0.25);
                        acc = Complex32::default();
                    }
                }
            }
            let mut sb = SoftBurst::default();
            let combine_on = self.combine_on;
            let mut got = demod_burst(
                &y,
                0.0,
                if combine_on { Some(&mut sb) } else { None },
                self.coherent_on,
                self.cost_per_bit,
            );
            let mut combined = 0;
            let t_burst = self.first_block_start as f64 / DET;
            let horizon = 4.0 * self.per_max + 2.0;
            if combine_on {
                self.expect
                    .retain(|e| !(t_burst - e.1 > horizon || (e.0 - carrier).abs() <= 60.0));
            }
            let had_soft = !sb.soft.is_empty();
            if got.is_some() && combine_on {
                self.kept
                    .retain(|k| !((k.carrier - carrier).abs() <= 150.0 && t_burst - k.t < horizon));
            } else if combine_on && had_soft {
                let mut mine = vec![std::mem::take(&mut sb.soft)];
                mine.append(&mut sb.alt);
                let (n, b) = self.combine(t_burst, carrier, mine);
                combined = n;
                got = b;
            }
            if combine_on && (got.is_some() || had_soft) {
                self.expect.push((carrier, t_burst));
                if self.expect.len() > 8 {
                    self.expect.remove(0);
                }
            }
            if got.is_some() || plausible || combined > 0 {
                self.bursts += 1;
            }
            // confirmation by repeat: a message that needed more than one repaired bit is held for a second burst
            let mut held = false;
            let mut confirmed = false;
            if let (Some(b), true) = (&got, self.coherent_on) {
                let sure = b.corrected == 0 || (b.corrected == 1 && (!b.long_msg || b.bch2_ok));
                self.held.retain(|q| t_burst - q.t <= horizon);
                if let Some(i) = self
                    .held
                    .iter()
                    .position(|q| q.hex_id == b.hex_id && (q.carrier - carrier).abs() <= 150.0)
                {
                    confirmed = true;
                    self.held.remove(i);
                } else if !sure {
                    self.held.push(Held {
                        t: t_burst,
                        carrier,
                        hex_id: b.hex_id.clone(),
                    });
                    if self.held.len() > 16 {
                        self.held.remove(0);
                    }
                    held = true;
                }
                if sure && !confirmed {
                    self.held.retain(|q| (q.carrier - carrier).abs() > 150.0);
                }
            }
            if got.is_some() && held {
                self.held_bursts += 1;
            }
            match got {
                Some(b) if !held => {
                    let e = Entry {
                        time_sec: self.time_sec(),
                        b,
                        snr_db: self.peak_snr,
                        level_db: self.peak_level,
                        cfo_hz: carrier as f32,
                        confirmed_by_repeat: confirmed,
                        combined,
                    };
                    self.report(e, out);
                }
                _ => {
                    if plausible {
                        self.blocks_bad += 1;
                    }
                }
            }
            if !plausible {
                self.false_bank += 0.3;
            }
            self.cfo_hz = carrier;
            self.snr_db = self.peak_snr;
        }
        self.clear_burst();
    }

    pub(super) fn clear_burst(&mut self) {
        self.peaks.clear();
        self.line_pow.clear();
        self.dets = 0;
        self.peak_snr = -200.0;
        self.peak_level = -200.0;
    }
}

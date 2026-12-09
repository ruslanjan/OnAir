// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Vdl4Rx {
    pub fn new() -> Vdl4Rx {
        // Gaussian, -3 dB at CHAN_F3: sigma_t = sqrt(ln 2) / (2 pi f3)
        let sg = (2f64.ln()).sqrt() / (2.0 * PI * CHAN_F3) * FS1;
        let mut taps = [0f32; FIR_LEN];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - FIR_HALF as f64;
            let v = (-0.5 * x * x / (sg * sg)).exp();
            *t = v as f32;
            sum += v;
        }
        taps.iter_mut().for_each(|t| *t /= sum as f32);
        let mut r = Vdl4Rx {
            center: DEFAULT_CENTER,
            offset: 0.0,
            want: europe(),
            ch: Vec::new(),
            taps,
            rebuild: true,
            samples: 0,
            held: Vec::new(),
            aircraft: HashMap::new(),
            reference: None,
            expiry: 600.0,
            next_table: 0,
            decodes: 0,
            last_good: -1e9,
            last_snr: 0.0,
        };
        r.setup();
        r
    }

    pub(super) fn setup(&mut self) {
        self.rebuild = false;
        let tuned = self.center + self.offset;
        self.ch = self
            .want
            .iter()
            .map(|&f| {
                let off = f - tuned;
                Chan::new(f, off, off.abs() < RATE * 0.45 - 12.5e3)
            })
            .collect();
        self.held.clear();
    }

    pub(super) fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    pub(super) fn run_chan(
        c: &mut Chan,
        idx: usize,
        taps: &[f32; FIR_LEN],
        x: &[Complex32],
        frames: &mut Vec<Frame>,
    ) {
        let mut y = std::mem::take(&mut c.buf);
        c.chz.process(x, &mut y);
        for &d in &y {
            c.hist[c.hpos] = d;
            c.hist[c.hpos + FIR_LEN] = d;
            c.hpos = (c.hpos + 1) % FIR_LEN;
            c.dec += 1;
            if c.dec < 2 {
                continue;
            }
            c.dec = 0;
            let h = &c.hist[c.hpos..c.hpos + FIR_LEN];
            let mut f = Complex32::default();
            for k in 0..FIR_LEN {
                f += h[k] * taps[k];
            }
            if !(f.re.is_finite() && f.im.is_finite()) {
                f = Complex32::default();
                c.hist = [Complex32::default(); 2 * FIR_LEN];
            }
            c.ch_pwr += (f.norm_sqr() - c.ch_pwr) * (1.0 / SYNC_SAMPLES as f32);
            Self::demod_sample(c, idx, f, frames);
            c.n_out += 1;
        }
        c.buf = y;
    }

    pub(super) fn demod_sample(c: &mut Chan, idx: usize, d: Complex32, frames: &mut Vec<Frame>) {
        let z = d * c.d8[c.d8pos].conj();
        c.d8[c.d8pos] = d;
        c.d8pos = (c.d8pos + 1) % OSR;
        let zs = z + c.z1 + c.z2;
        c.z2 = c.z1;
        c.z1 = z;
        c.line.push(if zs.re == 0.0 && zs.im == 0.0 {
            0.0
        } else {
            zs.im.atan2(zs.re)
        });
        c.z_sum += zs - c.zr[c.zr_pos];
        c.zr[c.zr_pos] = zs;
        c.zr_pos = (c.zr_pos + 1) % SYNC_SAMPLES;
        c.z_recalc += 1;
        if c.z_recalc >= 4096 || !(c.z_sum.re.is_finite() && c.z_sum.im.is_finite()) {
            c.z_recalc = 0;
            c.z_sum = c.zr.iter().sum();
        }
        let chp = c.ch_pwr;
        // the noise floor: the mean of the quiet stretches (slow, and only while the power is under twice it)
        if c.floor_n < 4096 {
            c.floor_n += 1;
            c.floor += (chp - c.floor) / c.floor_n as f32;
        } else {
            // over twice the floor is a burst: the floor only creeps up (15 % a second), whatever the burst's level
            if chp < c.floor {
                c.floor += 0.002 * (chp - c.floor);
            } else if chp < 2.0 * c.floor {
                c.floor += 0.0005 * (chp - c.floor);
            } else {
                c.floor *= 1.000_001;
            }
        }
        if !c.floor.is_finite() {
            c.floor = 0.0;
            c.floor_n = 0;
        }
        let n = c.line.len();
        while let Some(&(at, end, pwr)) = c.pending.front() {
            if n < at {
                break;
            }
            c.pending.pop_front();
            let snr = 10.0 * (pwr / c.floor.max(1e-12)).max(1e-6).log10();
            Self::decode_burst(c, idx, end, pwr, snr, frames);
        }
        // a burst that is waiting holds the hunt back, unless a stronger one starts (a channel's own burst can follow a neighbour's
        // that leaked through the filter)
        let busy = c.pending.iter().map(|p| p.2).fold(0.0f32, f32::max);
        c.cool += 1;
        if c.cool > 2 * OSR
            && n > (SYNC_BITS + 5) * OSR
            && (c.pending.is_empty() || chp > 4.0 * busy)
        {
            // 4 ramp ones then the 24 bit 0101 training sequence ending at the tail
            let th = if c.z_sum.re == 0.0 && c.z_sum.im == 0.0 {
                0.0
            } else {
                (c.z_sum.im as f64).atan2(c.z_sum.re as f64)
            };
            let mut err = 0;
            for j in 0..SYNC_BITS + 4 {
                if err > SYNC_ERR {
                    break;
                }
                let want = if j < SYNC_BITS {
                    SYNC_PATTERN[SYNC_BITS - 1 - j]
                } else {
                    1
                };
                let k = n - 1 - OSR * j;
                err += ((wrap_pi(c.line[k] as f64 - th) > 0.0) as u8 != want) as usize;
            }
            // squelch: noise alone must not start a lock
            if c.lock_left == 0 && err <= SYNC_ERR && chp > 2.5 * c.floor {
                c.lock_left = 5 * OSR;
                c.best_err = 99;
            }
        }
        if c.lock_left > 0 {
            if n > (SYNC_BITS + 5) * OSR {
                let th = if c.z_sum.re == 0.0 && c.z_sum.im == 0.0 {
                    0.0
                } else {
                    (c.z_sum.im as f64).atan2(c.z_sum.re as f64)
                };
                let mut err = 0;
                for j in 0..SYNC_BITS + 4 {
                    let want = if j < SYNC_BITS {
                        SYNC_PATTERN[SYNC_BITS - 1 - j]
                    } else {
                        1
                    };
                    err += ((wrap_pi(c.line[n - 1 - OSR * j] as f64 - th) > 0.0) as u8 != want)
                        as usize;
                }
                if err < c.best_err {
                    c.best_err = err;
                    c.best_n = n - 1;
                    c.lock_pwr = chp;
                }
            }
            c.lock_left -= 1;
            if c.lock_left == 0 {
                if c.pending.len() < 8 {
                    c.pending
                        .push_back((n + OSR + OSR * BURST_BITS, c.best_n, c.lock_pwr));
                }
                c.cool = 0;
            }
        }
        if c.line.len() > LINE_MAX {
            // trim the history, keep what a pending burst needs (the refinement looks back over the ramp, 6 bits before the fit)
            let keep = OSR * (SYNC_BITS + RAMP_BITS + 8);
            let oldest = c
                .pending
                .front()
                .map(|p| p.1)
                .or((c.lock_left > 0).then_some(c.best_n));
            let cut = match oldest {
                Some(e) => (c.line.len() / 2).min(e.saturating_sub(keep)),
                None => c.line.len().saturating_sub(keep + 5 * OSR),
            };
            if cut > 0 {
                c.line.drain(..cut);
                c.line_base += cut as u64;
                c.best_n = c.best_n.saturating_sub(cut);
                for p in c.pending.iter_mut() {
                    p.0 -= cut;
                    p.1 -= cut;
                }
            }
        }
    }

    pub(super) fn decode_burst(
        c: &mut Chan,
        idx: usize,
        sync_end: usize,
        pwr: f32,
        snr: f32,
        frames: &mut Vec<Frame>,
    ) {
        let mut burst: Vec<u8> = vec![1; RAMP_BITS];
        burst.extend_from_slice(&SYNC_PATTERN);
        // where the training sequence ends, to the sample, within 6 bits either side of the hunter's fit
        let (mut centre, mut thr, mut best) = (sync_end, 0.0, f64::MIN);
        let lo = sync_end
            .saturating_sub(6 * OSR)
            .max(OSR * (SYNC_BITS + RAMP_BITS));
        let hi = (sync_end + 6 * OSR).min(c.line.len().saturating_sub(1 + OSR));
        for e in lo..=hi {
            let (mut cr, mut ci) = (0.0, 0.0);
            for j in 0..SYNC_BITS {
                let a = c.line[e - OSR * j] as f64;
                cr += a.cos();
                ci += a.sin();
            }
            let th = ci.atan2(cr);
            let mut score = 0.0;
            for j in 0..SYNC_BITS {
                let v = wrap_pi(c.line[e - OSR * j] as f64 - th);
                score += if SYNC_PATTERN[SYNC_BITS - 1 - j] != 0 {
                    v
                } else {
                    -v
                };
            }
            for j in 0..RAMP_BITS {
                score += wrap_pi(c.line[e - OSR * (SYNC_BITS + j)] as f64 - th);
            }
            if score > best {
                best = score;
                centre = e;
                thr = th;
            }
        }
        let mut k = centre + OSR;
        while k < c.line.len() && burst.len() < DATA_START_BIT + BURST_BITS {
            burst.push((wrap_pi(c.line[k] as f64 - thr) > 0.0) as u8);
            k += OSR;
        }
        let data = nrzi_decode(&burst[DATA_START_BIT..]);
        let level = 10.0 * pwr.max(1e-12).log10();
        let t = (c.line_base + centre as u64) as f64 / (BIT_RATE * OSR as f64);
        for fr in hdlc_frames(&data) {
            // the shortest burst: the 45 header bits, the FCS
            if fr.len() >= 8 && fcs_ok(&fr) {
                c.good += 1;
                frames.push(Frame {
                    t,
                    ch: idx,
                    snr,
                    level,
                    cfo: thr * BIT_RATE / (2.0 * PI),
                    bytes: fr,
                });
            } else {
                c.bad += 1;
            }
        }
        c.bursts += 1;
        c.level_db = level;
        c.last_heard = t;
    }

    pub(super) fn handle(&mut self, f: Frame, out: &mut RxOutput) {
        let Some(b) = parse_burst(&f.bytes[..f.bytes.len() - 2]) else {
            return;
        };
        let freq = self.ch[f.ch].freq;
        let addr = b.src & 0xFFFFFF;
        let typ = b.src_type();
        self.last_good = f.t;
        self.last_snr = f.snr;
        let mut d = Decode::new(super::super::ID, "")
            .field("freq_mhz", format!("{:.3}", freq / 1e6))
            .field("src", format!("{addr:06X}"))
            .field("src_type", addr_type_name(typ))
            .field(
                "burst",
                if b.autonomous {
                    "autonomous"
                } else {
                    "directed"
                },
            )
            .field("msg", msg_id_name(b.msg_id))
            .field("msg_id", b.msg_id.to_string())
            .field("burst_id", b.burst_id.to_string())
            .field("level_db", format!("{:.1}", f.level))
            .field("snr_db", format!("{:.1}", f.snr))
            .field("cfo_hz", format!("{:.0}", f.cfo))
            .field("time_s", format!("{:.4}", f.t));
        let summary;
        if b.msg_id == 1
            && let Some(s) = parse_sync_info(&b.info)
        {
            let pos = self.position(addr, typ, freq, &s, f.t, f.level);
            let mut sm = format!("SYNC {addr:06X} ({})", addr_type_name(typ));
            if let Some(a) = s.alt_ft {
                d = d.field("alt_ft", a.to_string());
                sm += &format!(" {a} ft");
            }
            d = d.field("cpr", if s.odd { "odd" } else { "even" });
            if let Some((la, lo, how)) = pos {
                d = d.field("pos_kind", how).at(la, lo);
                sm += &format!(" {la:.4} {lo:.4}");
            }
            summary = sm;
        } else if b.msg_id == 3 && !b.info.is_empty() {
            let text: String = b
                .info
                .iter()
                .skip(2)
                .filter(|&&c| (32..127).contains(&c))
                .map(|&c| c as char)
                .collect();
            d = d.field("user_hex", crate::common::hex(&b.info));
            if !text.is_empty() {
                d = d.field("user_text", text.clone());
            }
            summary = if text.is_empty() {
                format!(
                    "DLS {addr:06X} {}",
                    crate::common::hex(&b.info[..b.info.len().min(12)])
                )
            } else {
                format!("DLS {addr:06X} \"{text}\"")
            };
            self.touch(addr, typ, freq, f.t, f.level);
        } else {
            summary = format!(
                "{} {addr:06X} {} octets",
                msg_id_name(b.msg_id),
                b.info.len()
            );
            self.touch(addr, typ, freq, f.t, f.level);
        }
        d.summary = summary;
        self.decodes += 1;
        out.decodes.push(d);
    }

    pub(super) fn touch(
        &mut self,
        addr: u32,
        typ: u32,
        freq: f64,
        t: f64,
        level: f32,
    ) -> Option<&mut Aircraft> {
        if !self.aircraft.contains_key(&addr) && self.aircraft.len() >= MAX_AIRCRAFT {
            return None;
        }
        let a = self.aircraft.entry(addr).or_insert_with(|| Aircraft {
            addr,
            ..Aircraft::default()
        });
        a.src_type = typ;
        a.freq = freq;
        a.msgs += 1;
        a.last = t;
        a.level = level;
        Some(a)
    }

    /// A position from a sync burst: global from an even and an odd report of the last 10 s, else local near the aircraft's last
    /// position (30 min) or the reference; checked against the last position for an impossible speed.
    pub(super) fn position(
        &mut self,
        addr: u32,
        typ: u32,
        freq: f64,
        s: &SyncInfo,
        t: f64,
        level: f32,
    ) -> Option<(f64, f64, &'static str)> {
        let reference = self.reference;
        let a = self.touch(addr, typ, freq, t, level)?;
        if s.alt_ft.is_some() {
            a.alt_ft = s.alt_ft;
        }
        a.cpr[s.odd as usize] = Some((s.lat_c, s.lon_c, t));
        let other = a.cpr[!s.odd as usize].filter(|o| t - o.2 <= 10.0);
        let mut got = None;
        if let Some(o) = other {
            let (e, od) = if s.odd {
                (o, (s.lat_c, s.lon_c, t))
            } else {
                ((s.lat_c, s.lon_c, t), o)
            };
            got = cpr_decode_global(e.0, e.1, od.0, od.1, s.odd)
                .map(|p| (p.0, p.1, "VDL4 sync CPR (global)"));
        }
        if got.is_none() {
            let near = a
                .pos
                .filter(|p| t - p.2 <= 1800.0)
                .map(|p| (p.0, p.1))
                .or(reference);
            if let Some((rl, ro)) = near {
                got = cpr_decode_local(s.lat_c, s.lon_c, s.odd, rl, ro)
                    .filter(|p| dist_nm(rl, ro, p.0, p.1) < 300.0)
                    .map(|p| (p.0, p.1, "VDL4 sync CPR (local)"));
            }
        }
        let (la, lo, how) = got?;
        if let Some((pl, po, pt)) = a.pos
            && !pos_plausible(pl, po, pt, la, lo, t)
        {
            // two bad decodes in a row are taken as a jump of the aircraft (or of the first fix)
            a.rejects += 1;
            if a.rejects < 3 {
                return None;
            }
        }
        a.rejects = 0;
        a.pos = Some((la, lo, t));
        Some((la, lo, how))
    }

    /// Frames are held for 0.1 s: a burst a neighbouring channel also decodes counts once, on the channel where it is strongest.
    pub(super) fn flush(&mut self, now: f64, all: bool, out: &mut RxOutput) {
        self.held
            .sort_by(|a, b| a.t.total_cmp(&b.t).then(a.ch.cmp(&b.ch)));
        let mut keep = Vec::new();
        let held = std::mem::take(&mut self.held);
        let mut done = vec![false; held.len()];
        for i in 0..held.len() {
            if done[i] {
                continue;
            }
            if !all && now - held[i].t < 0.1 {
                continue;
            }
            // the copies: the same octets within 0.1 s
            let mut best = i;
            for j in i + 1..held.len() {
                if !done[j] && held[j].bytes == held[i].bytes && (held[j].t - held[i].t).abs() < 0.1
                {
                    done[j] = true;
                    if held[j].level > held[best].level {
                        best = j;
                    }
                }
            }
            done[i] = true;
            keep.push(best);
        }
        let mut rest = Vec::new();
        let mut emit = Vec::new();
        for (i, f) in held.into_iter().enumerate() {
            if keep.contains(&i) {
                emit.push(f);
            } else if !done[i] {
                rest.push(f);
            }
        }
        for f in emit {
            self.handle(f, out);
        }
        self.held = rest;
    }
}

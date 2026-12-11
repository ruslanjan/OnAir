// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Slot {
    pub(super) fn s(&self, t: f64) -> f64 {
        let t = t.max(0.0);
        let i = t.floor() as u64;
        let f = t - i as f64;
        let a = self.cs[(i as usize) & (CS - 1)];
        let b = self.cs[(i as usize + 1) & (CS - 1)];
        a + (b - a) * f
    }
}

impl DcsReceiver {
    pub fn new(mode: ModeId, rate: f64, name: &'static str) -> Self {
        let n = 1usize << ((rate / 100.0).max(1.0).log2().round() as i32).clamp(8, 14);
        let m = ((0.08 * rate / n as f64).round() as u32).max(1);
        DcsReceiver {
            mode,
            rate,
            name,
            n,
            m,
            frames: 0,
            fft: FftBox::new(n),
            win: (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
                .collect(),
            fr: vec![Complex32::default(); n],
            fill: 0,
            acc: vec![0.0; n],
            bin_hz: rate / n as f64,
            cands: Vec::new(),
            black: Vec::new(),
            slots: Vec::new(),
            plats: Vec::new(),
            ok_n: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(60.0),
            bad_n: 0,
            carriers_seen: 0,
            n_in: 0,
            time_sec: 0.0,
            noise_db: -200.0,
            centre: 0.0,
            plan_set: -1,
            thr_db: 11.0,
            last_text: String::new(),
            dirty: false,
        }
    }

    pub(super) fn plan(&self) -> Plan {
        match self.plan_set {
            0 => Plan::Goes,
            1 => Plan::Meteosat,
            _ => proto::plan_for_centre(self.centre),
        }
    }

    pub(super) fn reset_state(&mut self) {
        self.slots.clear();
        self.cands.clear();
        self.black.clear();
        self.fill = 0;
        self.frames = 0;
        self.acc.fill(0.0);
    }

    // ---------------------------------------------------------------- scanner
    pub(super) fn spectrum_done(&mut self) {
        let n = self.n;
        let p: Vec<f64> = {
            let mut p = vec![0.0; n];
            for k in 0..n {
                p[(k + n / 2) % n] = self.acc[k] / self.m as f64;
            }
            p
        };
        self.acc.fill(0.0);
        let (step, half) = (16usize, 64usize);
        let mut fl = Vec::new();
        let mut c = 0;
        while c < n + step {
            let lo = c.saturating_sub(half);
            let hi = (c + half).min(n - 1);
            let mut w: Vec<f32> = if lo <= hi {
                p[lo..=hi].iter().map(|&v| v as f32).collect()
            } else {
                Vec::new()
            };
            if w.is_empty() {
                fl.push(1e-30);
            } else {
                let k = w.len() * 3 / 10;
                fl.push((nth(&mut w, k) as f64).max(1e-30));
            }
            c += step;
        }
        let floorv: Vec<f64> = (0..n)
            .map(|i| {
                let c = i / step;
                let f = (i - c * step) as f64 / step as f64;
                fl[c] * (1.0 - f) + fl[(c + 1).min(fl.len() - 1)] * f
            })
            .collect();
        {
            let mut fs: Vec<f32> = floorv.iter().map(|&v| v as f32).collect();
            let k = fs.len() / 2;
            let med = nth(&mut fs, k) as f64;
            self.noise_db = (10.0 * (med / (n as f64 * n as f64 * 0.375) + 1e-30).log10()) as f32;
        }
        let thr = 10f64.powf(self.thr_db / 10.0);
        let mut found: Vec<Cand> = Vec::new();
        for i in 4..n - 4 {
            if i.abs_diff(n / 2) <= 1 {
                continue;
            }
            let v = p[i];
            if !(v >= thr * floorv[i]) || !v.is_finite() {
                continue;
            }
            if (i - 4..=i + 4).any(|j| p[j] > v) || p[i - 1] == v {
                continue;
            }
            let d = parabolic(p[i - 1], v, p[i + 1], 0.5);
            found.push(Cand {
                f: ((i as f64 - (n / 2) as f64) + d) * self.bin_hz,
                seen: 1,
                snr: 10.0 * ((p[i - 1] + v + p[i + 1]) / (3.0 * floorv[i])).log10(),
            });
        }
        let keep: Vec<Cand> = found
            .iter()
            .enumerate()
            .filter(|(i, f)| {
                !found
                    .iter()
                    .enumerate()
                    .any(|(j, g)| j != *i && (g.f - f.f).abs() < 1100.0 && g.snr > f.snr + 4.0)
            })
            .map(|(_, f)| f.clone())
            .collect();
        let mut next = Vec::new();
        for f in keep {
            let mut c = f.clone();
            if let Some(o) = self.cands.iter().find(|o| (o.f - f.f).abs() < 200.0) {
                c.seen = o.seen + 1;
            }
            next.push(c);
            for s in &mut self.slots {
                if (s.freq - f.f).abs() < 400.0 {
                    s.last_seen = self.time_sec;
                    s.snr = f.snr as f32;
                }
            }
        }
        self.cands = next;
        let now = self.time_sec;
        self.black.retain(|b| b.1 >= now);
        let cands = self.cands.clone();
        for c in cands.iter().filter(|c| c.seen >= 3) {
            let have = self.slots.len() >= MAX_SLOTS
                || self.slots.iter().any(|s| (s.freq - c.f).abs() < 400.0)
                || self.black.iter().any(|b| (b.0 - c.f).abs() < 400.0)
                || self
                    .slots
                    .iter()
                    .any(|s| (s.freq - c.f).abs() < 3600.0 && s.snr as f64 > c.snr + 4.0);
            if !have {
                self.spawn(c.f, c.snr as f32);
            }
        }
    }

    pub(super) fn spawn(&mut self, f: f64, snr: f32) {
        let ds = (self.rate / SLOT_RATE).round().max(1.0);
        let rs = self.rate / ds;
        let w = -2.0 * PI * f / self.rate;
        let mut tr = vec![vec![Track::default(); PHASES]; NHYP];
        for (h, row) in tr.iter_mut().enumerate() {
            let p = rs / HYPS[h].0 as f64;
            for (k, t) in row.iter_mut().enumerate() {
                t.t_prev = p * k as f64 / PHASES as f64;
                t.t_next = t.t_prev + p;
                t.ne = -1;
            }
        }
        self.slots.push(Slot {
            freq: f,
            ph: Complex32::new(1.0, 0.0),
            rot: Complex32::new(w.cos() as f32, w.sin() as f32),
            renorm: 0,
            cic: Cic4::new(ds as u32),
            rs,
            theta: 0.0,
            integ: 0.0,
            mavg: Complex32::default(),
            acq_left: (0.2 * rs) as u32,
            acq_sum: Complex32::default(),
            boxv: [Complex32::default(); 16],
            box_sum: Complex32::default(),
            w_hist: [Complex32::default(); 16],
            box_n: 0,
            reff: 0.0,
            lost_run: 0,
            ns: 0,
            cs: vec![0.0; CS],
            tr,
            state: 0,
            lock_hyp: 0,
            lock_tr: 0,
            pol: 0,
            bps: 0,
            man: true,
            bits: Vec::new(),
            snr,
            last_seen: self.time_sec,
            born: self.time_sec,
            pending: 0,
            addr_word: 0,
            addr_fixed: 0,
        });
        self.carriers_seen += 1;
    }

    // ---------------------------------------------------------------- slots
    pub(super) fn finish(&mut self, si: usize, ended: bool, out: &mut RxOutput) {
        let plan = self.plan();
        let s = &mut self.slots[si];
        let rel = s.freq + s.integ * s.rs / (2.0 * PI);
        let mut m = DcsMessage {
            address: s.addr_word,
            address_fixed: s.addr_fixed,
            bps: s.bps,
            manchester: s.man,
            freq_hz: if self.centre > 0.0 {
                self.centre + rel
            } else {
                rel
            },
            channel: if self.centre > 0.0 {
                proto::channel_of(self.centre + rel, plan)
            } else {
                0
            },
            snr_db: s.snr,
            ..DcsMessage::default()
        };
        let rest = &s.bits[s.bits.len().min(31)..];
        let ok = proto::parse_body(rest, s.bps >= 300, &mut m);
        let chars = m.raw.len();
        let good = ok && (m.eot || chars >= 4) && m.parity_errors * 4 <= chars + 1;
        s.state = 0;
        s.bits.clear();
        s.born = self.time_sec;
        reset_tracks(s);
        if !good {
            self.bad_n += 1;
            return;
        }
        m.eot = m.eot || ended;
        self.ok_n += 1;
        let addr = proto::address_hex(m.address);
        let one_line: String = m.text.replace('\n', " ").trim().to_string();
        self.last_text = format!("{}: {addr} {} bit/s", self.name, m.bps);
        let chan = if m.channel > 0 {
            format!(" {} ch {}", proto::plan_name(plan), m.channel)
        } else {
            String::new()
        };
        out.decodes.push(
            Decode::new(
                self.mode,
                format!(
                    "{addr}{chan} {} bit/s: {}",
                    m.bps,
                    one_line.chars().take(120).collect::<String>()
                ),
            )
            .field("address", &addr)
            .field("address_bits_fixed", m.address_fixed)
            .field("channel", m.channel)
            .field("plan", proto::plan_name(plan))
            .field("freq_hz", format!("{:.0}", m.freq_hz))
            .field("bps", m.bps)
            .field("coding", if m.manchester { "Manchester" } else { "NRZ" })
            .field("snr_db", format!("{:.1}", m.snr_db))
            .field(
                "flags",
                if m.flags >= 0 {
                    format!("{:02X}", m.flags)
                } else {
                    "-".into()
                },
            )
            .field(
                "format",
                if m.format == 1 {
                    "pseudo-binary"
                } else {
                    "ASCII"
                },
            )
            .field("eot", m.eot)
            .field("parity_errors", m.parity_errors)
            .field("text", &one_line)
            .field("fields", m.fields.join("; ")),
        );
        match self.plats.iter().position(|p| p.address == m.address) {
            Some(i) => {
                let p = self.plats.remove(i);
                self.plats.insert(0, p);
            }
            None => self.plats.insert(
                0,
                Platform {
                    address: m.address,
                    count: 0,
                    channel: 0,
                    bps: 0,
                    snr_db: 0.0,
                    last_sec: 0.0,
                    last: String::new(),
                },
            ),
        }
        let p = &mut self.plats[0];
        p.count += 1;
        p.channel = m.channel;
        p.bps = m.bps;
        p.snr_db = m.snr_db;
        p.last_sec = self.time_sec;
        p.last = one_line.chars().take(80).collect();
        self.plats.truncate(PLAT_MAX);
        self.dirty = true;
    }

    pub(super) fn baseband(&mut self, si: usize, z: Complex32, out: &mut RxOutput) {
        let s = &mut self.slots[si];
        if s.acq_left > 0 {
            let k = (s.box_n & 15) as usize;
            s.box_sum += z - s.boxv[k];
            s.boxv[k] = z;
            let w = s.box_sum;
            if s.box_n >= 32 {
                s.acq_sum += w * s.w_hist[k].conj();
            }
            s.w_hist[k] = w;
            s.box_n += 1;
            s.acq_left -= 1;
            if s.acq_left == 0 {
                s.integ = s.acq_sum.arg() as f64 / 16.0;
                s.theta = z.arg() as f64;
                s.mavg = Complex32::new(z.norm(), 0.0);
            }
            s.ns += 1;
            s.cs[s.ns as usize & (CS - 1)] = s.cs[(s.ns - 1) as usize & (CS - 1)];
            return;
        }
        let u = z * Complex32::new(s.theta.cos() as f32, -s.theta.sin() as f32);
        let k60 = (PI / 3.0) as f32;
        let back = if u.im >= 0.0 {
            Complex32::new(k60.cos(), -k60.sin())
        } else {
            Complex32::new(k60.cos(), k60.sin())
        };
        let rr = u * back;
        s.mavg += (rr - s.mavg) * 0.02;
        let err = (s.mavg.im as f64).atan2(s.mavg.re as f64);
        let wn = 2.0 * PI * 5.0 / s.rs;
        let (kp, ki) = (2.0 * 0.9 * wn, wn * wn);
        s.integ += ki * err;
        s.theta += s.integ + kp * err;
        if s.theta > PI {
            s.theta -= 2.0 * PI;
        } else if s.theta < -PI {
            s.theta += 2.0 * PI;
        }
        if !s.theta.is_finite() || !s.integ.is_finite() {
            s.theta = 0.0;
            s.integ = 0.0;
            s.mavg = Complex32::default();
        }
        let mag = s.mavg.norm();
        s.reff = mag.max(s.reff * 0.99999);
        let dd = u.im as f64 / (mag as f64 + 1e-6);
        let dcl = if dd.is_finite() {
            dd.clamp(-4.0, 4.0)
        } else {
            0.0
        };
        s.cs[(s.ns + 1) as usize & (CS - 1)] = s.cs[s.ns as usize & (CS - 1)] + dcl;
        s.ns += 1;
        s.lost_run = if mag < 0.3 * s.reff {
            s.lost_run + 1
        } else {
            0
        };
        let now = s.ns as f64;
        let mut finished: Option<bool> = None;
        'hyp: for h in 0..NHYP {
            if s.state == 2 && h != s.lock_hyp {
                continue;
            }
            let p = s.rs / HYPS[h].0 as f64;
            let o = (p / 16.0).max(1.0);
            let man = HYPS[h].1;
            for k in 0..PHASES {
                if s.state == 2 && k != s.lock_tr {
                    continue;
                }
                let mut guard = 0;
                while now >= s.tr[h][k].t_next + o + 1.0 && guard < 64 {
                    guard += 1;
                    let metric = |s: &Slot, a0: f64, b0: f64| {
                        if man {
                            let mid = 0.5 * (a0 + b0);
                            (s.s(mid) - s.s(a0)) - (s.s(b0) - s.s(mid))
                        } else {
                            s.s(b0) - s.s(a0)
                        }
                    };
                    let (tp, tn) = (s.tr[h][k].t_prev, s.tr[h][k].t_next);
                    let mm = metric(s, tp, tn);
                    let bit = mm > 0.0;
                    if s.tr[h][k].cand && s.tr[h][k].bits.len() < 31 {
                        s.tr[h][k].strength += mm.abs();
                    }
                    if s.state == 2 || s.tr[h][k].cand {
                        let me = metric(s, tp - o, tn - o).abs();
                        let ml = metric(s, tp + o, tn + o).abs();
                        let e = (ml - me) / (ml + me + 1e-9);
                        let t = &mut s.tr[h][k];
                        t.t_prev = tn;
                        t.t_next = tn + p + 0.03 * e * o;
                    } else {
                        let t = &mut s.tr[h][k];
                        t.t_prev = tn;
                        t.t_next += p;
                    }
                    if s.state == 2 {
                        if let Some(end) = locked_bit(s, bit) {
                            finished = Some(end);
                            break 'hyp;
                        }
                    } else {
                        bit_decided(s, h, k, bit);
                        if s.state == 2 {
                            break 'hyp;
                        }
                    }
                }
            }
        }
        if finished.is_none() && s.state == 2 && s.lost_run as f64 > 0.4 * s.rs {
            finished = Some(false);
        }
        if let Some(end) = finished {
            self.finish(si, end, out);
        }
    }

    pub(super) fn process_slots(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for si in 0..self.slots.len() {
            for &v in x {
                let s = &mut self.slots[si];
                let y = v * s.ph;
                s.ph *= s.rot;
                s.renorm += 1;
                if s.renorm >= 2048 {
                    s.renorm = 0;
                    s.ph /= s.ph.norm();
                }
                if let Some(z) = s.cic.push(y) {
                    self.baseband(si, z, out);
                }
            }
        }
        let now = self.time_sec;
        let mut black = Vec::new();
        self.slots.retain(|s| {
            if s.state == 2 {
                return true;
            }
            if now - s.last_seen > 2.0 {
                return false;
            }
            if now - s.born > 25.0 {
                black.push((s.freq, now + 40.0));
                return false;
            }
            true
        });
        self.black.extend(black);
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Pactor1Receiver {
    pub fn new() -> Self {
        Pactor1Receiver {
            usb: UsbFront::new(),
            aud: Vec::new(),
            fft: FftPlanner::new().plan_fft_forward(FFT_N),
            ring: vec![0.0; RING_N],
            win: (0..FFT_N)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / FFT_N as f64).cos())
                .collect(),
            na: 0,
            level: -200.0,
            locked: false,
            lock_low: 0.0,
            cand_low: 0.0,
            cand_cnt: 0,
            last_activity: 0,
            last_snr: 0.0,
            oh: Cd::new(1.0, 0.0),
            ol: Cd::new(1.0, 0.0),
            wh: Cd::new(1.0, 0.0),
            wl: Cd::new(1.0, 0.0),
            zh: Cd::default(),
            zl: Cd::default(),
            hist_h: [Cd::default(); 4],
            hist_l: [Cd::default(); 4],
            hist_n: 0,
            floor_e: 1.0,
            collect: None,
            on: false,
            burst_start: 0,
            last_on: 0,
            off_cnt: 0,
            r0: 0,
            ph: Vec::new(),
            pl: Vec::new(),
            frames: Vec::new(),
            stations: Vec::new(),
            ok_pk: 0,
            bad_pk: 0,
            cs_count: 0,
            mem_saves: 0,
            repeats: 0,
            changeovers: 0,
            connects: 0,
            fec_mode: false,
            sender: 1,
            last_text_sender: 0,
            last_frame_sec: -1e9,
            have_last: false,
            last_key: Vec::new(),
            last_pkt_time: -1e9,
            cs_since_last: true,
            no_cs_run: 0,
            bad_soft: Vec::new(),
            bad_time: -1e9,
            out_decodes: Vec::new(),
            out_text: String::new(),
            changed: false,
        }
    }

    pub(super) fn time_of(s: i64) -> f64 {
        s as f64 / FS
    }

    pub(super) fn audio(&mut self, x: &[f32]) {
        for &v in x {
            self.ring[(self.na & MASK) as usize] = v;
            self.na += 1;
            if self.locked {
                self.env_sample(v, self.na - 1);
            }
            if self.na >= FFT_N as i64 && self.na % FFT_HOP == 0 {
                self.pair_search();
            }
        }
    }

    // ------------------------------------------------------------ the tone pair
    pub(super) fn pair_search(&mut self) {
        let mut a: Vec<Cd> = (0..FFT_N)
            .map(|i| {
                Cd::new(
                    self.ring[((self.na - FFT_N as i64 + i as i64) & MASK) as usize] as f64
                        * self.win[i],
                    0.0,
                )
            })
            .collect();
        self.fft.process(&mut a);
        let nb = FFT_N / 2;
        let p: Vec<f64> = a[..nb].iter().map(|v| v.norm_sqr()).collect();
        let mut tmp = p[154..1690].to_vec();
        let mid = tmp.len() / 2;
        tmp.select_nth_unstable_by(mid, |x, y| x.total_cmp(y));
        let med = tmp[mid] + 1e-18;
        let bin = FS / FFT_N as f64;
        let dk = (200.0 / bin).round() as usize;
        let mut best = 0.0;
        let (mut bk, mut bk2) = (0usize, 0usize);
        let mut found = false;
        for k in 77..1843 {
            if p[k] < p[k - 1] || p[k] < p[k + 1] || p[k] < 40.0 * med {
                continue;
            }
            let mut k2 = 0;
            let mut p2 = 0.0;
            for j in k + dk - 3..=k + dk + 3 {
                if j >= nb - 1 {
                    break;
                }
                if p[j] >= p[j - 1] && p[j] >= p[j + 1] && p[j] > p2 {
                    p2 = p[j];
                    k2 = j;
                }
            }
            if k2 == 0 || p2 < 40.0 * med {
                continue;
            }
            let sc = p[k].min(p2);
            if sc > best {
                best = sc;
                bk = k;
                bk2 = k2;
                found = true;
            }
        }
        if !found {
            self.cand_cnt = 0;
            if self.locked && self.na - self.last_activity > 8 * FS as i64 && !self.on {
                self.locked = false;
            }
            return;
        }
        let refine = |k: usize| {
            let l0 = (p[k - 1] + 1e-18).ln();
            let l1 = (p[k] + 1e-18).ln();
            let l2 = (p[k + 1] + 1e-18).ln();
            let den = l0 - 2.0 * l1 + l2;
            let d = if den < -1e-9 {
                0.5 * (l0 - l2) / den
            } else {
                0.0
            };
            (k as f64 + d.clamp(-0.5, 0.5)) * bin
        };
        let low = 0.5 * (refine(bk) + refine(bk2)) - 100.0;
        if self.cand_cnt > 0 && (low - self.cand_low).abs() < 6.0 {
            self.cand_cnt += 1;
            self.cand_low = 0.5 * (self.cand_low + low);
        } else {
            self.cand_cnt = 1;
            self.cand_low = low;
        }
        self.last_activity = self.last_activity.max(self.na);
        let sig2 = med / 0.69 / (FFT_N as f64 * 0.375);
        if self.cand_cnt >= 2
            && (!self.locked
                || ((self.cand_low - self.lock_low).abs() > 8.0 && self.cand_cnt >= 3 && !self.on))
        {
            self.lock_pair(self.cand_low, 64.0 * sig2);
        }
        self.last_snr = (10.0 * (best / med).max(1.0).log10()).min(40.0) as f32;
    }

    pub(super) fn reset_env(&mut self, low: f64, start: i64) {
        self.oh = Cd::from_polar(1.0, -2.0 * PI * (low + 200.0) * start as f64 / FS);
        self.ol = Cd::from_polar(1.0, -2.0 * PI * low * start as f64 / FS);
        self.zh = Cd::default();
        self.zl = Cd::default();
        self.hist_n = 0;
    }

    pub(super) fn lock_pair(&mut self, low: f64, noise_e: f64) {
        self.locked = true;
        self.lock_low = low;
        self.floor_e = noise_e.max(1e-12);
        self.wl = Cd::from_polar(1.0, -2.0 * PI * low / FS);
        self.wh = Cd::from_polar(1.0, -2.0 * PI * (low + 200.0) / FS);
        let start = ((self.na - 4 * FS as i64).max(0) / HOP) * HOP;
        self.on = false;
        self.off_cnt = 0;
        self.changed = true;
        // first pass: the noise level is the lower quartile of the energies (quartile / 0.38 for two exponentials)
        self.reset_env(low, start);
        self.collect = Some(Vec::new());
        for i in start..self.na {
            self.env_sample(self.ring[(i & MASK) as usize], i);
        }
        if let Some(mut es) = self.collect.take()
            && es.len() > 50
        {
            let q = es.len() / 4;
            es.select_nth_unstable_by(q, |x, y| x.total_cmp(y));
            self.floor_e = (es[q] / 0.38).max(1e-12);
        }
        self.reset_env(low, start);
        for i in start..self.na {
            self.env_sample(self.ring[(i & MASK) as usize], i);
        }
    }

    // ------------------------------------------------------------ bursts
    pub(super) fn env_sample(&mut self, x: f32, idx: i64) {
        self.zh += self.oh * x as f64;
        self.zl += self.ol * x as f64;
        self.oh *= self.wh;
        self.ol *= self.wl;
        if idx % HOP != HOP - 1 {
            return;
        }
        self.oh /= self.oh.norm();
        self.ol /= self.ol.norm();
        self.hist_h[self.hist_n & 3] = self.zh;
        self.hist_l[self.hist_n & 3] = self.zl;
        self.hist_n += 1;
        self.zh = Cd::default();
        self.zl = Cd::default();
        if self.hist_n < 4 {
            return;
        }
        let e =
            self.hist_h.iter().sum::<Cd>().norm_sqr() + self.hist_l.iter().sum::<Cd>().norm_sqr();
        if let Some(c) = self.collect.as_mut() {
            c.push(e);
            return;
        }
        if !self.on {
            if e < 3.0 * self.floor_e {
                self.floor_e += (e - self.floor_e) * 0.01;
            }
            if e > 6.0 * self.floor_e {
                self.on = true;
                self.burst_start = idx - 32;
                self.last_on = idx;
                self.off_cnt = 0;
            }
        } else if e > 3.0 * self.floor_e {
            self.last_on = idx;
            self.off_cnt = 0;
        } else {
            self.off_cnt += 1;
            if self.off_cnt >= 24 {
                self.on = false;
                self.end_burst(self.burst_start, self.last_on);
            } else if idx - self.burst_start > 6 * FS as i64 {
                self.on = false;
                self.end_burst(self.burst_start, idx);
            }
        }
        if self.on && idx - self.burst_start > 6 * FS as i64 {
            self.on = false;
            self.end_burst(self.burst_start, idx);
        }
    }

    pub(super) fn end_burst(&mut self, s: i64, e: i64) {
        if e - s < 560 {
            return;
        }
        self.last_activity = self.na;
        self.walk(s.max(0), e);
    }

    // ------------------------------------------------------------ the bits of a region
    pub(super) fn prefix(&mut self, a: i64, b: i64) {
        self.r0 = a.max(0).max(self.na - RING_N as i64 + 8);
        let r1 = b.min(self.na);
        let l = (r1 - self.r0).max(0) as usize;
        self.ph.clear();
        self.pl.clear();
        self.ph.push(Cd::default());
        self.pl.push(Cd::default());
        let mut ph = Cd::from_polar(
            1.0,
            -2.0 * PI * (self.lock_low + 200.0) * self.r0 as f64 / FS,
        );
        let mut pl = Cd::from_polar(1.0, -2.0 * PI * self.lock_low * self.r0 as f64 / FS);
        for i in 0..l {
            let v = self.ring[((self.r0 + i as i64) & MASK) as usize] as f64;
            let nh = self.ph[i] + ph * v;
            let nl = self.pl[i] + pl * v;
            self.ph.push(nh);
            self.pl.push(nl);
            ph *= self.wh;
            pl *= self.wl;
            if i & 255 == 255 {
                ph /= ph.norm();
                pl /= pl.norm();
            }
        }
    }

    pub(super) fn inside(&self, a: i64, b: i64) -> bool {
        a >= self.r0 && b < self.r0 + self.ph.len() as i64
    }

    /// Soft value of [a, b): +1 the upper tone, -1 the lower; and the two magnitudes.
    pub(super) fn soft(&self, a: i64, b: i64) -> (f64, f64, f64) {
        let ia = (a - self.r0) as usize;
        let ib = (b - self.r0) as usize;
        let h = (self.ph[ib] - self.ph[ia]).norm();
        let l = (self.pl[ib] - self.pl[ia]).norm();
        ((h - l) / (h + l + 1e-12), h, l)
    }

    pub(super) fn offsets() -> impl Iterator<Item = i64> {
        std::iter::once(0).chain((1..=SEARCH).flat_map(|o| [o * HOP, -o * HOP]))
    }

    pub(super) fn try_packet(&self, pos: i64) -> Option<PktHit> {
        for off in Self::offsets() {
            for sp in 0..2 {
                let (bl, nb) = if sp == 1 {
                    (BIT_FAST, proto::BITS_FAST)
                } else {
                    (BIT_SLOW, proto::BITS_SLOW)
                };
                let a = pos + off;
                if !self.inside(a, a + bl * nb as i64) {
                    continue;
                }
                let mut s = vec![0.0; nb];
                let (mut eon, mut eoff) = (0.0, 0.0);
                for (i, si) in s.iter_mut().enumerate() {
                    let (v, mh, ml) = self.soft(a + i as i64 * bl, a + (i as i64 + 1) * bl);
                    *si = v;
                    eon += mh.max(ml).powi(2);
                    eoff += mh.min(ml).powi(2);
                }
                for pol in 0..2u8 {
                    let bits: Vec<u8> = s.iter().map(|&v| (v > 0.0) as u8 ^ pol).collect();
                    if let Some(r) = proto::packet_parse(&bits)
                        && r.header_err <= 1
                    {
                        return Some(PktHit {
                            p: r.packet,
                            pos: a,
                            fast: sp == 1,
                            inverted: pol == 1,
                            snr: (10.0 * ((eon + 1e-12) / (eoff + 1e-12)).log10()).min(40.0) as f32,
                        });
                    }
                }
            }
        }
        None
    }

    /// Best-guess soft bits of a packet that failed its CRC (see the C++ `bestSoft`).
    pub(super) fn best_soft(&self, pos: i64, reference: Option<&[f32]>) -> (Vec<f32>, bool) {
        let (mut best_h, mut best_hdr, mut best_conf, mut best_r) = (-1.0, 0.0, 0.0, 0.0);
        let mut out_h = Vec::new();
        let mut out_r = Vec::new();
        for off in Self::offsets() {
            for sp in 0..2 {
                let (bl, nb) = if sp == 1 {
                    (BIT_FAST, proto::BITS_FAST)
                } else {
                    (BIT_SLOW, proto::BITS_SLOW)
                };
                let a = pos + off;
                if !self.inside(a, a + bl * nb as i64) {
                    continue;
                }
                let mut v = vec![0f32; nb];
                let (mut conf, mut hc) = (0.0, 0.0);
                for i in 0..nb {
                    v[i] = self.soft(a + i as i64 * bl, a + (i as i64 + 1) * bl).0 as f32;
                    conf += (v[i] as f64).abs();
                    if i < 8 {
                        hc += if i & 1 == 1 { -1.0 } else { 1.0 } * v[i] as f64;
                    }
                }
                conf /= nb as f64;
                hc = hc.abs() / 8.0;
                if let Some(r) = reference.filter(|r| r.len() == nb) {
                    let rc = (r.iter().zip(&v).map(|(x, y)| (x * y) as f64).sum::<f64>()).abs()
                        / nb as f64;
                    if rc > best_r {
                        best_r = rc;
                        out_r = v.clone();
                    }
                }
                if conf + hc > best_h {
                    best_h = conf + hc;
                    best_hdr = hc;
                    best_conf = conf;
                    out_h = v;
                }
            }
        }
        if best_r > 0.2 {
            return (out_r, true);
        }
        let ok = best_conf > 0.3 && best_hdr > 0.2;
        (out_h, ok)
    }

    pub(super) fn try_cs(&self, pos: i64) -> Option<CsHit> {
        let mut hit = CsHit {
            dist: 99,
            ..CsHit::default()
        };
        for off in Self::offsets() {
            let a = pos + off;
            if !self.inside(a, a + 12 * BIT_SLOW) {
                continue;
            }
            let s: Vec<f64> = (0..12)
                .map(|i| self.soft(a + i * BIT_SLOW, a + (i + 1) * BIT_SLOW).0)
                .collect();
            for pol in 0..2u8 {
                let b: Vec<u8> = s.iter().map(|&v| (v > 0.0) as u8 ^ pol).collect();
                let (n, d) = proto::cs_match(&b);
                if n > 0 && d < hit.dist {
                    hit = CsHit {
                        n,
                        dist: d,
                        pos: a,
                        inverted: pol == 1,
                    };
                }
            }
        }
        (hit.n > 0 && hit.dist <= 1).then_some(hit)
    }

    // ------------------------------------------------------------ walking a burst
    pub(super) fn walk(&mut self, s: i64, e: i64) {
        self.prefix(s - 400, e + 600);
        let mut pos = s;
        for _ in 0..12 {
            let rem = e - pos;
            if rem < 720 {
                break;
            }
            if rem >= 6400
                && let Some(hit) = self.try_packet(pos)
            {
                pos = hit.pos + PKT_SAMPLES;
                self.got_packet(hit, false);
                continue;
            }
            if let Some(cs) = self.try_cs(pos) {
                let next = cs.pos + CS_SAMPLES;
                let nrem = e - next;
                // a control signal and a packet in one burst: the packet may be damaged, the control signal is real
                if nrem < 720
                    || (nrem >= 6400 && self.try_packet(next).is_some())
                    || (7300..=8000).contains(&nrem)
                {
                    self.got_cs(&cs);
                    pos = next;
                    continue;
                }
            }
            if rem >= 6800 {
                let reference = (!self.bad_soft.is_empty()).then(|| self.bad_soft.clone());
                let (soft, ok) = self.best_soft(pos, reference.as_deref());
                self.got_bad(pos, ok.then_some(soft));
                pos += PKT_SAMPLES;
                continue;
            }
            break;
        }
    }

    pub(super) fn add_frame(&mut self, f: FrameLog) {
        self.frames.insert(0, f);
        self.frames.truncate(FRAMES_MAX);
        self.changed = true;
    }
}

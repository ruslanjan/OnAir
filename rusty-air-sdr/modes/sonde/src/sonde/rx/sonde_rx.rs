// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SondeRx {
    pub fn new() -> SondeRx {
        let fft = FftPlanner::new().plan_fft_forward(FFT_N);
        let win: Vec<f32> = (0..FFT_N)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * (i as f64 + 0.5) / FFT_N as f64).cos())
                    as f32
            })
            .collect();
        let win_sq = win.iter().map(|&w| f64::from(w) * f64::from(w)).sum();
        SondeRx {
            center: 0.0,
            lband: false,
            only: None,
            tones: true,
            n: 0,
            fft,
            win,
            win_sq,
            blk: vec![Complex32::new(0.0, 0.0); FFT_N],
            fill: 0,
            acc: vec![0.0; FFT_N],
            blocks_left: 0,
            capturing: false,
            next_search_at: (0.05 * RATE) as u64,
            noise_var: 0.0,
            snr_db: 0.0,
            level_db: -150.0,
            ch: Channel::new(false, 0.0, 0.0, None, true),
            sondes: Vec::new(),
            frames_ok: 0,
            frames_bad: 0,
            last_decode_t: -1e9,
            last_text: String::new(),
            work: Vec::new(),
            fixes: Vec::new(),
            recent: VecDeque::new(),
        }
    }

    pub(super) fn t(&self) -> f64 {
        self.n as f64 / RATE
    }

    pub(super) fn new_channel(&mut self, freq: f64) {
        let t = self.t();
        self.ch = Channel::new(self.lband, freq, t, self.only, self.tones);
        if self.noise_var > 0.0 {
            self.ch.set_noise(self.noise_var);
        }
    }

    pub(super) fn feed_search(&mut self, x: &[Complex32]) {
        let mut i = 0;
        while i < x.len() {
            let pos = self.n + i as u64;
            if !self.capturing {
                if pos < self.next_search_at {
                    i += ((self.next_search_at - pos) as usize).min(x.len() - i);
                    continue;
                }
                self.capturing = true;
                self.blocks_left = SEARCH_BLOCKS;
                self.fill = 0;
                self.acc.fill(0.0);
            }
            let seg = (x.len() - i).min(FFT_N - self.fill);
            self.blk[self.fill..self.fill + seg].copy_from_slice(&x[i..i + seg]);
            self.fill += seg;
            i += seg;
            if self.fill == FFT_N {
                self.fill = 0;
                for (b, &w) in self.blk.iter_mut().zip(&self.win) {
                    *b *= w;
                }
                self.fft.process(&mut self.blk);
                for (a, b) in self.acc.iter_mut().zip(&self.blk) {
                    *a += f64::from(b.norm_sqr());
                }
                self.blocks_left -= 1;
                if self.blocks_left == 0 {
                    self.capturing = false;
                    self.next_search_at = self.n + i as u64 + (SEARCH_PERIOD_S * RATE) as u64;
                    self.analyze();
                }
            }
        }
    }

    pub(super) fn analyze(&mut self) {
        let n = FFT_N;
        let bin = RATE / n as f64;
        let mut p: Vec<f64> = (0..n)
            .map(|j| self.acc[(j + n / 2) % n] / SEARCH_BLOCKS as f64)
            .collect();
        let c = n / 2;
        let rep = 0.5 * (p[c - 3] + p[c + 3]);
        for v in p.iter_mut().take(c + 2).skip(c - 1) {
            *v = rep;
        }
        let (lo, hi) = (n / 10, n * 9 / 10);
        let mut tmp = p[lo..hi].to_vec();
        tmp.sort_by(|a, b| a.total_cmp(b));
        let floor = tmp[tmp.len() / 2];
        if !(floor > 0.0) || !floor.is_finite() {
            return;
        }
        self.noise_var = floor / self.win_sq;
        self.ch.set_noise(self.noise_var);
        let total: f64 = p.iter().sum::<f64>() / self.win_sq / n as f64;
        self.level_db = (10.0 * total.max(1e-15).log10()) as f32;
        // the strongest carrier: box sum over +-4 kHz
        let w = (4000.0 / bin).round() as usize;
        let mut cum = vec![0.0; n + 1];
        for j in 0..n {
            cum[j + 1] = cum[j] + p[j];
        }
        let box_r = |j: usize| {
            let (a, b) = (j.saturating_sub(w), (j + w).min(n - 1));
            (cum[b + 1] - cum[a]) / ((b - a + 1) as f64 * floor)
        };
        let mut best: Option<(f64, usize)> = None;
        for j in lo + w..hi - w {
            let r = box_r(j);
            if r >= 10f64.powf(0.6) && best.is_none_or(|(br, _)| r > br) {
                best = Some((r, j));
            }
        }
        let Some((_, j)) = best else {
            return;
        };
        let cw = (6000.0 / bin).round() as usize;
        let (mut sw, mut sf, mut mx, mut sum, mut cnt) = (0.0, 0.0, 0.0f64, 0.0, 0);
        for k in j.saturating_sub(cw)..=(j + cw).min(n - 1) {
            sum += p[k];
            mx = mx.max(p[k]);
            cnt += 1;
            let s = (p[k] - floor).max(0.0);
            sw += s;
            sf += s * (k as f64 - (n / 2) as f64) * bin;
        }
        if mx > 7.0 * sum / cnt as f64 || sw <= 0.0 {
            return; // a spur
        }
        let off = sf / sw;
        let (mut sig, mut nb) = (0.0, 0);
        for k in j.saturating_sub(cw / 2 + 1)..=(j + cw / 2 + 1).min(n - 1) {
            sig += (p[k] - floor).max(0.0);
            nb += 1;
        }
        let level = (10.0 * (sig / (floor * nb as f64)).max(1e-3).log10()) as f32;
        let t = self.t();
        let fresh = self.ch.last_fix_t >= 0.0 && t - self.ch.last_fix_t < 10.0;
        if (self.ch.freq - off).abs() < 7500.0 || !fresh {
            self.snr_db = level;
        }
        if !fresh && level >= 6.0 && (self.ch.freq - off).abs() > 300.0 && !self.lband {
            if (self.ch.freq - off).abs() > 7500.0 {
                self.new_channel(off);
            } else {
                self.ch.retune(off);
            }
        }
        // a channel that drifted away without a sonde starts again
        if !fresh && (self.ch.freq - self.ch.freq0).abs() > 12000.0 && t - self.ch.created_t > 15.0
        {
            self.new_channel(off);
        }
    }

    pub(super) fn handle_fix(&mut self, kind: Kind, f: Fix, announced: f64, out: &mut RxOutput) {
        let t = self.t();
        if !f.crc_ok {
            self.frames_bad += 1;
            if let Some(r) = self.sondes.iter_mut().find(|s| s.key == self.ch.key) {
                r.frames_bad += 1;
            }
            return;
        }
        self.frames_ok += 1;
        self.last_decode_t = t;
        let freq_hz = if self.center > 0.0 {
            self.center + self.ch.freq
        } else {
            announced
        };
        let mut serial = f.serial.clone();
        if serial.is_empty() && kind == Kind::Imet {
            serial = format!("iMet-{:.0}", freq_hz / 1000.0);
        }
        let key = if !serial.is_empty() {
            format!("{}:{}", f.typ, serial)
        } else if !self.ch.key.is_empty() {
            self.ch.key.clone()
        } else {
            return;
        };
        self.ch.key = key.clone();
        let idx = match self.sondes.iter().position(|s| s.key == key) {
            Some(i) => i,
            None => {
                if self.sondes.len() >= MAX_SONDES {
                    let old = (0..self.sondes.len())
                        .min_by(|&a, &b| self.sondes[a].last_t.total_cmp(&self.sondes[b].last_t))
                        .unwrap_or(0);
                    self.sondes.remove(old);
                }
                self.sondes.push(SondeRec {
                    key: key.clone(),
                    typ: f.typ.into(),
                    serial: serial.clone(),
                    sats: -1,
                    ..SondeRec::default()
                });
                self.sondes.len() - 1
            }
        };
        let r = &mut self.sondes[idx];
        r.frames_ok += 1;
        r.last_t = t;
        if !f.subtype.is_empty() {
            r.subtype = f.subtype.clone();
        }
        if !serial.is_empty() {
            r.serial = serial.clone();
        }
        r.freq_hz = freq_hz;
        if let Some((lat, lon, alt)) = f.pos {
            r.pos = Some((lat, lon, alt));
            r.max_alt = r.max_alt.max(alt);
            let ft = f.time.unwrap_or(t);
            match f.vel {
                Some((vu, _, _)) => r.ascent = Some(vu),
                None => {
                    if let Some((pa, pt)) = r.prev_alt {
                        let dt = ft - pt;
                        if (0.5..600.0).contains(&dt) {
                            let v = (alt - pa) / dt;
                            r.ascent = Some(r.ascent.map_or(v, |a| 0.7 * a + 0.3 * v));
                        }
                    }
                }
            }
            r.prev_alt = Some((alt, ft));
        }
        if let Some((_, hs, hd)) = f.vel {
            r.h_speed = Some(hs);
            r.heading = Some(hd);
        }
        if f.sats >= 0 {
            r.sats = f.sats;
        }
        r.temp = f.temp_c.or(r.temp);
        r.rh = f.humidity.or(r.rh);
        r.pressure = f.pressure_hpa.or(r.pressure);
        r.batt = f.battery_v.or(r.batt);
        r.utc = f.time.or(r.utc);
        r.note = f.note.clone();
        let r = r.clone();

        // the decode
        let name = if f.subtype.is_empty() {
            f.typ.to_string()
        } else {
            f.subtype.clone()
        };
        let mut summary = format!("{name} {}", r.serial);
        let mut d = Decode::new(ID, String::new())
            .field("type", f.typ)
            .field("subtype", &name)
            .field("serial", &r.serial);
        if f.frame >= 0 {
            d = d.field("frame", f.frame);
        }
        if let Some((lat, lon, alt)) = f.pos {
            summary += &format!(" {lat:.5} {lon:.5} {alt:.0} m");
            d = d
                .field("lat", format!("{lat:.6}"))
                .field("lon", format!("{lon:.6}"))
                .field("alt_m", format!("{alt:.1}"))
                .at(lat, lon);
        }
        if let Some(a) = r.ascent {
            summary += &format!(" {a:+.1} m/s");
            d = d.field("ascent_ms", format!("{a:.1}"));
        }
        if let Some((_, hs, hd)) = f.vel {
            d = d
                .field("hspeed_ms", format!("{hs:.1}"))
                .field("heading_deg", format!("{hd:.0}"));
        }
        if f.sats >= 0 {
            d = d.field("sats", f.sats);
        }
        if let Some(tc) = f.temp_c {
            summary += &format!(" {tc:.1} C");
            d = d.field("temp_c", format!("{tc:.1}"));
        }
        if let Some(h) = f.humidity {
            summary += &format!(" {h:.0} %");
            d = d.field("rh_pct", format!("{h:.1}"));
        }
        if let Some(p) = f.pressure_hpa {
            d = d.field("pressure_hpa", format!("{p:.1}"));
        }
        if let Some(b) = f.battery_v {
            d = d.field("battery_v", format!("{b:.2}"));
        }
        if let Some(k) = f.burst_kill_s {
            d = d.field("burst_kill_s", k);
        }
        if let Some(ut) = f.time {
            d = d.field("utc", fmt_utc(ut));
        }
        if freq_hz > 0.0 {
            d = d.field("freq_mhz", format!("{:.3}", freq_hz / 1e6));
        }
        if announced > 0.0 {
            d = d.field("announced_mhz", format!("{:.3}", announced / 1e6));
        }
        if f.corrected > 0 {
            d = d.field("corrected", f.corrected);
        }
        if !f.note.is_empty() {
            d = d.field("note", &f.note);
        }
        d.summary = summary.clone();
        out.decodes.push(d);
        self.last_text = summary;
        self.recent.push_back(r.key.clone());
        if self.recent.len() > 4 {
            self.recent.pop_front();
        }
        out.tables.push(self.table());
    }

    pub(super) fn table(&self) -> TableOut {
        let t = self.t();
        let mut ord: Vec<&SondeRec> = self.sondes.iter().collect();
        ord.sort_by(|a, b| b.last_t.total_cmp(&a.last_t));
        let opt = |v: Option<f64>, p: usize| v.map_or(String::new(), |x| format!("{x:.p$}"));
        TableOut {
            key: "sondes".into(),
            title: "Radiosondes".into(),
            columns: [
                "Serial",
                "Type",
                "Lat",
                "Lon",
                "Alt (m)",
                "Max alt (m)",
                "Ascent (m/s)",
                "Speed (m/s)",
                "Heading",
                "Temp (C)",
                "RH (%)",
                "Sats",
                "Battery (V)",
                "Frames",
                "Bad",
                "Last heard (s)",
                "Freq (MHz)",
                "Note",
            ]
            .iter()
            .map(|s| (*s).to_string())
            .collect(),
            rows: ord
                .iter()
                .map(|r| {
                    vec![
                        r.serial.clone(),
                        if r.subtype.is_empty() {
                            r.typ.clone()
                        } else {
                            r.subtype.clone()
                        },
                        opt(r.pos.map(|p| p.0), 5),
                        opt(r.pos.map(|p| p.1), 5),
                        opt(r.pos.map(|p| p.2), 0),
                        if r.pos.is_some() {
                            format!("{:.0}", r.max_alt)
                        } else {
                            String::new()
                        },
                        opt(r.ascent, 1),
                        opt(r.h_speed, 1),
                        opt(r.heading, 0),
                        opt(r.temp, 1),
                        opt(r.rh, 0),
                        if r.sats >= 0 {
                            r.sats.to_string()
                        } else {
                            String::new()
                        },
                        opt(r.batt, 2),
                        r.frames_ok.to_string(),
                        r.frames_bad.to_string(),
                        format!("{:.0}", (t - r.last_t).max(0.0)),
                        if r.freq_hz > 0.0 {
                            format!("{:.3}", r.freq_hz / 1e6)
                        } else {
                            String::new()
                        },
                        r.note.clone(),
                    ]
                })
                .collect(),
        }
    }
}

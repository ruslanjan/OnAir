// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use super::*;

impl DemodSink for Chain {
    fn sym(&mut self, i: f32, q: f32) {
        let sc = 60.0;
        let si = sat8(i * sc);
        let sq = sat8(q * sc);
        if self.profile == Profile::Spino {
            for (k, bit) in [(0usize, (si > 0) as u8), (1, (si <= 0) as u8)] {
                if let Some(f) = self.spino[k].push(bit) {
                    self.asm_hits += 1;
                    self.good();
                    self.log(&f, true);
                    let body = f.get(18..f.len().saturating_sub(2)).unwrap_or(&[]).to_vec();
                    let d = Decode::new(self.id, format!("Spino frame, {} bytes", body.len()))
                        .field("header", hex(&f[..16.min(f.len())], 16))
                        .field("data", hex(&body, 64))
                        .field("text", printable(&body));
                    self.decodes.push(d);
                }
            }
            return;
        }
        if self.profile == Profile::Gvar {
            let b = (si > 0) as u8;
            let d = (b ^ self.nrz_prev) ^ 1;
            self.nrz_prev = b;
            self.push_def(0, d);
            return;
        }
        if self.burst_link {
            if let Some(f) = self.burst.push((si > 0) as u8) {
                let f = f.to_vec();
                self.on_frame(&f);
            }
            return;
        }
        if self.profile == Profile::Mdl || self.simple_qpsk {
            return self.qpsk_simple((si > 0) as u8, (sq > 0) as u8);
        }
        if self.link.conv {
            return self.conv_sym(si, sq);
        }
        if matches!(self.link.md, Mod::Qpsk | Mod::Oqpsk) {
            // QPSK with NRZ-M: four-phase differential, as SatDump's QPSKDiff
            let cur = (if si > 0 { 2 } else { 0 }) | (sq > 0) as u8;
            if self.qdiff_have {
                let (x1, y1, x, y) = (self.qdiff_prev >> 1, self.qdiff_prev & 1, cur >> 1, cur & 1);
                let (xo, yo) = if x ^ y == 1 {
                    (y1 ^ y, x1 ^ x)
                } else {
                    (x1 ^ x, y1 ^ y)
                };
                self.push_def(0, yo);
                self.push_def(0, xo);
            }
            self.qdiff_prev = cur;
            self.qdiff_have = true;
            return;
        }
        // BPSK, PM, FSK
        let mut b = (si > 0) as u8;
        if self.link.nrzm {
            let d = b ^ self.nrz_prev;
            self.nrz_prev = b;
            b = d;
        }
        self.push_def(0, b);
    }

    fn fsk(&mut self, f: f32) {
        if let Some(l) = &mut self.lucky
            && let Some(by) = l.push(f)
        {
            self.asm_hits += 1;
            self.good();
            let p = by[2..37].to_vec();
            self.log(&p, true);
            self.last_text = lucky7_kind(&p).to_owned();
            let d = Decode::new(self.id, format!("Lucky-7 {} frame", lucky7_kind(&p)))
                .field("kind", lucky7_kind(&p))
                .field("data", hex(&p, 64));
            self.decodes.push(d);
        }
    }
}

impl LinkReceiver {
    pub fn new(id: ModeId, profile: Profile, rate: f64) -> Self {
        let link = profile.link(0);
        let dem = Self::make_demod(profile, &link, rate);
        let ch = Chain::new(id, profile, link, dem.dec_rate);
        LinkReceiver {
            id,
            profile,
            rate,
            link_idx: 0,
            dem,
            ch,
            n_in: 0,
            last_acq: 0.0,
            level: -200.0,
            next_pub: 0,
            next_img: 0.0,
            was_acquired: false,
        }
    }

    pub(super) fn make_demod(profile: Profile, link: &Link, rate: f64) -> Demod {
        let mut d = Demod::new(rate, link.sym, link.md, link.rrc);
        d.raw_fsk = profile == Profile::Lucky7;
        d
    }

    /// The link in use.
    pub fn link(&self) -> Link {
        self.ch.link
    }

    /// Chooses the link `i` of the profile's table.
    pub fn set_link(&mut self, i: usize) {
        let i = i.min(self.profile.links().len() - 1);
        self.link_idx = i;
        let link = self.profile.link(i);
        self.dem = Self::make_demod(self.profile, &link, self.rate);
        self.ch = Chain::new(self.id, self.profile, link, self.dem.dec_rate);
        self.last_acq = self.now();
        self.was_acquired = false;
    }

    /// Frames received with good checks.
    pub fn frames_ok(&self) -> u64 {
        self.ch.ok
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let mut rows: Vec<Vec<String>> = self
            .ch
            .log
            .iter()
            .rev()
            .map(|r| {
                vec![
                    format!("{:.2}", r.t),
                    r.ids.map(|i| i.0.to_string()).unwrap_or_default(),
                    r.ids.map(|i| i.1.to_string()).unwrap_or_default(),
                    r.bytes.to_string(),
                    if r.ok { "ok" } else { "bad" }.into(),
                    r.hex.clone(),
                ]
            })
            .collect();
        rows.truncate(LOG_ROWS);
        out.tables.push(TableOut {
            key: "frames".into(),
            title: format!("{} frames", self.ch.link.name),
            columns: ["time s", "SCID", "VCID", "bytes", "check", "first bytes"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows,
        });
        let vc: Vec<Vec<String>> = self
            .ch
            .vcid
            .iter()
            .enumerate()
            .filter(|(_, n)| **n > 0)
            .map(|(v, n)| vec![v.to_string(), n.to_string()])
            .collect();
        if !vc.is_empty() {
            out.tables.push(TableOut {
                key: "vcids".into(),
                title: "Virtual channels".into(),
                columns: vec!["VCID".into(), "frames".into()],
                rows: vc,
            });
        }
    }

    pub(super) fn images(&mut self, out: &mut RxOutput) {
        if self.profile != Profile::Gvar {
            return;
        }
        if self.ch.vis.dirty {
            self.ch.vis.dirty = false;
            out.images.push(
                self.ch
                    .vis
                    .channel_image(0, "(1/16 of the lines and pixels)"),
            );
        }
        if self.ch.ir.dirty {
            self.ch.ir.dirty = false;
            for c in 0..4 {
                out.images
                    .push(self.ch.ir.channel_image(c, &format!("channel {}", c + 2)));
            }
        }
    }
}

impl Receiver for LinkReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        let mut np = 0usize;
        for x in iq.iter().step_by((iq.len() / 64).max(1)) {
            let v = x.norm_sqr();
            if v.is_finite() {
                p += v as f64;
                np += 1;
            }
        }
        if np > 0 {
            self.level = (10.0 * (p / np as f64).max(1e-20).log10()) as f32;
        }
        // feed in pieces so the signal time of the frames is right to a few ms
        let piece = ((self.rate * 0.005) as usize).max(256);
        for c in iq.chunks(piece) {
            self.ch.now = self.now();
            self.dem.feed(c, &mut self.ch);
            self.n_in += c.len() as u64;
        }
        let now = self.now();
        // the convolutional search starts again after a long loss; the carrier is searched again without frames
        if self.ch.search_lock && now - self.ch.last_good > 6.0 && now - self.ch.last_good < 1e8 {
            self.ch.lost_search();
        }
        if self.dem.acquired && !self.was_acquired {
            self.last_acq = now;
        }
        self.was_acquired = self.dem.acquired;
        // without frames for 3 s (and four frame times) after the carrier was taken, it is searched again
        let wait =
            (4.0 * self.ch.link.frame_bits as f64 * if self.ch.link.conv { 2.0 } else { 1.0 }
                / self.ch.link.sym)
                .max(3.0);
        if !self.ch.search_lock
            && self.dem.md != Mod::Fsk
            && self.dem.acquired
            && now - self.last_acq > wait
            && now - self.ch.last_good > wait
        {
            self.dem.reacquire();
            self.last_acq = now;
        }
        out.decodes.append(&mut self.ch.decodes);
        if self.ch.tables_dirty && self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (self.rate * 0.5) as u64;
            self.ch.tables_dirty = false;
            self.tables(out);
        }
        if self.ch.vis.dirty || self.ch.ir.dirty {
            // pictures at most every two seconds of signal, and at the first lines
            let now = self.now();
            if self.ch.lines <= 16 || now >= self.next_img {
                self.next_img = now + 2.0;
                self.images(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let name = if self.profile.links().len() > 1 {
            self.ch.link.name
        } else {
            match self.profile {
                Profile::Gvar => "GOES GVAR",
                Profile::Mdl => "GOES MDL",
                Profile::Cdas => "GK-2A CDAS",
                _ => self.ch.link.name,
            }
        };
        let locked = self.ch.ok > 0 && now - self.ch.last_good < 3.0;
        let text = if locked {
            let mut s = format!("{name}, {} frames", self.ch.ok);
            if self.ch.bad > 0 {
                s += &format!(", {} failed", self.ch.bad);
            }
            if let Some((sc, vc)) = self.ch.last_ids {
                s += &format!(", SCID {sc} VCID {vc}");
            }
            if self.ch.rs_fixed > 0 {
                s += &format!(", {} RS symbols fixed", self.ch.rs_fixed);
            }
            if self.ch.skipped > 0 {
                s += &format!(" ({} not listed)", self.ch.skipped);
            }
            s
        } else if self.ch.asm_hits > 0 {
            format!("{name}, frame sync, frames failing")
        } else if self.dem.acquired && self.dem.carrier_lock > 0.15 {
            format!(
                "{name}, symbols, no frame sync (carrier {:+.0} Hz)",
                self.dem.current_cfo()
            )
        } else {
            format!("{name}, searching")
        };
        RxStatus {
            locked,
            level_db: self.level,
            snr_db: (self.dem.acquired).then_some(self.dem.snr_db),
            text,
            decodes: self.ch.ok,
        }
    }

    fn reset(&mut self) {
        self.set_link(self.link_idx);
        self.n_in = 0;
    }

    fn params(&self) -> Vec<Param> {
        let links = self.profile.links();
        if links.len() < 2 {
            return Vec::new();
        }
        let names: Vec<&str> = links.iter().map(|l| l.name).collect();
        vec![Param::choice(
            "link",
            if self.profile == Profile::Sband {
                "Satellite"
            } else {
                "Link"
            },
            links[self.link_idx].name,
            &names,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "link" => {
                let links = self.profile.links();
                let i = links
                    .iter()
                    .position(|l| l.name == value || l.id == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": no such link")))?;
                if i != self.link_idx || links.len() == 1 {
                    self.set_link(i);
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if !f.is_finite() || self.profile.links().len() < 2 {
            return;
        }
        let mhz = f / 1e6;
        let cur = self.profile.link(self.link_idx);
        if cur.mhz > 0.0 && (cur.mhz - mhz).abs() <= 1.0 {
            return;
        }
        if let Some(i) = link_for_frequency(self.profile, mhz)
            && i != self.link_idx
        {
            self.set_link(i);
        }
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 AHRPT and MPT receiver (port of core/src/fy3/fy3_rx.cpp). The channel coding and the
// instrument frame layouts follow SatDump's fengyun3 plug-in (GPL-3.0-or-later); see THIRD_PARTY.md.
//
// Chain: the symbol rate measured when it is not set (the line at the symbol rate in the spectrum of
// the signal's power), the QPSK demodulator (crate::demod), two independent K = 7 Viterbi decoders
// whose pair alignment and polarity are found from the path metrics, the differential decoder, the
// sync word under the eight arrangements of the rails (all eight keep watching, so a quarter-turn
// slip of the carrier costs a few frames), Reed-Solomon, virtual channels, instruments, pictures.

use super::*;

impl Fy3Receiver {
    pub(super) fn got_frame(&mut self) {
        let Some(c) = decode_cadu(&self.frame) else {
            self.frames_bad += 1;
            return;
        };
        self.frames_ok += 1;
        self.rs_corrected += c.rs_errors as u64;
        self.last_good = Some(self.n_in);
        self.on_cadu(c);
    }

    // ---- virtual channels and instruments
    pub(super) fn img(&mut self, inst: Inst) -> &mut Img {
        if !self.imgs.contains_key(&inst) {
            let sat = self.satellite().unwrap_or("FY-3");
            self.pending.push(
                Decode::new(self.id, format!("{sat} {}: picture started", inst.name()))
                    .field("satellite", sat)
                    .field("instrument", inst.name())
                    .field("channels", inst.channels())
                    .field("width", inst.width()),
            );
        }
        self.imgs.entry(inst).or_insert_with(|| Img::new(inst))
    }

    pub(super) fn place_virr(&mut self, l: &VirrLine) {
        let im = self.img(Inst::Virr);
        let idx = if im.have_line {
            let mut d = l.ms as f64 - im.last_ms as f64;
            if d < -43_200_000.0 {
                d += 86_400_000.0;
            }
            let n = (d / VIRR_LINE_MS).round() as i64;
            if n < 0 {
                return;
            }
            if n > 20000 {
                im.last_idx + 1
            } else {
                im.last_idx + n as usize
            }
        } else {
            0
        };
        im.have_line = true;
        im.last_ms = l.ms;
        im.last_idx = idx;
        im.pic.set_line16(idx, &l.px, 2);
        self.lines += 1;
        self.onboard_ms = Some(l.ms);
        self.inst_stat.entry(Inst::Virr).or_default().units += 1;
    }

    pub(super) fn place_mersi(&mut self, inst: Inst, r: &MersiRow) {
        let im = self.img(inst);
        let seg = match im.cur_scan {
            Some((s, seg)) if s == r.scan => seg,
            _ => {
                let seg = im.place_by_time(r.time, MERSI_SCAN_SEC);
                im.cur_scan = Some((r.scan, seg));
                seg
            }
        };
        let w = im.pic.width;
        let kept = im.pic.channels;
        if r.ch < kept {
            if let Some(l) = im.pic.line_mut(seg as usize * 10 + r.row) {
                let n = w.min(r.px.len());
                l[r.ch * w..r.ch * w + n].copy_from_slice(&r.px[..n]);
            }
        }
        if r.ch == 0 && r.time > 0.0 {
            self.onboard_ms = Some(((r.time % 86400.0) * 1000.0) as u32);
        }
    }

    pub(super) fn place_mwri(&mut self, inst: Inst, l: &MwriLine) {
        let period = mwri_cfg(inst).period_sec;
        let im = self.img(inst);
        let idx = im.place_by_time(l.time, period);
        im.pic.set_line16(idx as usize, &l.px, 8);
        self.lines += 1;
        if l.time > 0.0 {
            self.onboard_ms = Some(((l.time % 86400.0) * 1000.0) as u32);
        }
        self.inst_stat.entry(inst).or_default().units += 1;
    }

    pub(super) fn on_cadu(&mut self, c: Cadu) {
        self.scid = Some(c.scid);
        self.last_vcdu = Some((c.scid, c.vcid, c.counter));
        *self.vc_frames.entry(c.vcid).or_default() += 1;
        if c.vcid == FILL_VCID {
            return;
        }
        let inst = inst_for_vcid(c.scid, c.vcid, self.product);
        let s = self.streams.entry(c.vcid).or_insert_with(|| Stream {
            sync: None,
            mersi: None,
            last_counter: None,
            demux: PacketDemux::default(),
        });
        let gap = s
            .last_counter
            .map(|l| (c.counter.wrapping_sub(l).wrapping_sub(1) & 0xFF_FFFF) as usize)
            .filter(|&g| g > 0 && g < 5000);
        s.last_counter = Some(c.counter);
        if let Some(i) = inst {
            self.inst_stat.entry(i).or_default().frames += 1;
        }
        let mut frames: Vec<Vec<u8>> = Vec::new();
        let mut rows: Vec<MersiRow> = Vec::new();
        let mut collect = |f: &[u8]| frames.push(f.to_vec());
        match inst {
            Some(Inst::Virr) => {
                let fs = s
                    .sync
                    .get_or_insert_with(|| FrameSync::new(VIRR_SYNC, 60, VIRR_FRAME_BYTES * 8));
                if let Some(g) = gap {
                    fs.gap(g * ZONE, &mut collect);
                }
                fs.push(&c.data, &mut collect);
                for f in frames {
                    if let Some(l) = decode_virr_frame(&f) {
                        self.place_virr(&l);
                    }
                }
            }
            Some(i) if i.is_mersi() => {
                let r = s.mersi.get_or_insert_with(|| MersiReader::new(i));
                if let Some(g) = gap {
                    r.gap(g * ZONE, &mut rows);
                }
                let before = r.lines;
                r.push(&c.data, &mut rows);
                let added = r.lines - before;
                self.lines += added;
                self.inst_stat.entry(i).or_default().units += added;
                for row in &rows {
                    self.place_mersi(i, row);
                }
            }
            Some(i) if i.is_mwri() => {
                let mc = mwri_cfg(i);
                let fs = s.sync.get_or_insert_with(|| {
                    FrameSync::new(mc.sync, mc.sync_bits, mc.frame_bytes * 8)
                });
                if let Some(g) = gap {
                    fs.gap(g * ZONE, &mut collect);
                }
                fs.push(&c.data, &mut collect);
                for f in frames {
                    if let Some(l) = decode_mwri_frame(i, &f) {
                        self.place_mwri(i, &l);
                    }
                }
            }
            _ if c.vcid == 12 => {
                let mut pk = Vec::new();
                if c.fhp == 0x7FF || c.fhp < ZONE {
                    s.demux.push(c.counter, 1 << 24, c.fhp, &c.data, &mut pk);
                }
                for p in pk {
                    if let Some(i) = packet_inst(p.apid) {
                        self.inst_stat.entry(i).or_default().units += 1;
                    }
                }
            }
            _ => {}
        }
    }

    // ---- supervision
    pub(super) fn supervise(&mut self) {
        let now = self.n_in;
        if self.meter.is_some() {
            return;
        }
        let last_good = self.last_good.unwrap_or(0);
        if self.rail_locked && now.saturating_sub(last_good.max(self.rail_at)) > self.sec(0.6) {
            // no frames: search the code again
            self.reset_chain();
        }
        let since = now.saturating_sub(last_good.max(self.start));
        if !self.rail_locked && since > self.sec(12.0) {
            // nothing for a long time: the next symbol rate, the rate measured again
            self.auto_idx += 1;
            self.restart();
            return;
        }
        if !self.rail_locked
            && now.saturating_sub(self.last_acq) > self.sec(2.5)
            && now.saturating_sub(last_good) > self.sec(2.5)
        {
            // the carrier may have been taken from a wrong line: look again
            self.dem.reacquire();
            self.last_acq = now;
        }
    }

    pub(super) fn state(&self) -> u8 {
        let good = self
            .last_good
            .is_some_and(|g| self.n_in.saturating_sub(g) < self.sec(2.0));
        if good {
            3
        } else if self.frame_lock {
            2
        } else if self.dem.acquired && self.dem.carrier_lock > 0.5 {
            1
        } else {
            0
        }
    }

    pub(super) fn why_not(&self) -> &'static str {
        if !self.rate_fits() {
            return "the sample rate is too low for this symbol rate";
        }
        if self.meter.is_some() {
            return "measuring the symbol rate";
        }
        if !self.dem.acquired {
            return "looking for the carrier";
        }
        match self.state() {
            3 => "",
            _ if !self.rail_locked => {
                "convolutional code not found (too weak, or the symbol rate is not right)"
            }
            _ if !self.frame_lock => "code locked, no frame sync word",
            _ if self.frames_bad > self.frames_ok => "frames found, Reed-Solomon failing",
            _ => "frames decode only now and then",
        }
    }

    // ---- output
    pub(super) fn view_image(&self, im: &Img) -> ImageOut {
        let pic = &im.pic;
        let mut out = match (self.view.as_str(), im.inst.colour()) {
            ("colour", Some(ch)) => pic.composite(ch, [false; 3], "colour", "colour"),
            ("colour", None) => pic.channel_image(0, &im.inst.channel_name(0)),
            (v, _) => {
                let c = v
                    .parse::<usize>()
                    .unwrap_or(1)
                    .clamp(1, pic.channels.max(1))
                    - 1;
                pic.channel_image(c, &im.inst.channel_name(c))
            }
        };
        let sat = self.satellite().unwrap_or("FY-3");
        out.title = format!("{sat} {}", out.title);
        out.key = format!("fy3_{}", im.inst.key());
        out
    }

    pub(super) fn tables(&self) -> Vec<TableOut> {
        let kv = |k: &str, v: String| vec![k.to_string(), v];
        let state = [
            "searching",
            "carrier and symbols",
            "frame sync",
            "frames good",
        ][self.state() as usize];
        let mut rows = vec![
            kv("state", state.into()),
            kv(
                "satellite",
                match (self.satellite(), self.scid) {
                    (Some(s), Some(id)) => format!("{s} (spacecraft {id})"),
                    (None, Some(id)) => format!("unknown (spacecraft {id})"),
                    _ => "-".into(),
                },
            ),
            kv(
                "symbol rate",
                format!(
                    "{:.4} Msym/s{}",
                    self.rs / 1e6,
                    if self.rs_measured > 0.0 {
                        " (measured)"
                    } else if self.rs_user > 0.0 || self.preset > 0 {
                        " (set)"
                    } else {
                        " (first that fits)"
                    }
                ),
            ),
            kv(
                "carrier offset",
                format!("{:+.0} Hz", self.dem.current_cfo()),
            ),
            kv("Es/N0", format!("{:.1} dB", self.dem.snr_db())),
            kv("carrier lock", format!("{:.2}", self.dem.carrier_lock)),
            kv(
                "code",
                if self.rail_locked {
                    format!(
                        "locked (rails {} / {}, arrangement {}, metrics {:.2} / {:.2})",
                        self.rail_t[0], self.rail_t[1], self.hyp, self.rail_q[0], self.rail_q[1]
                    )
                } else {
                    "searching".into()
                },
            ),
            kv(
                "frame sync",
                if self.frame_lock { "yes" } else { "no" }.into(),
            ),
            kv("sync words", self.asm_hits.to_string()),
            kv("frames good", self.frames_ok.to_string()),
            kv("frames failed", self.frames_bad.to_string()),
            kv("RS bytes corrected", self.rs_corrected.to_string()),
            kv("picture rows", self.lines.to_string()),
        ];
        if let Some((s, v, c)) = self.last_vcdu {
            rows.push(kv(
                "last VCDU",
                format!("spacecraft {s}, virtual channel {v}, counter {c}"),
            ));
        }
        if let Some(ms) = self.onboard_ms {
            let s = ms / 1000;
            rows.push(kv(
                "on board",
                format!("{:02}:{:02}:{:02}", s / 3600 % 24, s / 60 % 60, s % 60),
            ));
        }
        let why = self.why_not();
        if !why.is_empty() {
            rows.push(kv("why no frames", why.into()));
        }
        let link = TableOut {
            key: "fy3_link".into(),
            title: format!(
                "{} link",
                if self.product == 1 {
                    "FY-3 MPT"
                } else {
                    "FY-3 AHRPT"
                }
            ),
            columns: vec!["item".into(), "value".into()],
            rows,
        };
        let vc = TableOut {
            key: "fy3_vcid".into(),
            title: "Virtual channels".into(),
            columns: vec!["virtual channel".into(), "frames".into(), "carries".into()],
            rows: self
                .vc_frames
                .iter()
                .map(|(&v, &n)| {
                    let what = if v == FILL_VCID {
                        "fill".to_string()
                    } else {
                        self.scid
                            .and_then(|s| inst_for_vcid(s, v, self.product))
                            .map(|i| i.name().to_string())
                            .unwrap_or_else(|| {
                                if v == 12 {
                                    "packets (MWHS, MWTS, ERM)"
                                } else {
                                    "-"
                                }
                                .into()
                            })
                    };
                    vec![v.to_string(), n.to_string(), what]
                })
                .collect(),
        };
        let inst = TableOut {
            key: "fy3_instruments".into(),
            title: "Instruments".into(),
            columns: vec![
                "instrument".into(),
                "frames".into(),
                "lines / packets".into(),
                "picture".into(),
            ],
            rows: self
                .inst_stat
                .iter()
                .map(|(i, s)| {
                    vec![
                        i.name().into(),
                        s.frames.to_string(),
                        s.units.to_string(),
                        self.imgs
                            .get(i)
                            .map(|m| format!("{} rows", m.pic.height()))
                            .unwrap_or_else(|| "-".into()),
                    ]
                })
                .collect(),
        };
        vec![link, vc, inst]
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.pending);
        let ims: Vec<ImageOut> = self
            .imgs
            .values()
            .filter(|i| i.pic.dirty && i.pic.height() > 0)
            .map(|i| self.view_image(i))
            .collect();
        for i in self.imgs.values_mut() {
            i.pic.dirty = false;
        }
        out.images.extend(ims);
        out.tables.extend(self.tables());
    }

    /// Everything received so far into `out` (tests, end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out);
    }

    pub(super) fn feed_block(&mut self, iq: &[Complex32], syms: &mut Vec<(f32, f32)>) {
        syms.clear();
        self.dem.feed(iq, &mut |i, q| syms.push((i, q)));
        for &(i, q) in syms.iter() {
            self.soft(sat8(i * 40.0), sat8(q * 40.0));
        }
    }
}

/// The rails (x, y) of one decoded step under arrangement `h` (bit 0: exchanged, bit 1: y inverted,
/// bit 2: the data pair exchanged), through that arrangement's differential decoder.
#[inline]
pub(super) fn arrange(h: usize, dd: &mut DiffDecoder, b0: u8, b1: u8) -> (u8, u8) {
    let (x, mut y) = if h & 1 != 0 { (b1, b0) } else { (b0, b1) };
    if h & 2 != 0 {
        y ^= 1;
    }
    let (hi, lo) = dd.push(x, y);
    if h & 4 != 0 { (lo, hi) } else { (hi, lo) }
}

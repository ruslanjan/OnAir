// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HdrReceiver {
    pub fn new() -> Self {
        HdrReceiver {
            inbuf: Vec::with_capacity(PIECE),
            l2: L2Decoder::new(),
            fm: FmRx::new(),
            am: AmRx::new(),
            l2m: L2Decoder::new(),
            am_m: AmRx::new(),
            interp: Interp::new(),
            analog: Analog::new(),
            analog_on: true,
            center_hz: 0.0,
            band: 0,
            mirror: false,
            mirror_since: 0.0,
            lost_for: 0.0,
            fm_last_p1: -1e9,
            am_last_p1: -1e9,
            m_last_p1: -1e9,
            fm_bad_p1: 0,
            am_bad_p1: 0,
            m_bad_p1: 0,
            now: 0.0,
            next_report: 0.0,
            power: 0.0,
            n_power: 0,
            tel: HdrTelemetry {
                level_db: -200.0,
                mode: -1,
                block_count: -1,
                ..Default::default()
            },
            view: L2View::default(),
            decodes: 0,
            station_sig: String::new(),
            call_first: None,
            slogan: String::new(),
            message: String::new(),
            psd_sig: Vec::new(),
            alerts: Vec::new(),
            tables_sig: String::new(),
            next_constel: 0.0,
            work: Vec::new(),
            mirror_buf: Vec::new(),
            pcm: Vec::new(),
        }
    }

    pub fn telemetry(&self) -> &HdrTelemetry {
        &self.tel
    }
    pub fn view(&self) -> &L2View {
        &self.view
    }
    /// The step of the AM sample clock interpolator (input samples per output sample).
    pub fn clock_step(&self) -> f64 {
        self.interp.step
    }
    pub fn l2(&self) -> &L2Decoder {
        &self.l2
    }

    pub(super) fn reset_l1(&mut self) {
        self.fm.reset();
        self.am.reset();
        self.am_m.reset();
        self.interp = Interp::new();
    }

    pub(super) fn say(out: &mut RxOutput, s: impl Into<String>) {
        out.text.push(TextOut {
            channel: "log".into(),
            text: s.into() + "\n",
        });
    }

    pub(super) fn piece(&mut self, x: &[C], out: &mut RxOutput) {
        self.work.clear();
        for &v in x {
            let v = clean(v);
            let v = if self.mirror { v.conj() } else { v };
            self.power += v.norm_sqr() as f64;
            self.work.push(v);
        }
        self.n_power += x.len() as u64;
        // the AM sample clock: the interpolator takes out what the receiver measures
        let mut bb = std::mem::take(&mut self.work);
        if self.band == 2 && self.interp.step != 1.0 {
            let mut o = Vec::with_capacity(bb.len() + 4);
            self.interp.process(&bb, &mut o);
            bb = o;
        }
        let now = self.now;
        if self.band != 2 {
            let mut s = Sink {
                l2: &mut self.l2,
                now,
                last_p1: &mut self.fm_last_p1,
                bad_p1: &mut self.fm_bad_p1,
            };
            self.fm.feed(&bb, &mut s);
        }
        if self.band != 1 {
            let mut s = Sink {
                l2: &mut self.l2,
                now,
                last_p1: &mut self.am_last_p1,
                bad_p1: &mut self.am_bad_p1,
            };
            self.am.feed(&bb, &mut s);
        }
        let dt = x.len() as f64 / RATE;
        if self.band == 0 {
            if self.fm.state() == 2 {
                self.band = 1;
                self.am.reset();
                self.fm_bad_p1 = 0;
                Self::say(out, "HD Radio: FM hybrid signal found");
            } else if self.am.state() == 2 {
                self.band = 2;
                self.fm.reset();
                Self::say(
                    out,
                    if self.am.stats().mode == 2 {
                        "HD Radio: AM all-digital (MA3) signal found"
                    } else {
                        "HD Radio: AM hybrid signal found"
                    },
                );
            }
        } else {
            let st = if self.band == 1 {
                self.fm.state()
            } else {
                self.am.state()
            };
            self.lost_for = if st == 2 { 0.0 } else { self.lost_for + dt };
            if self.lost_for > 8.0 {
                self.band = 0;
                self.lost_for = 0.0;
                self.reset_l1();
            }
        }
        if self.band == 2
            && let Some(ppm) = self.am.clock_ppm()
            && ppm.abs() > 0.5
            && ppm.is_finite()
        {
            self.interp.step = (self.interp.step * (1.0 + ppm * 1e-6)).clamp(0.999, 1.001);
        }
        // the mirrored spectrum: AM block sync only on the conjugated input, three failed FM P1 frames and not one good one, or no P1
        // frame at all for a long time
        let none_good = self.fm_last_p1.max(self.am_last_p1) < self.mirror_since;
        if self.band == 0 && none_good {
            self.mirror_buf.clear();
            self.mirror_buf.extend(bb.iter().map(|v| v.conj()));
            let mut s = Sink {
                l2: &mut self.l2m,
                now,
                last_p1: &mut self.m_last_p1,
                bad_p1: &mut self.m_bad_p1,
            };
            self.am_m.feed(&self.mirror_buf, &mut s);
            self.l2m.events.clear();
        }
        if none_good
            && ((self.band == 0 && self.am_m.state() == 2 && self.am.state() != 2)
                || (self.band == 1 && self.fm_bad_p1 >= 3)
                || self.now - self.mirror_since > MIRROR_WAIT)
        {
            self.mirror = !self.mirror;
            self.mirror_since = self.now;
            self.band = 0;
            self.lost_for = 0.0;
            self.reset_l1();
            self.fm_bad_p1 = 0;
            self.am_bad_p1 = 0;
            self.l2m.reset();
            Self::say(
                out,
                if self.mirror {
                    "HD Radio: the spectrum is mirrored (I and Q swapped), turning it round"
                } else {
                    "HD Radio: trying the spectrum the right way round"
                },
            );
        }
        if self.analog_on {
            let am =
                self.band == 2 || (self.band == 0 && self.center_hz > 0.0 && self.center_hz < 30e6);
            self.analog.process(&bb, am, &mut self.pcm);
        }
        self.work = bb;
        self.now += dt;
        self.l2.set_time(self.now);
        self.events(out);
        while self.now >= self.next_report {
            self.next_report += REPORT_SEC;
            self.report(out);
        }
    }

    pub(super) fn events(&mut self, out: &mut RxOutput) {
        let ev = std::mem::take(&mut self.l2.events);
        for e in ev {
            match e {
                L2Event::Log(s) => Self::say(out, s),
                L2Event::Psd(p) => {
                    let Some(pr) = self.l2.program(p) else {
                        continue;
                    };
                    let sig = format!("{}|{}|{}|{}", pr.title, pr.artist, pr.album, pr.genre);
                    if self.psd_sig.iter().any(|(n, s)| *n == p && *s == sig) {
                        continue;
                    }
                    self.psd_sig.retain(|(n, _)| *n != p);
                    self.psd_sig.push((p, sig));
                    let mut d = Decode::new(
                        ID,
                        format!(
                            "HD{}: {}{}",
                            p + 1,
                            pr.title,
                            if pr.artist.is_empty() {
                                String::new()
                            } else {
                                format!(" / {}", pr.artist)
                            }
                        ),
                    )
                    .field("type", "program service data")
                    .field("program", format!("HD{}", p + 1))
                    .field("title", &pr.title)
                    .field("artist", &pr.artist);
                    if !pr.album.is_empty() {
                        d = d.field("album", &pr.album);
                    }
                    if !pr.genre.is_empty() {
                        d = d.field("genre", &pr.genre);
                    }
                    if pr.xhdr_lot >= 0 {
                        d = d.field("album art LOT", pr.xhdr_lot);
                    }
                    self.decodes += 1;
                    out.decodes.push(d);
                }
                L2Event::LotDone(port, lot) => {
                    let (Some(info), Some(bytes)) =
                        (self.l2.lot_info(port, lot), self.l2.lot_bytes(port, lot))
                    else {
                        continue;
                    };
                    let what = match self
                        .l2
                        .view()
                        .programs
                        .iter()
                        .find(|p| p.art_port == port || p.logo_port == port)
                    {
                        Some(p) if p.logo_port == port => {
                            format!("HD{} station logo", p.number + 1)
                        }
                        Some(p) => format!("HD{} album art", p.number + 1),
                        None => "data service".into(),
                    };
                    let d = Decode::new(
                        ID,
                        format!("File {} ({} bytes, {})", info.name, info.size, what),
                    )
                    .field("type", "large object")
                    .field("port", format!("{port:04X}"))
                    .field("lot", lot)
                    .field("name", &info.name)
                    .field("bytes", info.size)
                    .field(
                        "mime",
                        format!("{:08X} {}", info.mime, mime_name(info.mime)),
                    )
                    .field("expires", &info.expires);
                    self.decodes += 1;
                    out.decodes.push(d);
                    if let Some((w, h, rgba)) = crate::util::decode_image(bytes) {
                        out.images.push(ImageOut {
                            key: format!("hdr_lot_{port:04x}_{lot}"),
                            title: format!("{} ({what})", info.name),
                            width: w,
                            height: h,
                            rgba,
                            partial: false,
                        });
                    }
                }
                L2Event::Alert => {
                    let v = self.l2.view();
                    if v.alert.is_empty() || self.alerts.contains(&v.alert) {
                        continue;
                    }
                    if self.alerts.len() >= 16 {
                        self.alerts.remove(0);
                    }
                    self.alerts.push(v.alert.clone());
                    self.decodes += 1;
                    out.decodes.push(
                        Decode::new(ID, format!("Emergency alert: {}", v.alert))
                            .field("type", "emergency alert")
                            .field("text", &v.alert),
                    );
                }
                L2Event::Sig => {}
            }
        }
    }

    pub(super) fn report(&mut self, out: &mut RxOutput) {
        let f = self.fm.stats();
        let a = self.am.stats();
        let is_am = self.band == 2 || (self.band == 0 && a.state > f.state);
        let s: &L1Stats = if is_am { &a } else { &f };
        let last_p1 = if is_am {
            self.am_last_p1
        } else {
            self.fm_last_p1
        };
        let t = &mut self.tel;
        t.time_sec = self.now;
        t.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        t.band = self.band;
        t.state = s.state;
        if s.state == 2 && self.now - last_p1 < 3.5 {
            t.state = 3;
        }
        t.cfo_hz = s.cfo_hz;
        t.mer_lower = s.mer_lower;
        t.mer_upper = s.mer_upper;
        t.snr_db = if s.state == 2 {
            0.5 * (s.mer_lower + s.mer_upper)
        } else {
            0.0
        };
        t.ber = s.ber;
        t.block_count = s.bc;
        t.syncs = f.syncs + a.syncs;
        t.mode = s.mode;
        t.mode_name = if s.mode < 0 {
            String::new()
        } else if is_am {
            match s.mode {
                1 => "MA1".into(),
                2 => "MA3".into(),
                _ => "MA?".into(),
            }
        } else if s.mode == 0 {
            "none".into()
        } else {
            format!("MP{}", s.mode)
        };
        t.p1_ok = self.l2.pci_ok(0);
        t.p1_bad = self.l2.pci_bad(0);
        t.p3_ok = self.l2.pci_ok(1) + self.l2.pci_ok(2);
        t.p3_bad = self.l2.pci_bad(1) + self.l2.pci_bad(2);
        t.mirrored = self.mirror;
        self.view = self.l2.view();
        if s.state == 2 && self.now >= self.next_constel && !s.constel.is_empty() {
            self.next_constel = self.now + 1.0;
            out.images
                .push(constellation(&s.constel, if is_am { 4.0 } else { 1.6 }));
        }
        self.station(out);
        self.tables(out);
    }

    /// The station decode: once the station's identity is complete (name, long name and location, or 30 s after the call sign
    /// came), and again whenever it changes. The slogan and the station message are decodes of their own.
    pub(super) fn station(&mut self, out: &mut RxOutput) {
        let v = &self.view;
        if v.call_sign.is_empty() {
            return;
        }
        let first = *self.call_first.get_or_insert(self.now);
        let sig = format!(
            "{}|{}|{}|{}|{}|{:?}",
            v.call_sign, v.station_name, v.long_name, v.country, v.facility_id, v.location
        );
        let complete =
            !v.station_name.is_empty() && !v.long_name.is_empty() && v.location.is_some();
        if sig != self.station_sig && (complete || self.now - first > 30.0) {
            self.station_sig = sig;
            let mut d = Decode::new(
                ID,
                format!(
                    "{}{}{}",
                    v.call_sign,
                    if v.station_name.is_empty() {
                        String::new()
                    } else {
                        format!(" \"{}\"", v.station_name)
                    },
                    if v.long_name.is_empty() {
                        String::new()
                    } else {
                        format!(", {}", v.long_name)
                    }
                ),
            )
            .field("type", "station")
            .field("call sign", &v.call_sign);
            for (k, val) in [
                ("name", &v.station_name),
                ("long name", &v.long_name),
                ("country", &v.country),
            ] {
                if !val.is_empty() {
                    d = d.field(k, val);
                }
            }
            if v.facility_id >= 0 {
                d = d.field("facility id", v.facility_id);
            }
            if let Some((lat, lon, alt)) = v.location {
                d = d.field("altitude (m)", alt).at(lat, lon);
            }
            self.decodes += 1;
            out.decodes.push(d);
        }
        if !v.slogan.is_empty() && v.slogan != self.slogan {
            self.slogan = v.slogan.clone();
            self.decodes += 1;
            out.decodes.push(
                Decode::new(ID, format!("{} slogan: {}", v.call_sign, v.slogan))
                    .field("type", "slogan")
                    .field("text", &v.slogan),
            );
        }
        if !v.message.is_empty() && v.message != self.message {
            self.message = v.message.clone();
            self.decodes += 1;
            out.decodes.push(
                Decode::new(ID, format!("{} message: {}", v.call_sign, v.message))
                    .field("type", "station message")
                    .field("text", &v.message),
            );
        }
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A frame seen by several demodulators is reported once (the copy with the fewest errors for AX100 Mode 6, the most blocks for Mobitex).
// Frames are named from an editable satellite table (callsign, or the tuned frequency with a matching framing). The single-framing modes
// (AX100 Mode 5 / 6, USP, NGHam, U482C, BEESAT / Mobitex) are this receiver with a framing mask.

use super::*;

impl CubesatReceiver {
    /// `mask`: the framings reported (0: all).
    pub fn new(id: ModeId, mask: u32) -> Self {
        let mut r = CubesatReceiver {
            id,
            mask: if mask == 0 {
                (1 << NUM_FRAMINGS) - 1
            } else {
                mask
            },
            fe: FmFront::new(),
            audio48: RealFir::new(lp(3300.0, 8000.0, RATE)),
            afsk: [
                Afsk1200::new(40, false, 1.0, 0.70, 0.80),
                Afsk1200::new(40, true, 0.7, 0.75, 0.85),
            ],
            paths: Vec::new(),
            framers: Vec::new(),
            more: Vec::new(),
            more_cfg: MoreConfig::default(),
            ccsds_len: 255,
            extra_baud: 0,
            sats: default_sats(),
            dial_hz: 0.0,
            recent: VecDeque::new(),
            pending: Vec::new(),
            fails: VecDeque::new(),
            found_hdlc: Vec::new(),
            found_more: Vec::new(),
            found_asm: Vec::new(),
            per_framing: [0; NUM_FRAMINGS],
            rs_fixed: 0,
            bad: 0,
            decodes: 0,
            last_good: None,
            table_dirty: false,
        };
        r.build_paths();
        r
    }

    pub(super) fn build_paths(&mut self) {
        let mut p9600 = FskPath::new(9600, 0.0, &[true]);
        p9600.lp = RealFir::new(lp(5200.0, 11_000.0, RATE));
        let mut p4800 = FskPath::new(4800, 0.0, &[true]);
        p4800.lp = RealFir::new(lp(2800.0, 6000.0, RATE));
        self.paths = vec![p9600, p4800, FskPath::new(4800, 3600.0, &[])];
        if self.extra_baud > 0 {
            // another satellite's baud rate: G3RUH and plain NRZI AX.25, and the sync word framings
            self.paths
                .push(FskPath::new(self.extra_baud, 0.0, &[true, false]));
        }
        self.framers = self
            .paths
            .iter()
            .map(|_| AsmFramer::new(self.ccsds_len))
            .collect();
        self.more = self
            .paths
            .iter()
            .map(|_| MoreHunter::new(self.more_cfg))
            .collect();
    }

    pub(super) fn wanted(&self, f: Framing) -> bool {
        self.mask & (1 << f as u32) != 0
    }

    pub(super) fn fail(&mut self, t: u64) {
        if self.fe.carrier_recent(0.2)
            && t.saturating_sub(self.fe.carrier_since) > (0.05 * RATE) as u64
        {
            self.fails.push_back(t);
            if self.fails.len() > 10_000 {
                self.fails.pop_front();
            }
        }
    }

    pub(super) fn flush(&mut self, out: &mut RxOutput) {
        let n = self.fe.n;
        while self
            .fails
            .front()
            .is_some_and(|&t| t + ((1.3 * RATE) as u64) < n)
        {
            self.fails.pop_front();
            self.bad += 1;
        }
        if self.pending.iter().any(|f| f.t + DUP_WINDOW < n) {
            let (ready, keep): (Vec<CubeFrame>, Vec<CubeFrame>) = std::mem::take(&mut self.pending)
                .into_iter()
                .partition(|f| f.t + DUP_WINDOW < n);
            self.pending = keep;
            for f in ready {
                self.report(f, out);
            }
        }
        if self.table_dirty {
            self.table_dirty = false;
            let rows = ALL_FRAMINGS
                .iter()
                .filter(|&&f| self.wanted(f))
                .map(|&f| {
                    vec![
                        f.name().to_string(),
                        self.per_framing[f as usize].to_string(),
                    ]
                })
                .collect();
            out.tables.push(TableOut {
                key: "cubesat_frames".into(),
                title: "Frames per framing".into(),
                columns: vec!["Framing".into(), "Frames".into()],
                rows,
            });
        }
    }

    pub(super) fn accept(&mut self, mut f: CubeFrame) {
        let Some(fr) = f.framing else { return };
        // a good frame explains failures of the other demodulators around it
        let t = f.t;
        self.fails.retain(|&x| x.abs_diff(t) >= (1.2 * RATE) as u64);
        if !self.wanted(fr) {
            return;
        }
        let h = hash(&f.data);
        while self
            .recent
            .front()
            .is_some_and(|&(_, x)| x + 4 * DUP_WINDOW < t)
        {
            self.recent.pop_front();
        }
        if self
            .recent
            .iter()
            .any(|&(x, tt)| x == h && tt.abs_diff(t) < DUP_WINDOW)
        {
            return;
        }
        self.recent.push_back((h, t));
        // one frame from two demodulators that lost different parts of it: keep the better copy
        if (fr == Framing::Mobitex || fr == Framing::Ax100Mode6)
            && let Some(o) = self
                .pending
                .iter_mut()
                .find(|o| o.framing == f.framing && o.t.abs_diff(t) <= DUP_WINDOW)
        {
            let better = if fr == Framing::Mobitex {
                f.data.len() > o.data.len()
            } else {
                f.rs_errors.unwrap_or(99) < o.rs_errors.unwrap_or(99)
            };
            if better {
                f.t = o.t;
                *o = f;
            }
            return;
        }
        if self.pending.len() < 256 {
            self.pending.push(f);
        }
    }

    pub(super) fn report(&mut self, f: CubeFrame, out: &mut RxOutput) {
        let Some(fr) = f.framing else { return };
        self.decodes += 1;
        self.per_framing[fr as usize] += 1;
        if f.rs_errors.is_some_and(|e| e > 0) {
            self.rs_fixed += 1;
        }
        self.last_good = Some(self.fe.n);
        self.table_dirty = true;
        // naming
        let mut sat: Option<&SatDef> = None;
        if !f.from.is_empty() {
            let c = base_call(&f.from);
            sat = self
                .sats
                .iter()
                .find(|s| !s.call.is_empty() && base_call(&s.call) == c);
        }
        if sat.is_none() && self.dial_hz > 0.0 {
            sat = self
                .sats
                .iter()
                .filter(|s| s.framing == fr)
                .map(|s| (s, (s.mhz * 1e6 - self.dial_hz).abs()))
                .filter(|&(_, d)| d < 30e3)
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(s, _)| s);
        }
        let head = format!("{} {}", fr.short(), f.baud);
        let summary = if !f.from.is_empty() && !f.to.is_empty() {
            let path = if f.path.is_empty() {
                String::new()
            } else {
                format!(",{}", f.path)
            };
            format!("{head}: {}>{}{path}: {}", f.from, f.to, ascii(&f.payload))
        } else if let Some(c) = &f.csp {
            format!(
                "{head}: CSP {} -> {} port {}: {}",
                c.src,
                c.dst,
                c.dport,
                ascii(&f.payload)
            )
        } else if !f.from.is_empty() {
            format!("{head}: {} ({}), {} bytes", f.from, f.kind, f.data.len())
        } else {
            format!("{head}: {} bytes: {}", f.data.len(), ascii(&f.payload))
        };
        let summary: String = summary.chars().take(200).collect();
        let mut d = Decode::new(self.id, summary)
            .field("framing", fr.name())
            .field("baud", f.baud);
        if let Some(s) = sat {
            d = d.field("satellite", &s.name);
            if s.norad > 0 {
                d = d.field("norad", s.norad);
            }
        }
        for (k, v) in [
            ("from", &f.from),
            ("to", &f.to),
            ("path", &f.path),
            ("type", &f.kind),
            ("validated", &f.how),
        ] {
            if !v.is_empty() {
                d = d.field(k, v);
            }
        }
        if let Some(p) = f.pid {
            d = d.field("pid", format!("0x{p:02X}"));
        }
        if let Some(c) = &f.csp {
            d = d.field("csp", c.text());
        }
        if let Some(e) = f.rs_errors {
            d = d.field("rs_errors", e);
        }
        // telemetry: the GOMX-1 beacon, or a text beacon
        let gomx = if sat.is_some_and(|s| s.norad == 39430) && f.csp.is_some() {
            crate::telem::gomx1(&f.data)
        } else {
            None
        };
        if let Some(fields) = gomx {
            d = d.field("telemetry", "GOMX-1 beacon A");
            for (k, v) in fields {
                d = d.field(k, v);
            }
        } else if let Some(t) = crate::telem::beacon_text(&f.payload) {
            d = d.field("text", t);
        }
        if let Some(s) = self.fe.snr_ema {
            d = d.field("snr_db", format!("{s:.1}"));
        }
        d = d
            .field("cfo_hz", format!("{:.0}", self.fe.cfo_hz()))
            .field("bytes", f.data.len())
            .field("hex", hex(&f.data))
            .field("ascii", ascii(&f.payload));
        out.decodes.push(d);
    }

    pub(super) fn on_hdlc(&mut self, path: usize, d: Vec<u8>, ok: bool, t: u64) {
        let baud = self.paths[path].baud;
        if ok {
            let mut f = CubeFrame {
                framing: Some(Framing::Ax25G3ruh),
                baud,
                t,
                how: "FCS".into(),
                ..CubeFrame::default()
            };
            if !ax25_fields(&d, &mut f) {
                if path == P9600 {
                    self.fail(t);
                }
                return;
            }
            f.data = d;
            self.accept(f);
            return;
        }
        // AX100 Mode 6: an RS block in the HDLC frame
        if let Some((csp, e)) = ax100_mode6_decode(&d) {
            let f = CubeFrame {
                framing: Some(Framing::Ax100Mode6),
                baud,
                t,
                rs_errors: Some(e),
                csp: parse_csp(&csp),
                payload: csp.get(4..).unwrap_or(&[]).to_vec(),
                data: csp,
                how: "Reed-Solomon".into(),
                ..CubeFrame::default()
            };
            self.accept(f);
            return;
        }
        if path == P9600 && d.len() >= 20 {
            self.fail(t);
        }
    }

    pub(super) fn on_asm(&mut self, path: usize, ev: crate::hunter::AsmEvent, t: u64) {
        if ev.golay_failed {
            self.fail(t);
            return;
        }
        let baud = self.paths[path].baud;
        let mut f = CubeFrame {
            baud,
            t,
            ..CubeFrame::default()
        };
        if ev.ccsds {
            let Some((data, e)) = ccsds_decode(&ev.body) else {
                self.fail(t);
                return;
            };
            f.framing = Some(Framing::CcsdsRs);
            f.rs_errors = Some(e);
            f.payload = data.clone();
            f.data = data;
            f.how = "Reed-Solomon".into();
        } else {
            let Some((csp, e)) = ax100_mode5_decode(&ev.body, ev.flags) else {
                self.fail(t);
                return;
            };
            f.framing = Some(Framing::Ax100Mode5);
            f.rs_errors = e;
            f.csp = parse_csp(&csp);
            f.payload = csp.get(4..).unwrap_or(&[]).to_vec();
            f.data = csp;
            f.how = if e.is_some() {
                "Golay + Reed-Solomon".into()
            } else {
                "Golay".into()
            };
        }
        self.accept(f);
    }

    pub(super) fn on_more(&mut self, path: usize, m: MoreFrame, t: u64) {
        let Some(fr) = m.framing else { return };
        let mut f = CubeFrame {
            framing: Some(fr),
            baud: self.paths[path].baud,
            t,
            rs_errors: m.rs_errors,
            payload: m.data.clone(),
            data: m.data,
            how: m.how,
            ..CubeFrame::default()
        };
        match fr {
            Framing::Usp => {
                let d = f.data.clone();
                ax25_fields(&d, &mut f);
            }
            Framing::U482c => {
                f.csp = parse_csp(&f.data);
                f.payload = f.data.get(4..).unwrap_or(&[]).to_vec();
            }
            Framing::Mobitex => {
                f.from = m.callsign;
                f.kind = m.name;
            }
            _ => {}
        }
        self.accept(f);
    }

    pub(super) fn sample(&mut self, x: Complex32) {
        let o = self.fe.sample(x);
        let t = self.fe.n;
        // AFSK 1200 on the narrow channel, 48 kHz audio
        let a = self.audio48.process_sample(o.narrow);
        if t & 1 == 0 {
            for (i, af) in self.afsk.iter_mut().enumerate() {
                if let Some(d) = af.sample(a) {
                    self.found_hdlc.push((usize::MAX - i, d, true));
                }
            }
        }
        for (pi, p) in self.paths.iter_mut().enumerate() {
            let v = match &mut p.audio {
                Some(af) => af.sample(o.wide),
                None => o.wide,
            };
            let v = p.lp.process_sample(v);
            for h in &mut p.hdlc {
                if let Some((d, ok)) = h.sample(v) {
                    self.found_hdlc.push((pi, d, ok));
                }
            }
            let locked = self.framers[pi].in_frame() || self.more[pi].busy();
            if let Some(b) = p.plain.sample(v, locked) {
                if let Some(ev) = self.framers[pi].bit(b) {
                    self.found_asm.push((pi, ev));
                }
                let mut fr = Vec::new();
                self.more[pi].push(if b != 0 { 1.0 } else { -1.0 }, &mut fr);
                self.found_more.extend(fr.into_iter().map(|f| (pi, f)));
            }
        }
        if !self.found_hdlc.is_empty() {
            for (pi, d, ok) in std::mem::take(&mut self.found_hdlc) {
                if pi >= usize::MAX - 1 {
                    let mut f = CubeFrame {
                        framing: Some(Framing::Ax25Afsk1200),
                        baud: 1200,
                        t,
                        how: "FCS".into(),
                        ..CubeFrame::default()
                    };
                    if ax25_fields(&d, &mut f) {
                        f.data = d;
                        self.accept(f);
                    } else if pi == usize::MAX {
                        self.fail(t);
                    }
                } else {
                    self.on_hdlc(pi, d, ok, t);
                }
            }
        }
        if !self.found_asm.is_empty() {
            for (pi, ev) in std::mem::take(&mut self.found_asm) {
                self.on_asm(pi, ev, t);
            }
        }
        if !self.found_more.is_empty() {
            for (pi, m) in std::mem::take(&mut self.found_more) {
                self.on_more(pi, m, t);
            }
        }
    }

    pub(super) fn concat_code_name(&self) -> &'static str {
        match self.more_cfg.concat_params.conv {
            crate::fec::ConvKind::Ccsds => "CCSDS",
            crate::fec::ConvKind::NasaDsn => "NASA-DSN",
            crate::fec::ConvKind::CcsdsUninv => "CCSDS uninverted",
            crate::fec::ConvKind::NasaDsnUninv => "NASA-DSN uninverted",
        }
    }
}

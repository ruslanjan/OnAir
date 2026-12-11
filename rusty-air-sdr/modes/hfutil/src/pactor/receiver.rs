// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PactorReceiver {
    pub fn new(variant: i32) -> Self {
        PactorReceiver {
            wanted: match variant {
                3 | 4 => variant,
                _ => 2,
            },
            usb: UsbFront::new(),
            aud: Vec::new(),
            buf: vec![0.0; (BUF_SEC * FS) as usize],
            wr: 0,
            na: 0,
            next_analysis: (EVERY_SEC * FS) as u64,
            level: -200.0,
            last: None,
            analyses: 0,
            detections: 0,
            last_variant: -1,
            last_carriers: 0,
            last_sig_time: -1e9,
            events: Vec::new(),
            out_decodes: Vec::new(),
            out_tables: false,
            decodes: 0,
        }
    }

    pub fn last(&self) -> Option<&Analysis> {
        self.last.as_ref()
    }

    pub(super) fn audio(&mut self, x: &[f32]) {
        let len = self.buf.len();
        for &v in x {
            self.buf[self.wr] = v;
            self.wr = (self.wr + 1) % len;
            self.na += 1;
            if self.na >= self.next_analysis {
                self.next_analysis = self.na + (EVERY_SEC * FS) as u64;
                self.analyse();
            }
        }
    }

    pub(super) fn analyse(&mut self) {
        let len = self.buf.len();
        let have = (self.na as usize).min(len);
        if have < (3.0 * FS) as usize {
            return;
        }
        let a: Vec<f32> = (0..have)
            .map(|i| self.buf[(self.wr + len - have + i) % len])
            .collect();
        let tt = self.na as f64 / FS;
        let mut r = pactor_dsp::analyse(&a, 0);
        if !r.found && self.wanted == 3 {
            // PACTOR-III level 1 is two carriers 120 Hz apart: the open search (as the C++) does not take it
            r = pactor_dsp::analyse(&a, 3);
        }
        self.analyses += 1;
        if r.found {
            self.detections += 1;
            if r.variant != self.last_variant || r.n_carriers != self.last_carriers {
                let text = if r.variant == 4 {
                    let con = match r.constellation {
                        0 => "unknown".to_string(),
                        16 => "QAM (estimate)".to_string(),
                        c => format!("{c}-PSK (estimate)"),
                    };
                    format!(
                        "PACTOR-IV signal: 1800 baud, centre {:.0} Hz, clock line {:.0} dB, constellation {con}",
                        r.centre_hz, r.line_db
                    )
                } else {
                    let lv = if r.level > 0 {
                        format!(", speed level {}", r.level)
                    } else {
                        String::new()
                    };
                    format!(
                        "{} signal: {} carriers{lv}, centre {:.0} Hz, spacing {:.0} Hz, {:.2} baud",
                        name(r.variant),
                        r.n_carriers,
                        r.centre_hz,
                        r.spacing_hz,
                        r.baud
                    )
                };
                let mut d = Decode::new(id_of(self.wanted), &text)
                    .field("variant", name(r.variant))
                    .field("carriers", r.n_carriers)
                    .field("centre_hz", format!("{:.1}", r.centre_hz))
                    .field("baud", format!("{:.2}", r.baud))
                    .field("time_s", format!("{tt:.1}"));
                if r.variant == 4 {
                    d = d
                        .field("constellation", r.constellation)
                        .field("clock_line_db", format!("{:.1}", r.line_db));
                } else {
                    d = d
                        .field("spacing_hz", format!("{:.1}", r.spacing_hz))
                        .field("level", r.level)
                        .field("clock_ppm", format!("{:.1}", r.clock_ppm))
                        .field("psk_order", r.car.first().map(|c| c.order).unwrap_or(0));
                    if r.frame.found {
                        d = d
                            .field("frame_symbols", r.frame.period)
                            .field("frame_s", format!("{:.2}", r.frame.period_sec))
                            .field("sync_symbols", r.frame.sync_len)
                            .field("sync_hex", &r.frame.sync_hex);
                    }
                }
                self.out_decodes.push(d);
                self.add_event(tt, text);
                self.last_variant = r.variant;
                self.last_carriers = r.n_carriers;
            }
            self.last_sig_time = tt;
        } else if self.last_variant > 0 && tt - self.last_sig_time > 12.0 {
            self.out_decodes
                .push(event_decode(id_of(self.wanted), "signal gone"));
            self.add_event(tt, "signal gone".into());
            self.last_variant = 0;
            self.last_carriers = 0;
        }
        self.last = Some(r);
        self.out_tables = true;
    }

    pub(super) fn add_event(&mut self, t: f64, s: String) {
        self.events.insert(0, (t, s));
        self.events.truncate(EVENTS_MAX);
    }

    pub(super) fn flush_out(&mut self, out: &mut RxOutput) {
        self.decodes += self.out_decodes.len() as u64;
        out.decodes.append(&mut self.out_decodes);
        if !std::mem::take(&mut self.out_tables) {
            return;
        }
        let cols = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let found = self.last.as_ref().filter(|a| a.found);
        out.tables.push(TableOut {
            key: "carriers".into(),
            title: "Carriers".into(),
            columns: cols(&["Hz", "PSK order", "Concentration", "Clock line dB"]),
            rows: found
                .map(|a| {
                    a.car
                        .iter()
                        .map(|c| {
                            vec![
                                format!("{:.1}", c.hz),
                                c.order.to_string(),
                                format!("{:.2}", c.r),
                                format!("{:.1}", c.line_db),
                            ]
                        })
                        .collect()
                })
                .unwrap_or_default(),
        });
        let mut rows = Vec::new();
        if let Some(a) = found {
            if a.variant == 4 {
                rows.push(vec!["Note".into(), a.note.clone()]);
            } else {
                rows.push(vec!["Clock".into(), format!("{:+.1} ppm", a.clock_ppm)]);
                rows.push(vec!["Symbols".into(), a.symbols.to_string()]);
                if a.frame.found {
                    rows.push(vec![
                        "Frame".into(),
                        format!(
                            "{} symbols ({:.2} s), {} copies, agreement {:.2}",
                            a.frame.period, a.frame.period_sec, a.frame.copies, a.frame.matching
                        ),
                    ]);
                    rows.push(vec![
                        "Constant part".into(),
                        format!(
                            "{} symbols at {}: {}",
                            a.frame.sync_len, a.frame.sync_pos, a.frame.sync_hex
                        ),
                    ]);
                }
                const DIG: &[u8] = b"0123456789abcdef";
                for (i, c) in a.car.iter().take(3).enumerate() {
                    let from = c.sym.len().saturating_sub(ROW_SYMS);
                    let row: String = c.sym[from..]
                        .iter()
                        .map(|&s| DIG[(s & 15) as usize] as char)
                        .collect();
                    rows.push(vec![format!("Carrier {i} steps"), row]);
                }
            }
        }
        out.tables.push(TableOut {
            key: "analysis".into(),
            title: "Analysis".into(),
            columns: cols(&["Item", "Value"]),
            rows,
        });
        out.tables.push(TableOut {
            key: "events".into(),
            title: "Events".into(),
            columns: cols(&["Time (s)", "Event"]),
            rows: self
                .events
                .iter()
                .map(|(t, s)| vec![format!("{t:.1}"), s.clone()])
                .collect(),
        });
    }

    /// The C++ pactorHfSummary.
    pub fn summary(&self) -> String {
        let nm = name(self.wanted);
        match self.last.as_ref().filter(|a| a.found) {
            Some(a) if a.variant == self.wanted && a.n_carriers > 0 => {
                if self.wanted == 4 {
                    format!(
                        "{nm}: {:.0} baud single carrier, {}",
                        a.baud,
                        if a.constellation != 0 {
                            "constellation estimated"
                        } else {
                            "constellation unknown"
                        }
                    )
                } else if a.frame.found {
                    format!(
                        "{nm}: {} carriers, frame {:.2} s",
                        a.n_carriers, a.frame.period_sec
                    )
                } else {
                    format!("{nm}: {} carriers at {:.0} baud", a.n_carriers, a.baud)
                }
            }
            Some(a) => format!("{nm}: this looks like {}", name(a.variant)),
            None => format!("{nm}: no signal"),
        }
    }
}

impl Receiver for PactorReceiver {
    fn mode(&self) -> ModeId {
        id_of(self.wanted)
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut aud = std::mem::take(&mut self.aud);
        for chunk in iq.chunks(4096) {
            let c: Vec<Complex32> = chunk.iter().map(|v| crate::common::clean(*v)).collect();
            aud.clear();
            self.usb.process(&c, &mut aud);
            self.audio(&aud);
        }
        self.aud = aud;
        self.flush_out(out);
    }
    fn status(&self) -> RxStatus {
        let a = self.last.as_ref().filter(|a| a.found);
        RxStatus {
            locked: a.is_some_and(|a| a.variant == self.wanted),
            level_db: self.level,
            snr_db: a.map(|a| a.snr_db as f32),
            text: format!(
                "{}; {} analyses, {} detections",
                self.summary(),
                self.analyses,
                self.detections
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        // after a retune: the events stay
        let events = std::mem::take(&mut self.events);
        let decodes = self.decodes;
        *self = PactorReceiver::new(self.wanted);
        self.events = events;
        self.decodes = decodes;
    }
}

pub fn receiver_ii() -> Box<dyn Receiver> {
    Box::new(PactorReceiver::new(2))
}
pub fn receiver_iii() -> Box<dyn Receiver> {
    Box::new(PactorReceiver::new(3))
}
pub fn receiver_iv() -> Box<dyn Receiver> {
    Box::new(PactorReceiver::new(4))
}

pub(super) fn make_gen(variant: i32) -> Box<dyn Generator> {
    let mut c = PactorGenCfg::new(variant);
    c.snr_db = Some(20.0);
    Box::new(PactorGen::new(c))
}
pub fn generator_ii() -> Box<dyn Generator> {
    make_gen(2)
}
pub fn generator_iii() -> Box<dyn Generator> {
    make_gen(3)
}
pub fn generator_iv() -> Box<dyn Generator> {
    make_gen(4)
}

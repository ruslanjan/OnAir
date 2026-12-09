// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CwSkimmer {
    pub fn new(in_rate: f64) -> CwSkimmer {
        let in_rate = if in_rate.is_finite() && in_rate >= BASE {
            in_rate
        } else {
            BASE
        };
        let mut s = CwSkimmer {
            in_rate,
            wide: false,
            window_hz: 7000.0,
            thr_db: 10.0,
            single: false,
            narrow: None,
            slices: Vec::new(),
            buf: Vec::new(),
            buf2: Vec::new(),
            n_in: 0,
            next_table: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            decodes: 0,
            spotted: Vec::new(),
        };
        s.build();
        s
    }

    pub fn wide(&self) -> bool {
        self.wide
    }
    pub fn window_hz(&self) -> f64 {
        self.window_hz
    }
    pub fn threshold_db(&self) -> f32 {
        self.thr_db
    }
    pub fn single(&self) -> bool {
        self.single
    }

    /// The span the wide form covers, +- Hz.
    pub fn span_half_hz(&self) -> f64 {
        let k = self.slice_count() as f64;
        k * SLICE / 2.0
    }

    pub(super) fn slice_count(&self) -> usize {
        // slices whose 12 kHz fit in 90 % of the input band
        let half = ((0.45 * self.in_rate - SLICE / 2.0) / SLICE)
            .floor()
            .max(0.0) as usize;
        2 * half + 1
    }

    pub(super) fn build(&mut self) {
        self.narrow = None;
        self.slices.clear();
        if self.wide {
            let k = self.slice_count() as isize / 2;
            for (n, j) in (-k..=k).enumerate() {
                let c = j as f64 * SLICE;
                let mut sk = Skimmer::new(c, 7000.0, (n as u32 + 1) * 100_000);
                sk.set_threshold(self.thr_db);
                self.slices.push((
                    Mixer::new(self.in_rate, -c),
                    Resampler::new(self.in_rate, BASE),
                    sk,
                    c,
                ));
            }
        } else {
            let mut sk = Skimmer::new(0.0, self.window_hz, 0);
            sk.set_threshold(self.thr_db);
            sk.set_single(self.single);
            self.narrow = Some((Resampler::new(self.in_rate, BASE), sk));
        }
    }

    pub fn reset(&mut self) {
        self.build();
        self.n_in = 0;
        self.next_table = 0;
        self.spotted.clear();
    }

    pub fn set_wide(&mut self, on: bool) {
        if on != self.wide {
            self.wide = on;
            self.build();
        }
    }
    pub fn set_window(&mut self, hz: f64) {
        self.window_hz = hz.clamp(1000.0, (0.45 * self.in_rate).min(10_000.0));
        if !self.wide {
            self.build();
        }
    }
    pub fn set_threshold(&mut self, db: f32) {
        self.thr_db = db.clamp(4.0, 30.0);
        if let Some((_, s)) = self.narrow.as_mut() {
            s.set_threshold(self.thr_db);
        }
        for s in self.slices.iter_mut() {
            s.2.set_threshold(self.thr_db);
        }
    }
    pub fn set_single(&mut self, on: bool) {
        self.single = on;
        if let Some((_, s)) = self.narrow.as_mut() {
            s.set_single(on);
        }
    }
    pub fn set_focus(&mut self, hz: f64) {
        if !hz.is_finite() {
            return;
        }
        if let Some((_, s)) = self.narrow.as_mut() {
            s.set_focus(hz);
        } else if let Some(sl) = self
            .slices
            .iter_mut()
            .min_by(|a, b| (a.3 - hz).abs().total_cmp(&(b.3 - hz).abs()))
        {
            let c = sl.3;
            sl.2.set_focus(hz - c);
        }
    }

    /// All signals (live and kept), by frequency.
    pub fn signals(&self) -> Vec<SignalInfo> {
        let mut v = Vec::new();
        if let Some((_, s)) = self.narrow.as_ref() {
            v = s.signals();
        }
        let n = self.slices.len();
        for (i, sl) in self.slices.iter().enumerate() {
            let edge = if i == 0 || i + 1 == n { 1000.0 } else { 0.0 };
            for s in sl.2.signals() {
                if (s.offset_hz - sl.3).abs() <= SLICE / 2.0 + edge {
                    v.push(s);
                }
            }
        }
        v.sort_by(|a, b| a.offset_hz.total_cmp(&b.offset_hz));
        v
    }

    pub fn focus(&self) -> Option<SignalInfo> {
        let ids: Vec<u32> = self
            .narrow
            .iter()
            .filter_map(|n| n.1.focus_id())
            .chain(self.slices.iter().filter_map(|s| s.2.focus_id()))
            .collect();
        self.signals().into_iter().find(|s| ids.contains(&s.id))
    }

    pub fn level_db(&self) -> f32 {
        self.level_db
    }

    pub fn process(&mut self, x: &[Complex32], ev: &mut Events, tables: &mut Vec<TableOut>) {
        self.buf.clear();
        for &v in x {
            let v = clean(v);
            self.power += v.norm_sqr() as f64;
            self.buf.push(v);
        }
        self.n_power += x.len() as u64;
        self.n_in += x.len() as u64;
        let edge_of = |n: usize, i: usize| if i == 0 || i + 1 == n { 1000.0 } else { 0.0 };
        if let Some((rs, sk)) = self.narrow.as_mut() {
            rs.process(&self.buf, &mut self.buf2);
            sk.process(&self.buf2, ev);
        } else {
            let n = self.slices.len();
            for (i, (mix, rs, sk, c)) in self.slices.iter_mut().enumerate() {
                let mut m = self.buf.clone();
                mix.process_in_place(&mut m);
                rs.process(&m, &mut self.buf2);
                let mut e = Events::default();
                sk.process(&self.buf2, &mut e);
                // a slice reports only its own 12 kHz (the outer ones a little more)
                let lim = SLICE / 2.0 + edge_of(n, i);
                ev.text.append(&mut e.text);
                for (call, mut info) in e.spots {
                    info.offset_hz += *c;
                    if (info.offset_hz - *c).abs() <= lim {
                        ev.spots.push((call, info));
                    }
                }
            }
        }
        // one decode per callsign and signal
        ev.spots.retain(|(call, info)| {
            if self
                .spotted
                .iter()
                .any(|(c, id)| c == call && *id == info.id)
            {
                return false;
            }
            self.spotted.push((call.clone(), info.id));
            if self.spotted.len() > 512 {
                self.spotted.remove(0);
            }
            true
        });
        self.decodes += ev.spots.len() as u64;
        if self.n_in >= self.next_table {
            self.next_table = self.n_in + self.in_rate as u64;
            if self.n_power > 0 {
                self.level_db = db(self.power / self.n_power as f64) as f32;
            }
            self.power = 0.0;
            self.n_power = 0;
            tables.push(self.table());
        }
    }

    pub(super) fn table(&self) -> TableOut {
        let rows = self
            .signals()
            .into_iter()
            .map(|s| {
                let tail: String = {
                    let c: Vec<char> = s.text.chars().collect();
                    c[c.len().saturating_sub(40)..].iter().collect()
                };
                vec![
                    format!("{:+.0}", s.offset_hz),
                    if s.wpm > 0.0 {
                        format!("{:.0}{}", s.wpm, if s.farnsworth { " F" } else { "" })
                    } else {
                        "-".into()
                    },
                    if s.live {
                        format!("{:.0}", s.snr_db)
                    } else {
                        "".into()
                    },
                    if !s.live {
                        "gone".into()
                    } else if s.key {
                        "key".into()
                    } else if s.locked {
                        "locked".into()
                    } else {
                        "listening".into()
                    },
                    s.chars.to_string(),
                    s.calls.join(" "),
                    tail,
                ]
            })
            .collect();
        TableOut {
            key: "cw-signals".into(),
            title: "CW signals".into(),
            columns: [
                "Offset Hz",
                "WPM",
                "SNR dB",
                "State",
                "Chars",
                "Calls",
                "Text",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        }
    }

    pub fn spot_decode(call: &str, s: &SignalInfo) -> Decode {
        Decode::new(
            super::super::ID,
            format!("{call} at {:+.0} Hz, {:.0} WPM", s.offset_hz, s.wpm),
        )
        .field("callsign", call)
        .field("offset_hz", format!("{:.0}", s.offset_hz))
        .field("wpm", format!("{:.0}", s.wpm))
        .field("snr_db", format!("{:.0}", s.snr_db))
        .field("signal", &s.channel)
    }
}

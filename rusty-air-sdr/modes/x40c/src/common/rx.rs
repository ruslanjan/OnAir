// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver wrapper of the decoders.

use super::*;

/// The receiver of every mode of this crate: feeds the decoder and turns its reports into the generic output.
pub struct X40Rx {
    pub(super) id: ModeId,
    pub(super) kind: Kind,
    pub(super) dec: Box<dyn Decoder>,
    pub(super) fs: f64,
    pub(super) ready: bool,
    pub(super) sink: Sink,
    pub(super) n_in: u64,
    pub(super) next_report: f64,
    pub(super) last_good: f64,
    pub(super) last_energy: f64,
    pub(super) level_db: f32,
    pub(super) decodes: u64,
    pub(super) events: VecDeque<Row>,
    pub(super) events_changed: bool,
    pub(super) headline: String,
    pub(super) scratch: Vec<C32>,
    pub(super) reports: u64,
}

impl X40Rx {
    pub fn new(id: ModeId, kind: Kind, fs: f64, mut dec: Box<dyn Decoder>) -> Self {
        let ready = dec.configure(fs);
        X40Rx {
            id,
            kind,
            dec,
            fs,
            ready,
            sink: Sink::default(),
            n_in: 0,
            next_report: 0.0,
            last_good: -1e9,
            last_energy: -1e9,
            level_db: -120.0,
            decodes: 0,
            events: VecDeque::new(),
            events_changed: false,
            headline: String::new(),
            scratch: Vec::new(),
            reports: 0,
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.fs
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        self.reports += 1;
        let mut t = Tel::default();
        self.dec.fill(&mut t);
        self.headline = t.headline.clone();
        let mut rows = vec![vec!["status".to_owned(), t.headline.clone()]];
        rows.extend(t.facts.iter().map(|(k, v)| vec![k.clone(), v.clone()]));
        out.tables.push(TableOut {
            key: format!("{}-facts", self.id.0),
            title: "Readings".to_owned(),
            columns: vec!["what".to_owned(), "value".to_owned()],
            rows,
        });
        for (i, p) in t.plots.iter().enumerate() {
            let key = format!("{}-plot{}", self.id.0, i);
            let mut rows = Vec::new();
            for (name, pts) in &p.series {
                for (x, y) in pts {
                    rows.push(vec![name.clone(), format!("{x:.3}"), format!("{y:.3}")]);
                }
            }
            out.tables.push(TableOut {
                key: key.clone(),
                title: p.title.clone(),
                columns: vec!["curve".to_owned(), p.x.clone(), p.y.clone()],
                rows,
            });
            if self.reports.is_multiple_of(4)
                && let Some(img) = render_plot(key, p)
            {
                out.images.push(img);
            }
        }
        if self.events_changed {
            self.events_changed = false;
            out.tables.push(TableOut {
                key: format!("{}-events", self.id.0),
                title: "Events".to_owned(),
                columns: ["time s", "kind", "id", "text", "level dB"]
                    .iter()
                    .map(|s| (*s).to_owned())
                    .collect(),
                rows: self
                    .events
                    .iter()
                    .map(|r| {
                        vec![
                            format!("{:.2}", r.time),
                            r.kind.clone(),
                            r.id.clone(),
                            r.text.clone(),
                            format!("{:.1}", r.level_db),
                        ]
                    })
                    .collect(),
            });
        }
    }

    pub(super) fn feed_chunk(&mut self, x: &[C32], out: &mut RxOutput) {
        self.scratch.clear();
        let mut e = 0f32;
        let mut ne = 0usize;
        for (i, v) in x.iter().enumerate() {
            let v = if v.re.is_finite() && v.im.is_finite() {
                C32::new(v.re.clamp(-1e6, 1e6), v.im.clamp(-1e6, 1e6))
            } else {
                C32::new(0.0, 0.0)
            };
            if i % 16 == 0 {
                e += v.norm_sqr();
                ne += 1;
            }
            self.scratch.push(v);
        }
        self.level_db = to_db(e / ne.max(1) as f32);
        self.sink.now = self.now();
        self.sink.good_seen = false;
        self.sink.energy_seen = false;
        let buf = std::mem::take(&mut self.scratch);
        self.dec.feed(&buf, &mut self.sink);
        self.scratch = buf;
        self.n_in += x.len() as u64;
        let now = self.now();
        if self.sink.good_seen {
            self.last_good = now;
            self.last_energy = now;
        }
        if self.sink.energy_seen {
            self.last_energy = now;
        }
        for r in self.sink.rows.drain(..) {
            match self.kind {
                Kind::Decoder => {
                    let summary = if r.id.is_empty() {
                        format!("{}: {}", r.kind, r.text)
                    } else {
                        format!("{} {}: {}", r.kind, r.id, r.text)
                    };
                    let mut d = Decode::new(self.id, summary)
                        .field("kind", &r.kind)
                        .field("id", &r.id)
                        .field("text", &r.text)
                        .field("level_db", format!("{:.1}", r.level_db))
                        .field("time_s", format!("{:.3}", r.time));
                    for (k, v) in &r.fields {
                        d = d.field(k.clone(), v);
                    }
                    out.decodes.push(d);
                    self.decodes += 1;
                }
                Kind::Measure => {
                    out.text.push(TextOut {
                        channel: "events".to_owned(),
                        text: format!("{:8.2} s  {} {}: {}\n", r.time, r.kind, r.id, r.text),
                    });
                    self.decodes += 1;
                }
            }
            self.events.push_front(r);
            if self.events.len() > MAX_EVENTS {
                self.events.pop_back();
            }
            self.events_changed = true;
        }
        if let Some(a) = self.dec.take_audio() {
            out.audio = Some(a);
        }
        if now >= self.next_report {
            self.next_report = now + REPORT_SEC;
            self.publish(out);
        }
    }
}

impl Receiver for X40Rx {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        if !self.ready || iq.is_empty() {
            return;
        }
        for c in iq.chunks(CHUNK) {
            self.feed_chunk(c, out);
        }
    }
    fn status(&self) -> RxStatus {
        let now = self.now();
        RxStatus {
            locked: now - self.last_good < DECODING_SEC,
            level_db: self.level_db,
            snr_db: if self.sink.ok > 0 {
                Some(self.sink.snr)
            } else {
                None
            },
            text: if self.headline.is_empty() {
                if now - self.last_energy < ENERGY_SEC {
                    "signal".to_owned()
                } else {
                    "no signal".to_owned()
                }
            } else {
                self.headline.clone()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.sink = Sink::default();
        self.last_good = -1e9;
        self.last_energy = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        self.dec.params()
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        self.dec.set_param(key, value)
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        self.dec.set_center_hz(center + offset);
    }
}

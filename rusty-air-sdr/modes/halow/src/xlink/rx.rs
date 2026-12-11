// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The extra links receiver, one protocol per mode: hands the input (at the PHY's own rate) to the PHY, the frames to the
//! parsers, and keeps the link list. Port of core/src/xlink/xlink_rx.cpp.

use super::ht::{HtFrame, HtRx};
use super::wfb::parse_wfb;
use super::*;
use crate::util::{Blocker, hex_compact, power_db};
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};

const BLOCK: usize = 4096;
const LINKS_MAX: usize = 64;

/// One frame for the screens.
#[derive(Clone, Debug, Default)]
pub struct Row {
    pub proto: &'static str,
    pub id: String,
    pub kind: String,
    pub detail: String,
    pub hex: String,
    /// offset from the channel centre, Hz
    pub cfo_hz: f64,
    pub snr_db: Option<f32>,
}

#[derive(Clone, Debug, Default)]
pub struct Link {
    pub proto: &'static str,
    pub id: String,
    pub count: u64,
    pub lost: u64,
    pub kind: String,
    pub detail: String,
    pub first: f64,
    pub last: f64,
    pub snr_db: Option<f32>,
}

#[derive(Clone, Copy, Default)]
struct Seq {
    last_block: u64,
    last_frag: i32,
    max_frag: i32,
    have: bool,
}

enum Engine {
    Ht(Box<HtRx>, Vec<HtFrame>),
    Npr(npr::NprRx),
    Winmor(winmor::PilotFinder),
    Mioty(Box<mioty::MiotyRx>),
    NrPlus(Box<nrplus::NrRx>),
}

pub struct XlinkReceiver {
    id: ModeId,
    fs: f64,
    tuned_hz: Option<f64>,
    eng: Engine,
    blk: Blocker,
    n_in: i64,
    rows: Vec<Row>,
    links: Vec<Link>,
    seqs: Vec<(String, Seq)>,
    n_ok: u64,
    last_good: f64,
    last_snr: Option<f32>,
    level: f32,
    tables_due: bool,
}

fn engine(id: ModeId) -> Engine {
    match id {
        WFB_ID => Engine::Ht(Box::default(), Vec::new()),
        NPR_ID => Engine::Npr(npr::NprRx::new(NPR_RATE)),
        WINMOR_ID => Engine::Winmor(winmor::PilotFinder::default()),
        MIOTY_ID => Engine::Mioty(Box::default()),
        _ => Engine::NrPlus(Box::default()),
    }
}

impl XlinkReceiver {
    pub fn new(id: ModeId) -> Self {
        XlinkReceiver {
            id,
            fs: rate_of(id),
            tuned_hz: None,
            eng: engine(id),
            blk: Blocker::default(),
            n_in: 0,
            rows: Vec::new(),
            links: Vec::new(),
            seqs: Vec::new(),
            n_ok: 0,
            last_good: -1e9,
            last_snr: None,
            level: -200.0,
            tables_due: true,
        }
    }

    /// The links heard (newest first).
    pub fn links(&self) -> &[Link] {
        &self.links
    }

    fn sec(&self) -> f64 {
        self.n_in as f64 / self.fs
    }

    fn block(&mut self, x: &[Complex32]) {
        let mut rows = std::mem::take(&mut self.rows);
        match &mut self.eng {
            Engine::Ht(h, frames) => {
                frames.clear();
                h.feed(x, frames);
                let fr = std::mem::take(frames);
                for f in &fr {
                    self.on_ht(f, &mut rows);
                }
                if let Engine::Ht(_, frames) = &mut self.eng {
                    *frames = fr;
                }
            }
            Engine::Npr(n) => n.feed(x, &mut rows),
            Engine::Winmor(w) => w.feed(x, &mut rows),
            Engine::Mioty(m) => m.feed(x, &mut rows),
            Engine::NrPlus(n) => n.feed(x, &mut rows),
        }
        self.n_in += x.len() as i64;
        self.rows = rows;
    }

    fn on_ht(&mut self, f: &HtFrame, rows: &mut Vec<Row>) {
        let w = parse_wfb(&f.mpdu);
        if !w.ok {
            return;
        }
        let hex = hex_compact(&f.mpdu[24.min(f.mpdu.len())..f.mpdu.len().min(24 + 32)]);
        let gi = if f.info.short_gi {
            "short GI"
        } else {
            "long GI"
        };
        let mut r = Row {
            proto: if w.openhd { "OpenHD" } else { "wfb-ng" },
            hex,
            cfo_hz: f.info.cfo_hz,
            snr_db: Some(f.info.snr_db),
            ..Row::default()
        };
        if w.openhd {
            r.id = format!(
                "{} port {}",
                if w.openhd_peer == 1 { "air" } else { "ground" },
                w.port
            );
            r.kind = "frame".into();
            r.detail = format!(
                "MCS {}, {gi}, nonce {}, {} bytes",
                f.info.mcs, w.nonce, w.payload
            );
            rows.push(r);
            return;
        }
        r.id = format!("link {:06X} port {}", w.link_id, w.port);
        if w.session {
            r.kind = "session".into();
            r.detail = format!(
                "MCS {}, {gi}, {} bytes, encrypted session key",
                f.info.mcs, w.payload
            );
            rows.push(r);
            return;
        }
        let i = match self.seqs.iter().position(|s| s.0 == r.id) {
            Some(i) => i,
            None => {
                if self.seqs.len() >= LINKS_MAX {
                    self.seqs.remove(0);
                }
                self.seqs.push((
                    r.id.clone(),
                    Seq {
                        last_frag: -1,
                        max_frag: -1,
                        ..Seq::default()
                    },
                ));
                self.seqs.len() - 1
            }
        };
        let s = &mut self.seqs[i].1;
        let frag = i32::from(w.fragment);
        let mut lost = 0u64;
        if s.have {
            if w.block == s.last_block && frag > s.last_frag {
                lost = (frag - s.last_frag - 1) as u64;
            } else if w.block > s.last_block
                && w.block - s.last_block < 1_000_000
                && s.max_frag >= 0
            {
                let width = (s.max_frag + 1) as u64;
                lost = (width - 1).saturating_sub(s.last_frag as u64)
                    + (w.block - s.last_block - 1) * width
                    + u64::from(w.fragment);
            }
        }
        s.have = true;
        s.last_block = w.block;
        s.last_frag = frag;
        s.max_frag = s.max_frag.max(frag);
        r.kind = "data".into();
        r.detail = format!(
            "MCS {}, {gi}, block {} fragment {}, {} bytes",
            f.info.mcs, w.block, w.fragment, w.payload
        );
        let id = r.id.clone();
        rows.push(r);
        if lost > 0 {
            rows.push(Row {
                proto: "lost",
                id,
                kind: lost.to_string(),
                ..Row::default()
            });
        }
    }

    fn emit(&mut self, out: &mut RxOutput) {
        let t = self.sec();
        for r in std::mem::take(&mut self.rows) {
            if r.proto == "lost" {
                if let Some(l) = self.links.iter_mut().find(|l| l.id == r.id) {
                    l.lost += r.kind.parse::<u64>().unwrap_or(0);
                }
                continue;
            }
            self.n_ok += 1;
            self.last_good = t;
            if r.snr_db.is_some() {
                self.last_snr = r.snr_db;
            }
            self.tables_due = true;
            let freq = match self.tuned_hz {
                Some(c) => format!("{:.4} MHz", (c + r.cfo_hz) / 1e6),
                None => format!("{:+.0} Hz", r.cfo_hz),
            };
            let mut d = Decode::new(
                self.id,
                format!("{} {} {}: {}", r.proto, r.id, r.kind, r.detail),
            )
            .field("protocol", r.proto)
            .field("id", &r.id)
            .field("type", &r.kind)
            .field("detail", &r.detail)
            .field("frequency", freq)
            .field("time_s", format!("{t:.3}"));
            if let Some(s) = r.snr_db {
                d = d.field("snr_db", format!("{s:.1}"));
            }
            if !r.hex.is_empty() {
                d = d.field("hex", &r.hex);
            }
            out.decodes.push(d);
            let i = match self
                .links
                .iter()
                .position(|l| l.proto == r.proto && l.id == r.id)
            {
                Some(i) => i,
                None => {
                    if self.links.len() >= LINKS_MAX {
                        self.links.pop();
                    }
                    self.links.insert(
                        0,
                        Link {
                            proto: r.proto,
                            id: r.id.clone(),
                            first: t,
                            ..Link::default()
                        },
                    );
                    0
                }
            };
            let l = &mut self.links[i];
            l.count += 1;
            l.kind = r.kind;
            l.detail = r.detail;
            l.last = t;
            l.snr_db = r.snr_db;
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: format!("{}_links", self.id.0),
            title: "Links".into(),
            columns: [
                "Protocol",
                "Id",
                "Frames",
                "Lost",
                "Last type",
                "Last",
                "SNR dB",
                "First s",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .links
                .iter()
                .map(|l| {
                    vec![
                        l.proto.to_string(),
                        l.id.clone(),
                        l.count.to_string(),
                        l.lost.to_string(),
                        l.kind.clone(),
                        l.detail.clone(),
                        l.snr_db.map(|s| format!("{s:.1}")).unwrap_or_default(),
                        format!("{:.1}", l.first),
                        format!("{:.1}", l.last),
                    ]
                })
                .collect(),
        });
    }

    /// End of input: what is still waiting is looked at (the mioty pattern search).
    pub fn flush(&mut self, out: &mut RxOutput) {
        if let Engine::Mioty(m) = &mut self.eng {
            m.flush(&mut self.rows);
        }
        self.emit(out);
    }
}

impl Receiver for XlinkReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = power_db(&iq[..iq.len().min(4096)]);
        }
        let mut blk = std::mem::take(&mut self.blk);
        blk.feed(iq, BLOCK, |b| self.block(b));
        self.blk = blk;
        self.emit(out);
        if self.tables_due {
            self.tables_due = false;
            self.tables(out);
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.sec() - self.last_good < 10.0,
            level_db: self.level,
            snr_db: self.last_snr,
            text: format!("{} links, {} frames", self.links.len(), self.n_ok),
            decodes: self.n_ok,
        }
    }
    fn reset(&mut self) {
        self.eng = engine(self.id);
        self.blk.clear();
        self.seqs.clear();
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        self.tuned_hz = (center > 0.0 && f.is_finite()).then_some(f);
    }
}

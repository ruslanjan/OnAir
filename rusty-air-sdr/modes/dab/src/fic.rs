// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The fast information channel (EN 300 401 clauses 5.2, 6 and 8, port of the FIC part of `core/src/dab/dab_rx.cpp`): Viterbi decoding of the four
//! FIC code words of a frame, the FIB CRC, and the ensemble tables from the FIGs (FIG 0/0 ensemble, 0/1 sub-channels, 0/2 services, 0/10 time, 0/17
//! programme type, FIG 1 labels and FIG 2 extended labels). The FIG parsers are `rusty_air_sdr_dab::fig`.

use crate::fec::*;
use rusty_air_sdr_dab::ffi_types::{Fig01Sub, Fig02Comp, Fig02Service, FigRef};
use rusty_air_sdr_dab::fig;
use std::collections::BTreeMap;

/// One sub-channel of the ensemble.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SubChannel {
    pub id: i32,
    pub start: usize,
    pub size: usize,
    pub prot: Protection,
    pub bitrate: u32,
}

impl SubChannel {
    /// "EEP 3-A", "UEP 3".
    pub fn protection_text(&self) -> String {
        if self.prot.eep {
            format!(
                "EEP {}-{}",
                self.prot.level + 1,
                if self.prot.option == 0 { 'A' } else { 'B' }
            )
        } else {
            match uep_geometry(self.prot.uep_index) {
                Some((_, _, lv)) => format!("UEP {lv}"),
                None => "UEP ?".into(),
            }
        }
    }
}

/// One service component.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Component {
    pub tmid: i32,
    pub ascty: i32,
    pub dscty: i32,
    pub sub_id: i32,
    pub primary: bool,
}

/// One service.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Service {
    pub sid: u32,
    pub label: String,
    pub comps: Vec<Component>,
    pub pty: Option<i32>,
}

impl Service {
    /// The audio component played: the primary one in stream mode, else the first audio one.
    pub fn audio(&self) -> Option<&Component> {
        self.comps
            .iter()
            .find(|c| c.tmid == 0 && c.primary)
            .or_else(|| self.comps.iter().find(|c| c.tmid == 0))
    }
}

/// What the FIC told so far.
#[derive(Clone, Debug, Default)]
pub struct Ensemble {
    pub eid: Option<u16>,
    pub label: String,
    pub subs: BTreeMap<i32, SubChannel>,
    pub services: BTreeMap<u32, Service>,
    /// Seconds since 1970 (FIG 0/10).
    pub utc: Option<i64>,
    pub fib_ok: u64,
    pub fib_bad: u64,
    /// Good FIBs of the last frame (of 12).
    pub last_ok: u32,
    fig2: BTreeMap<String, Fig2Label>,
    fig2_done: std::collections::BTreeSet<String>,
}

#[derive(Clone, Debug, Default)]
struct Fig2Label {
    toggle: i32,
    total: i32,
    ucs2: bool,
    segs: BTreeMap<i32, Vec<u8>>,
}

/// Text in a DAB character set (EBU Latin, ISO 8859-1, UCS-2, UTF-8) to clean UTF-8 (no control characters, spaces folded and trimmed).
pub fn dab_text(charset: i32, d: &[u8]) -> String {
    let mut buf = vec![0u8; d.len() * 4 + 8];
    let n = {
        let mut o = rusty_air_sdr_dvbsi::charset::Out::new(&mut buf);
        rusty_air_sdr_dvbsi::charset::dab_charset(charset, d, &mut o);
        o.len()
    };
    let mut cleaned = vec![0u8; n];
    let m = rusty_air_sdr_dvbsi::charset::clean(&buf[..n], &mut cleaned);
    if m == usize::MAX {
        return String::new();
    }
    String::from_utf8_lossy(&cleaned[..m.min(n)])
        .trim()
        .to_string()
}

/// Decodes the FIC of one frame (9216 soft bits) into FIBs and applies them.
pub struct FicDecoder {
    kept: Vec<u32>,
    vit: Viterbi,
    mother: Vec<i8>,
    bits: Vec<u8>,
}

impl Default for FicDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FicDecoder {
    pub fn new() -> Self {
        let kept = kept_positions(&fic_blocks(), 3096).unwrap_or_default();
        FicDecoder {
            kept,
            vit: Viterbi::new(),
            mother: vec![0; 3096],
            bits: Vec::new(),
        }
    }

    /// Returns the good FIBs (30 data bytes each).
    pub fn decode(&mut self, soft: &[i8]) -> (Vec<[u8; 30]>, u32) {
        let mut good = Vec::new();
        let mut bad = 0;
        if self.kept.len() != 2304 {
            return (good, 12);
        }
        for cw in 0..4 {
            let src = soft.get(cw * 2304..(cw + 1) * 2304).unwrap_or(&[]);
            self.mother.iter_mut().for_each(|v| *v = 0);
            for (k, &p) in self.kept.iter().enumerate() {
                self.mother[p as usize] = src.get(k).copied().unwrap_or(0);
            }
            self.vit.decode(&self.mother, 768, &mut self.bits);
            scramble(&mut self.bits);
            let bytes = bits_to_bytes(&self.bits);
            for f in 0..3 {
                let fib = &bytes[f * 32..f * 32 + 32];
                if crc16(&fib[..30]) == u16::from_be_bytes([fib[30], fib[31]]) {
                    let mut b = [0u8; 30];
                    b.copy_from_slice(&fib[..30]);
                    good.push(b);
                } else {
                    bad += 1;
                }
            }
        }
        (good, bad)
    }
}

impl Ensemble {
    /// Applies the FIBs of one frame.
    pub fn frame(&mut self, fibs: &[[u8; 30]], bad: u32) {
        self.fib_ok += fibs.len() as u64;
        self.fib_bad += bad as u64;
        self.last_ok = fibs.len() as u32;
        for fib in fibs {
            self.fib(fib);
        }
    }

    fn fib(&mut self, fib: &[u8; 30]) {
        let mut refs = [FigRef::default(); 32];
        let (n, _) = fig::fib_walk(fib, &mut refs);
        for r in refs.iter().take(n.min(32)) {
            let (off, len) = (r.off as usize, r.len as usize);
            let Some(d) = fib.get(off..off + len) else {
                continue;
            };
            match r.typ {
                0 => self.fig0(d),
                1 => self.fig1(d),
                2 => self.fig2(d),
                _ => {}
            }
        }
    }

    fn fig0(&mut self, d: &[u8]) {
        let Some(&h) = d.first() else { return };
        let ext = h & 31;
        // C/N = 1: the next configuration (followed once it is in force)
        if h & 0x80 != 0 && (ext == 1 || ext == 2) {
            return;
        }
        // other ensemble information
        if h & 0x40 != 0 && ext != 0 {
            return;
        }
        match ext {
            0 => {
                if let Some(eid) = fig::fig0_eid(d) {
                    let eid = eid as u16;
                    if self.eid.is_some_and(|e| e != eid) {
                        // a different ensemble on the same tuning: the tables start over
                        *self = Ensemble {
                            fib_ok: self.fib_ok,
                            fib_bad: self.fib_bad,
                            ..Default::default()
                        };
                    }
                    self.eid = Some(eid);
                }
            }
            1 => {
                let mut out = [Fig01Sub::default(); 16];
                let n = fig::fig0_subchannels(d, &mut out);
                for e in out.iter().take(n.min(16)) {
                    let prot = Protection {
                        eep: e.eep != 0,
                        option: e.option,
                        level: e.level,
                        uep_index: e.uep_index,
                    };
                    let (size, bitrate) = if prot.eep {
                        (
                            e.size as usize,
                            eep_bitrate(e.size as usize, e.option, e.level).unwrap_or(0),
                        )
                    } else if e.uep_table == 0 {
                        uep_geometry(e.uep_index)
                            .map(|(s, b, _)| (s, b))
                            .unwrap_or((0, 0))
                    } else {
                        (0, 0)
                    };
                    self.subs.insert(
                        e.id,
                        SubChannel {
                            id: e.id,
                            start: e.start as usize,
                            size,
                            prot,
                            bitrate,
                        },
                    );
                }
            }
            2 => {
                let mut sv = [Fig02Service::default(); 16];
                let mut cs = [Fig02Comp::default(); 64];
                let (ns, _) = fig::fig0_services(d, &mut sv, &mut cs);
                for s in sv.iter().take(ns.min(16)) {
                    let e = self.services.entry(s.sid).or_insert_with(|| Service {
                        sid: s.sid,
                        ..Default::default()
                    });
                    e.comps = (s.first..s.first + s.ncomp)
                        .filter_map(|i| cs.get(i as usize))
                        .map(|c| Component {
                            tmid: c.tmid,
                            ascty: c.ascty,
                            dscty: c.dscty,
                            sub_id: c.sub_id,
                            primary: c.primary != 0,
                        })
                        .collect();
                }
            }
            10 => {
                if let Some(t) = fig::fig0_time(d)
                    && t.mjd > 40587
                {
                    self.utc = Some(t.utc);
                }
            }
            17 => {
                let mut out = [rusty_air_sdr_dab::ffi_types::Fig017Pty::default(); 16];
                let n = fig::fig0_pty(d, &mut out);
                for e in out.iter().take(n.min(16)) {
                    if let Some(s) = self.services.get_mut(&e.sid)
                        && e.pty >= 0
                    {
                        s.pty = Some(e.pty);
                    }
                }
            }
            _ => {}
        }
    }

    fn fig1(&mut self, d: &[u8]) {
        let Some(l) = fig::fig1(d) else { return };
        let off = l.off as usize;
        let Some(raw) = d.get(off..off + 16) else {
            return;
        };
        let text = dab_text(l.charset, raw);
        match l.ext {
            0 if !self.fig2_done.contains("0:0") => self.label = text,
            1 | 5 => {
                let key = format!("{}:{}", l.ext, l.sid);
                let s = self.services.entry(l.sid).or_insert_with(|| Service {
                    sid: l.sid,
                    ..Default::default()
                });
                if !self.fig2_done.contains(&key) {
                    s.label = text;
                }
            }
            _ => {}
        }
    }

    fn fig2(&mut self, d: &[u8]) {
        let Some(g) = fig::fig2(d) else { return };
        if g.ext != 0 && g.ext != 1 && g.ext != 5 {
            return;
        }
        let key = format!("{}:{}", g.ext, if g.ext == 0 { 0 } else { g.sid });
        if self.fig2.len() > 256 && !self.fig2.contains_key(&key) {
            return;
        }
        let l = self.fig2.entry(key.clone()).or_default();
        if l.toggle != g.toggle || l.segs.is_empty() && l.total == 0 {
            *l = Fig2Label {
                toggle: g.toggle,
                ..Default::default()
            };
        }
        if g.seg == 0 {
            l.ucs2 = g.ucs2 != 0;
            l.total = g.total;
            if g.valid == 0 {
                return;
            }
        }
        let (o, n) = (g.text_off as usize, g.text_len as usize);
        let Some(t) = d.get(o..o + n) else { return };
        l.segs.insert(g.seg, t.to_vec());
        if l.total == 0 || l.segs.len() != l.total as usize {
            return;
        }
        let mut all = Vec::new();
        for i in 0..l.total {
            match l.segs.get(&i) {
                Some(s) => all.extend_from_slice(s),
                None => return,
            }
        }
        let text = dab_text(if l.ucs2 { 6 } else { 15 }, &all);
        if text.is_empty() {
            return;
        }
        if g.ext == 0 {
            self.label = text;
        } else {
            let s = self.services.entry(g.sid).or_insert_with(|| Service {
                sid: g.sid,
                ..Default::default()
            });
            s.label = text;
        }
        self.fig2_done.insert(key);
    }

    /// The sub-channel of the audio component of a service and whether it is DAB+.
    pub fn audio_of(&self, sid: u32) -> Option<(&SubChannel, bool)> {
        let c = self.services.get(&sid)?.audio()?;
        Some((self.subs.get(&c.sub_id)?, c.ascty == 63))
    }

    /// Ready to list: the ensemble id and at least one service with a label.
    pub fn valid(&self) -> bool {
        self.eid.is_some() && self.services.values().any(|s| !s.label.is_empty())
    }
}

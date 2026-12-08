// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! XPA (10 and 20 Bd) and XPA2 (7.8125 Bd): MFSK number-group senders on HF, received in the upper or lower sideband
//! (port of `core/src/x40/x40_rivet_xpa.cpp`). Ported from Rivet (XPA.java, XPA2.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet: the tone tables (XPA 20 tones 40 Hz apart from 520 Hz; XPA2 16 tones 15.625 Hz apart from 978 Hz), the
//! meaning of each tone (start, sync, space, end, message start, the ten digits and the "repeat the last character" tone),
//! the start-tone pattern and the message assembly (spaces, ten groups a line, the block sync 6666622662626, the break
//! 4444444444, the end of a message). New: the tone search over the whole channel (any offset, both sidebands), the matched
//! tone filters and the symbol clock (`rivet.rs`), both speeds of XPA at once, and the choice between the readings (speed,
//! sideband, tone numbering off by up to three tones) by which one forms the most five-figure groups.

use crate::common::*;
use crate::rivet::*;
use onair_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("xpa");
pub const ID2: ModeId = ModeId("xpa2");

#[derive(Clone, Copy)]
struct KindDef {
    name: &'static str,
    base: f64,
    spacing: f64,
    k: usize,
    bauds: &'static [f64],
    two: bool,
}
const XPA: KindDef = KindDef {
    name: "XPA",
    base: 520.0,
    spacing: 40.0,
    k: 20,
    bauds: &[10.0, 20.0],
    two: false,
};
const XPA2: KindDef = KindDef {
    name: "XPA2",
    base: 978.0,
    spacing: 15.625,
    k: 16,
    bauds: &[7.8125],
    two: true,
};
/// Extra filters on both sides of the table: the numbering may be off by this many tones.
const GUARD: i32 = 3;
/// Mean (e1 - e2) / (e1 + e2) of the last 16 symbols; noise gives about 0.15.
const QUALITY_OPEN: f64 = 0.25;

fn xpa_char(k: i32, prev: &str) -> String {
    match k {
        0 => "Start Low".into(),
        2 => "Sync Low".into(),
        4 => " ".into(),
        5 => "End Tone".into(),
        15 => if prev == "Sync Low" { "Sync High" } else { "9" }.into(),
        16 => "Message Start".into(),
        17 => "R".into(),
        19 => "Start High".into(),
        6..=14 => ((b'0' + (k - 6) as u8) as char).to_string(),
        _ => "UNID".into(),
    }
}

fn xpa2_char(k: i32, prev: &str) -> String {
    match k {
        0 => " ".into(),
        2 => "Sync Low".into(),
        3 => "End Tone".into(),
        // Rivet allows 1041 and 1057 Hz for the sync high
        4 | 5 => if prev == "Sync Low" { "Sync High" } else { "R" }.into(),
        6..=15 => ((b'0' + (k - 6) as u8) as char).to_string(),
        _ => "UNID".into(),
    }
}

/// One reading of the symbol stream (Rivet's displayMessage()).
struct Proto {
    two: bool,
    chain: usize,
    mirror: bool,
    corr: i32,
    pending: Vec<(&'static str, String)>,
    prev: String,
    line: String,
    groups: u32,
    wf: u32,
    in_msg: bool,
    h: [i32; 4],
}

impl Proto {
    fn new(two: bool, chain: usize, mirror: bool, corr: i32) -> Self {
        Proto {
            two,
            chain,
            mirror,
            corr,
            pending: Vec::new(),
            prev: String::new(),
            line: String::new(),
            groups: 0,
            wf: 0,
            in_msg: false,
            h: [-9; 4],
        }
    }
    fn reset(&mut self) {
        *self = Proto::new(self.two, self.chain, self.mirror, self.corr);
    }
    fn symbol(&mut self, k: i32) {
        self.h = [self.h[1], self.h[2], self.h[3], k];
        self.text(k);
        // the start tones (two low, two high) come before the traffic (XPA2's are the space and the 9)
        let hi = if self.two { 15 } else { 19 };
        if self.h == [0, 0, hi, hi] {
            self.line.clear();
            self.groups = 0;
            if !self.in_msg {
                self.emit("Start", "start tones".into());
                self.in_msg = true;
            }
        }
        if self.prev == "Sync High" {
            self.line.clear();
            self.groups = 0;
        }
    }
    fn text(&mut self, k: i32) {
        let mut t = if self.two {
            xpa2_char(k, &self.prev)
        } else {
            xpa_char(k, &self.prev)
        };
        if t == "R" && self.prev == "End Tone" {
            self.flush();
            self.emit("End", "message complete".into());
            self.prev.clear();
            self.in_msg = false;
            return;
        }
        if t == "R" {
            t = self.prev.clone();
        }
        if t == "UNID" {
            t = "?".into();
        }
        if t == "Message Start" && self.prev == "Message Start" {
            return;
        }
        if t == " " && self.prev == " " {
            return;
        }
        if t == " " && self.line.is_empty() {
            self.prev = t;
            return;
        }
        self.prev = t.clone();
        if t == "Message Start" {
            self.flush();
            self.emit("Message start", "message start".into());
            self.groups = 0;
            self.in_msg = true;
            return;
        }
        if t == "End Tone" {
            self.flush();
            self.groups = 0;
            return;
        }
        if t.is_empty()
            || matches!(
                t.as_str(),
                "Sync High" | "Sync Low" | "Start High" | "Start Low"
            )
        {
            return;
        }
        self.line.push_str(&t);
        if self.line.len() > 160 {
            // no spaces: not group traffic
            self.flush();
            self.groups = 0;
            return;
        }
        if t == " " {
            let body = &self.line[..self.line.len() - 1];
            let g = body.rsplit(' ').next().unwrap_or("");
            if g.len() == 5 && g.bytes().all(|c| c.is_ascii_digit()) {
                self.wf += 1;
            }
            self.groups += 1;
            if self.groups == 10 {
                self.flush();
                self.groups = 0;
            }
            return;
        }
        const BLOCK: &str = "6666622662626";
        const BREAK: &str = "4444444444";
        if self.line.ends_with(BLOCK) {
            self.line.truncate(self.line.len() - BLOCK.len());
            self.flush();
            self.emit("Block sync", BLOCK.into());
            self.groups = 0;
        } else if self.line.ends_with(BREAK) {
            self.line.truncate(self.line.len() - BREAK.len());
            self.flush();
            self.emit("Break", BREAK.into());
            self.groups = 0;
        }
    }
    fn flush(&mut self) {
        while self.line.ends_with(' ') {
            self.line.pop();
        }
        if !self.line.is_empty() {
            let l = std::mem::take(&mut self.line);
            self.emit("Groups", l);
        }
        self.line.clear();
    }
    fn emit(&mut self, kind: &'static str, t: String) {
        self.pending.push((kind, t));
        if self.pending.len() > 64 {
            self.pending.remove(0);
        }
    }
}

struct Chain {
    bank: ToneBank,
    clk: SymbolClock,
    q: RunMean,
    open: bool,
}

pub struct Xpa {
    k: KindDef,
    chains: Vec<Chain>,
    protos: Vec<Proto>,
    win: Option<usize>,
    groups: u32,
}

impl Xpa {
    fn new(k: KindDef) -> Self {
        Xpa {
            k,
            chains: Vec::new(),
            protos: Vec::new(),
            win: None,
            groups: 0,
        }
    }
    fn baud_name(&self, c: usize) -> String {
        let b = self.k.bauds[c];
        if b == 7.8125 {
            "7.8125 Bd".into()
        } else {
            format!("{b:.0} Bd")
        }
    }
    /// The reading with the most five-figure groups speaks once it has three and twice as many as any other.
    fn deliver(&mut self, c: &Ctx, out: &mut Sink) {
        if self.win.is_none() {
            let mut best: Option<usize> = None;
            let mut second = 0;
            for i in 0..self.protos.len() {
                let w = self.protos[i].wf;
                match best {
                    Some(b) if w <= self.protos[b].wf => second = second.max(w),
                    _ => {
                        if let Some(b) = best {
                            second = second.max(self.protos[b].wf);
                        }
                        best = Some(i);
                    }
                }
            }
            let Some(b) = best else { return };
            let bw = self.protos[b].wf;
            if bw < 3 || bw < 2 * second + 1 {
                return;
            }
            self.win = Some(b);
            for (i, p) in self.protos.iter_mut().enumerate() {
                if i != b {
                    p.pending.clear();
                }
            }
        }
        let Some(w) = self.win else { return };
        let id = format!("{} {}", self.k.name, self.baud_name(self.protos[w].chain));
        let snr = c.snr_db();
        let pend = std::mem::take(&mut self.protos[w].pending);
        for (kind, text) in pend {
            if kind == "Groups" {
                self.groups += text.matches(' ').count() as u32 + 1;
                out.good(snr, c.df);
            }
            out.row(kind, id.clone(), text, snr);
        }
        for (i, q) in self.protos.iter_mut().enumerate() {
            if i != w && q.pending.len() > 8 {
                q.pending.clear();
            }
        }
    }
}

impl ContMode for Xpa {
    fn search(&self) -> Search {
        let k = &self.k;
        Search {
            tones: (0..k.k).map(|i| k.base + i as f64 * k.spacing).collect(),
            half_w: (0.4 * k.spacing).min(k.bauds[0]),
            guard_step: k.spacing,
            guards: 2,
            min_z: 9.0,
            lo: -4500.0,
            hi: 4500.0,
            track: 0.3 * k.spacing,
            periodic: true,
            spacing: k.spacing,
            replay_sec: 16.0,
            min_ratio: 1.0,
        }
    }
    fn setup(&mut self, rate: f64) {
        let k = self.k;
        let f: Vec<f64> = (0..k.k as i32 + 2 * GUARD)
            .map(|b| k.base + (b - GUARD) as f64 * k.spacing)
            .collect();
        self.chains.clear();
        self.protos.clear();
        for (c, baud) in k.bauds.iter().enumerate() {
            let t = rate / baud;
            let mut bank = ToneBank::default();
            bank.configure(rate, &f, t.round() as usize);
            let mut clk = SymbolClock::default();
            clk.configure(t, 32, 12.0);
            self.chains.push(Chain {
                bank,
                clk,
                q: RunMean::new(16),
                open: false,
            });
            for m in [false, true] {
                for corr in -GUARD..=GUARD {
                    self.protos.push(Proto::new(k.two, c, m, corr));
                }
            }
        }
    }
    fn restart(&mut self) {
        for c in self.chains.iter_mut() {
            c.bank.reset();
            c.clk.reset();
            c.q.clear();
            c.open = false;
        }
        for p in self.protos.iter_mut() {
            p.reset();
        }
        self.win = None;
    }
    fn lost(&mut self, c: &Ctx, out: &mut Sink) {
        for p in self.protos.iter_mut() {
            p.flush();
        }
        self.deliver(c, out);
        self.win = None;
    }
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink) {
        let kk = self.k.k as i32;
        for ci in 0..self.chains.len() {
            let ch = &mut self.chains[ci];
            ch.bank.push(y);
            if !ch.clk.push(ch.bank.max_e() as f64) {
                continue;
            }
            let (b1, e1, e2) = ch.bank.best2();
            ch.q.push((e1 - e2) / (e1 + e2 + 1e-30));
            let open = ch.q.full() && ch.q.mean() >= QUALITY_OPEN;
            if !open {
                let was = ch.open;
                ch.open = false;
                if was {
                    for p in self.protos.iter_mut().filter(|p| p.chain == ci) {
                        p.flush();
                    }
                    self.deliver(c, out);
                }
                continue;
            }
            ch.open = true;
            let b1 = b1 as i32;
            for p in self.protos.iter_mut().filter(|p| p.chain == ci) {
                let n = if p.mirror {
                    (kk - 1) - (b1 - GUARD)
                } else {
                    b1 - GUARD
                };
                p.symbol(n - p.corr);
            }
            self.deliver(c, out);
        }
    }
    fn fill(&self, c: &Ctx, t: &mut Tel) {
        let name = self.k.name;
        if !c.locked {
            t.headline = if self.groups > 0 {
                format!("{name}: {} groups so far, searching", self.groups)
            } else {
                format!("searching for {name} tones")
            };
            return;
        }
        match self.win {
            None => t.headline = format!("{name} tones found (offset {:+.0} Hz), reading", c.df),
            Some(w) => {
                let p = &self.protos[w];
                t.headline = format!("{name} {}: {} groups", self.baud_name(p.chain), self.groups);
                t.fact("speed", self.baud_name(p.chain));
                t.fact(
                    "sideband",
                    if p.mirror {
                        "lower (tones reversed)"
                    } else {
                        "upper"
                    },
                );
                t.fact(
                    "tone numbering",
                    if p.corr != 0 {
                        format!("moved by {:+} tones", p.corr)
                    } else {
                        "as found".into()
                    },
                );
            }
        }
        t.fact("tone offset", format!("{:+.1} Hz", c.df));
        t.fact("signal to noise (3 kHz)", format!("{:.1} dB", c.snr_db()));
        t.fact("groups", format!("{}", self.groups));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(Continuous::new(Xpa::new(XPA))),
    ))
}
pub fn receiver2() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID2,
        Kind::Decoder,
        RATE,
        Box::new(Continuous::new(Xpa::new(XPA2))),
    ))
}

/// Tone numbers; a character equal to the one before is sent as the repeat tone.
pub fn xpa_tones(groups: &[String], two: bool) -> Vec<i32> {
    let (space, rep, end, hi, sync_hi) = if two {
        (0, 5, 3, 15, 4)
    } else {
        (4, 17, 5, 19, 15)
    };
    let mut t = Vec::new();
    for _ in 0..5 {
        t.extend([0, 0, hi, hi]);
    }
    for _ in 0..8 {
        t.extend([2, sync_hi]);
    }
    if !two {
        t.extend([16, 16]);
    }
    let (mut prev, mut prev_rep) = (0u8, false);
    let mut put = |t: &mut Vec<i32>, c: u8| {
        let tone = if c == b' ' {
            space
        } else {
            6 + (c - b'0') as i32
        };
        if c == prev && !prev_rep {
            t.push(rep);
            prev_rep = true;
        } else {
            t.push(tone);
            prev_rep = false;
        }
        prev = c;
    };
    for g in groups {
        for c in g.bytes() {
            put(&mut t, c);
        }
        put(&mut t, b' ');
    }
    t.extend([end, rep]);
    t
}

pub fn xpa_signal(groups: &[String], two: bool, baud: f64, fs: f64, p: &Path) -> Vec<C32> {
    let (base, sp) = if two { (978.0, 15.625) } else { (520.0, 40.0) };
    let seg: Vec<(f64, f64)> = xpa_tones(groups, two)
        .into_iter()
        .map(|k| (base + k as f64 * sp, 1.0 / baud))
        .collect();
    tone_seq(&seg, fs, p)
}

pub fn generator() -> Box<dyn Generator> {
    let x = xpa_signal(
        &random_groups(1, 30, false),
        false,
        20.0,
        RATE,
        &Path::at(300.0),
    );
    Box::new(LoopGen::new(ID, x, sigma_3k(12.0, RATE), 1))
}
pub fn generator2() -> Box<dyn Generator> {
    let x = xpa_signal(
        &random_groups(2, 12, false),
        true,
        7.8125,
        RATE,
        &Path::at(-200.0),
    );
    Box::new(LoopGen::new(ID2, x, sigma_3k(12.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;
    use onair_core::RxOutput;

    fn rows(o: &RxOutput, kind: &str) -> String {
        let mut s = String::new();
        for d in &o.decodes {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            if f("kind") == kind {
                s += &f("text");
                s.push('\n');
            }
        }
        s
    }
    fn id_of(o: &RxOutput) -> String {
        o.decodes
            .iter()
            .find_map(|d| d.fields.iter().find(|x| x.0 == "id").map(|x| x.1.clone()))
            .unwrap_or_default()
    }
    fn decode(two: bool, baud: f64, n: usize, p: Path, snr: f64, seed: u64) -> (usize, RxOutput) {
        let g = random_groups(seed, n, false);
        let mut x = xpa_signal(&g, two, baud, RATE, &p);
        add_noise(&mut x, sigma_3k(snr, RATE), seed + 100);
        let o = run(
            if two { receiver2() } else { receiver() }.as_mut(),
            &x,
            4096,
        );
        (groups_found(&g, &rows(&o, "Groups")), o)
    }

    #[test]
    fn xpa_both_speeds_offsets_sidebands() {
        for (baud, p) in [
            (10.0, Path::at(0.0)),
            (20.0, Path::at(437.0)),
            (
                20.0,
                Path {
                    offset: -611.0,
                    lower: true,
                    ..Default::default()
                },
            ),
            (
                10.0,
                Path {
                    offset: 250.0,
                    ppm: 300.0,
                    drift: 0.5,
                    ..Default::default()
                },
            ),
        ] {
            let (n, o) = decode(false, baud, 30, p, 10.0, 5);
            assert!(n >= 29, "{baud} {}: {n}", p.offset);
            assert_eq!(id_of(&o), format!("XPA {baud:.0} Bd"));
            assert!(rows(&o, "End").contains("message complete"));
        }
    }

    #[test]
    fn xpa_weak() {
        // 90 % of the groups at -10 dB (10 Bd) and -7 dB (20 Bd) in 3 kHz
        for (baud, snr) in [(10.0, -10.0), (20.0, -7.0)] {
            let (n, _) = decode(false, baud, 30, Path::at(120.0), snr, 9);
            assert!(n >= 27, "{baud} {snr}: {n}");
        }
    }

    #[test]
    fn xpa2_reads() {
        for p in [
            Path::at(0.0),
            Path {
                offset: 333.0,
                lower: true,
                ..Default::default()
            },
        ] {
            let (n, o) = decode(true, 7.8125, 12, p, 6.0, 3);
            assert!(n >= 11, "{}: {n}", p.offset);
            assert_eq!(id_of(&o), "XPA2 7.8125 Bd");
        }
    }

    #[test]
    fn no_false_rows_and_blocks() {
        let mut z = vec![C32::default(); (RATE * 40.0) as usize];
        add_noise(&mut z, 0.3, 4);
        assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
        assert!(run(receiver2().as_mut(), &z, 4096).decodes.is_empty());
        let mut fm = FmMod::default();
        let mut tone: Vec<C32> = (0..(RATE * 30.0) as usize)
            .map(|_| fm.step(900.0, RATE))
            .collect();
        add_noise(&mut tone, 0.1, 5);
        assert!(run(receiver().as_mut(), &tone, 4096).decodes.is_empty());

        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 25.0) as usize);
        let s = |o: &RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.decodes.is_empty());
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        robustness(receiver(), RATE);
        robustness(receiver2(), RATE);
    }
}

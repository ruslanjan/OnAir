// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[allow(clippy::too_many_arguments)]
pub(super) fn chan_step(
    c: &mut Chan,
    x: Complex32,
    decide: bool,
    floor: f64,
    max_e: f64,
    nd: i64,
    mode: i32,
    out: &mut S4481Out,
) {
    let em = c.m.step(x);
    let es = c.s.step(x);
    if !decide {
        return;
    }
    c.e = 0.995 * c.e + 0.005 * (em + es);
    // FSK keeps one tone on; a neighbour's leakage comes and goes
    c.fill = 0.995 * c.fill + 0.005 * if em + es > 0.3 * c.e { 1.0 } else { 0.0 };
    // on: well over the noise between the sub-carriers, one of the strong channels (a neighbour's leakage is about -15 dB),
    // and keyed (the single channel comes from the pair search)
    let on = c.e > 40.0 * floor && c.e > 0.3 * max_e && (c.info.n == 0 || c.fill > 0.7);
    if on != c.info.active {
        c.info.active = on;
        // in single-channel mode the sub-carrier filters next to its tones only see leakage
        if !(c.info.n != 0 && mode == 1) {
            let st = if on { "on" } else { "off" };
            out.events.push(if c.info.n != 0 {
                format!("channel {} ({:.0} Hz) {st}", c.info.n, channel_hz(c.info.n))
            } else {
                format!("single channel {st}")
            });
        }
    }
    c.info.snr_db = 10.0 * (c.e / floor + 1e-12).log10();
    if !on {
        return;
    }
    // a little hysteresis: no glitches at the edges (they would spoil the speed measured from the run lengths)
    let b = if (em - es).abs() < 0.2 * (em + es) {
        c.last_bit
    } else {
        u8::from(em > es)
    };
    c.info.bits += 1;
    // speed from the edges: the run lengths fit whole bits of the right speed
    if b != c.last_bit {
        if c.last_edge >= 0 {
            let r = (nd - c.last_edge) as f64;
            for k in 0..4 {
                let q = r / (DS / BAUDS[k]);
                let e = (q - q.round().max(1.0)).abs();
                c.run_err[k] = 0.98 * c.run_err[k] + 0.02 * e;
            }
            c.run_n = (c.run_n + 1.0).min(1e9);
        }
        c.last_edge = nd;
    }
    c.last_bit = b;
    // every speed is read at once; the first one whose characters keep framing is locked, and what it read so far is shown
    let mut text = String::new();
    for k in 0..4 {
        if let AsyncOut::Char(ch) = c.asy[k].push(nd, b) {
            if c.locked == k as i32 {
                text.push(ch as char);
            } else {
                c.pend[k].push(ch as char);
                keep_tail(&mut c.pend[k], 200);
            }
        }
    }
    if c.locked < 0 {
        // the speed that frames best, clearly (45.45 and 50 Bd frame each other now and then)
        let mut bk = 0;
        let mut bs = f64::MIN;
        for k in 0..4 {
            let sc = c.asy[k].good - 3.0 * c.asy[k].bad;
            if sc > bs {
                bs = sc;
                bk = k;
            }
        }
        if c.asy[bk].good >= 10.0 && c.asy[bk].bad < 0.35 * c.asy[bk].good {
            c.locked = bk as i32;
            text = std::mem::take(&mut c.pend[bk]) + &text;
        }
    } else if c.asy[c.locked as usize].bad > c.asy[c.locked as usize].good {
        c.locked = -1;
    }
    c.info.start_stop = c.locked >= 0;
    if c.info.start_stop {
        let k = c.locked as usize;
        c.info.baud = BAUDS[k];
        c.info.chars = c.asy[k].chars;
        c.info.framing_errors = c.asy[k].errors;
    } else if c.run_n > 20.0 {
        let mut k = 0;
        for i in 1..4 {
            if c.run_err[i] < c.run_err[k] {
                k = i;
            }
        }
        c.info.baud = if c.run_err[k] < 0.12 { BAUDS[k] } else { 0.0 };
    }
    if !text.is_empty() {
        c.info.text.push_str(&text);
        keep_tail(&mut c.info.text, 400);
        // leakage next to the other kind stays quiet
        if (c.info.n != 0 && mode != 1) || (c.info.n == 0 && mode != 2) {
            out.text.push((c.info.n, text));
        }
    }
}

// ---------------------------------------------------------------- receiver

pub struct S4481Receiver {
    pub(super) rx: S4481,
    pub(super) o: S4481Out,
    pub(super) last_ch: i32,
    pub(super) level: f32,
    pub(super) decodes: u64,
    pub(super) since_table: usize,
    pub(super) last_rows: Vec<Vec<String>>,
}

impl Default for S4481Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl S4481Receiver {
    pub fn new() -> Self {
        S4481Receiver {
            rx: S4481::new(),
            o: S4481Out::default(),
            last_ch: -1,
            level: -200.0,
            decodes: 0,
            since_table: 0,
            last_rows: Vec::new(),
        }
    }
    pub(super) fn table(&mut self, out: &mut RxOutput) {
        let rows: Vec<Vec<String>> = self
            .rx
            .channels()
            .iter()
            .map(|c| {
                vec![
                    if c.n != 0 {
                        c.n.to_string()
                    } else {
                        "single".into()
                    },
                    format!("{:.0}", c.mark_hz),
                    format!("{:.0}", c.space_hz),
                    if c.baud > 0.0 {
                        format!("{:.2}", c.baud)
                    } else {
                        "-".into()
                    },
                    if c.start_stop {
                        "text".into()
                    } else {
                        "sync".into()
                    },
                    c.chars.to_string(),
                    c.framing_errors.to_string(),
                    c.bits.to_string(),
                    format!("{:.0}", c.snr_db),
                    c.text
                        .chars()
                        .rev()
                        .take(40)
                        .collect::<String>()
                        .chars()
                        .rev()
                        .collect::<String>()
                        .replace(['\r', '\n'], " "),
                ]
            })
            .collect();
        // the bit counts change all the time: refresh on a change of anything else, or every 2 s
        let key = |r: &Vec<Vec<String>>| -> Vec<Vec<String>> {
            r.iter()
                .map(|x| {
                    x.iter()
                        .enumerate()
                        .filter(|(i, _)| *i != 7)
                        .map(|(_, v)| v.clone())
                        .collect()
                })
                .collect()
        };
        if key(&rows) == key(&self.last_rows) && self.since_table < 48_000 {
            return;
        }
        self.since_table = 0;
        self.last_rows = rows.clone();
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "STANAG 4481 channels".into(),
            columns: [
                "channel",
                "mark Hz",
                "space Hz",
                "Bd",
                "kind",
                "chars",
                "framing errors",
                "bits",
                "SNR dB",
                "last text",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for S4481Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level = level_db(iq);
        let mut buf = Vec::with_capacity(iq.len().min(4096));
        for chunk in iq.chunks(4096) {
            buf.clear();
            buf.extend(chunk.iter().map(|&v| clean(v)));
            self.rx.push(&buf, &mut self.o);
            for (ch, t) in self.o.text.drain(..) {
                let mut s = String::new();
                if ch != self.last_ch {
                    s = if ch != 0 {
                        format!("\n[ch {ch}] ")
                    } else {
                        "\n[single] ".into()
                    };
                    self.last_ch = ch;
                }
                s.push_str(&t);
                push_text(out, "rx", &s);
            }
            for e in self.o.events.drain(..) {
                out.decodes
                    .push(Decode::new(ID, e.clone()).field("event", e));
                self.decodes += 1;
            }
            self.since_table += chunk.len();
            if self.since_table >= 12_000 {
                self.table(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let ch = self.rx.channels();
        let mut m = match self.rx.mode {
            2 => "multi-channel".to_owned(),
            1 => "single channel".to_owned(),
            _ => "searching".to_owned(),
        };
        for c in &ch {
            if c.n != 0 {
                m += &format!(
                    ", ch {} {}",
                    c.n,
                    if c.start_stop { "text" } else { "sync" }
                );
            } else {
                m += &format!(
                    ", {:.0}/{:.0} Hz {}",
                    c.mark_hz,
                    c.space_hz,
                    if c.start_stop { "text" } else { "sync" }
                );
            }
            if c.baud > 0.0 {
                m += &format!(" {:.2} Bd", c.baud);
            }
        }
        let snr = ch
            .iter()
            .map(|c| c.snr_db)
            .fold(None, |a: Option<f64>, b| Some(a.map_or(b, |x| x.max(b))));
        RxStatus {
            locked: self.rx.mode != 0,
            level_db: self.level,
            snr_db: snr.filter(|v| v.is_finite()).map(|v| v as f32),
            text: format!("STANAG 4481 FSK: {m}"),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.rx = S4481::new();
        self.o = S4481Out::default();
        self.last_ch = -1;
        self.last_rows.clear();
    }
}

// ---------------------------------------------------------------- generator

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub multi: bool,
    /// Single channel: the mark tone (ends in 75 Hz), the space 850 Hz above it.
    pub single_mark_hz: f64,
    pub baud: f64,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            multi: false,
            single_mark_hz: 1275.0,
            baud: 75.0,
            lead_sec: 0.3,
            tail_sec: 0.3,
        }
    }
}

/// One channel's content: ITA2 text (start-stop), or random synchronous bits when `sync_bits` > 0 (an encrypted stream).
#[derive(Clone, Debug, Default)]
pub struct Content {
    pub n: i32,
    pub text: String,
    pub sync_bits: usize,
    pub seed: u64,
}

/// 24 kHz complex: the channels' keying for `seconds` (plus the lead and tail silence).
pub fn gen_stanag4481(c: &GenCfg, chans: &[Content], seconds: f64) -> Vec<Complex32> {
    let total = ((c.lead_sec + seconds + c.tail_sec).max(0.0) * RATE) as usize;
    let mut out = vec![Complex32::default(); total];
    let t_bit = RATE / c.baud;
    for ch in chans {
        let (fm, fs) = if c.multi {
            (channel_hz(ch.n) - 42.5, channel_hz(ch.n) + 42.5)
        } else {
            (c.single_mark_hz, c.single_mark_hz + 850.0)
        };
        // the keying as (level, length in samples)
        let mut seg: Vec<(u8, f64)> = vec![(1, 0.5 * RATE)]; // idle mark
        if ch.sync_bits > 0 {
            let mut r = Rng::new(ch.seed);
            for _ in 0..ch.sync_bits {
                seg.push(((r.next_u64() & 1) as u8, t_bit));
            }
        } else {
            let mut codes = vec![LTRS];
            let mut figs = false;
            for &x in ch.text.as_bytes() {
                ita2_code(x, &mut figs, &mut codes);
            }
            for code in codes {
                seg.push((0, t_bit));
                for i in 0..5 {
                    seg.push(((code >> i) & 1, t_bit));
                }
                seg.push((1, 1.5 * t_bit));
            }
        }
        seg.push((1, 0.3 * RATE));
        let mut t = c.lead_sec * RATE;
        let mut ph = 0.0f64;
        for (lv, len) in seg {
            let f = if lv != 0 { fm } else { fs };
            let (a, b) = (t as usize, ((t + len) as usize).min(total));
            for o in out.iter_mut().take(b).skip(a) {
                ph += 2.0 * PI * f / RATE;
                *o += Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
            ph %= 2.0 * PI;
            t += len;
        }
    }
    let g = 0.3 / (chans.len().max(1) as f32).sqrt();
    for v in out.iter_mut() {
        *v *= g;
    }
    out
}

pub const TEST_TEXT: &str =
    "ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

/// The engine test signal: multi-channel, text on channels 3 and 11, a synchronous stream on channel 7.
pub fn test_burst() -> Vec<Complex32> {
    let c = GenCfg {
        multi: true,
        ..Default::default()
    };
    gen_stanag4481(
        &c,
        &[
            Content {
                n: 3,
                text: TEST_TEXT.into(),
                sync_bits: 0,
                seed: 1,
            },
            Content {
                n: 7,
                text: String::new(),
                sync_bits: 600,
                seed: 2,
            },
            Content {
                n: 11,
                text: TEST_TEXT.into(),
                sync_bits: 0,
                seed: 3,
            },
        ],
        10.0,
    )
}

pub struct S4481Gen {
    pub(super) lg: LoopGen,
}

impl S4481Gen {
    pub fn with(
        burst: Vec<Complex32>,
        cfo_hz: f64,
        ppm: f64,
        snr_db: Option<f64>,
        seed: u64,
    ) -> Self {
        let opt = LoopOpt {
            rate: RATE,
            cfo_hz,
            ppm,
            snr_db,
            amp: 0.2,
            gap_sec: 0.5,
            seed,
        };
        S4481Gen {
            lg: LoopGen::new(burst, &opt),
        }
    }
    pub fn period(&self) -> usize {
        self.lg.period()
    }
}

impl Generator for S4481Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.lg.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(S4481Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(S4481Gen::with(test_burst(), 0.0, 0.0, Some(30.0), 1234))
}

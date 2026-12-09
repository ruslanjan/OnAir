// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoder: one channel, or a scan of the plan channels in the span.

use super::*;

// ---- the decoder: one channel, or a scan of the plan channels in the span ----

pub(super) const FFT_N: usize = 4096;

#[derive(Default)]
pub struct DcrDec {
    pub(super) fs: f64,
    pub(super) centre: f64,
    pub(super) scan: bool,
    pub(super) plan_in_span: usize,
    pub(super) cand: Vec<(&'static Channel, f64)>,
    pub(super) chans: Vec<DcrChan>,
    pub(super) acc: Vec<f32>,
    pub(super) win: Vec<f32>,
    pub(super) blk: Vec<C32>,
    pub(super) acc_blocks: usize,
    pub(super) start_of: BTreeMap<String, f64>,
    pub(super) retired_calls: u64,
    pub(super) retired_voice: u64,
    pub(super) retired_frames: u64,
    pub(super) n_in: u64,
}

impl DcrDec {
    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.fs.max(1.0)
    }

    pub(super) fn build(&mut self) {
        self.chans.clear();
        self.start_of.clear();
        self.scan = false;
        self.cand.clear();
        self.retired_calls = 0;
        self.retired_voice = 0;
        self.retired_frames = 0;
        if self.fs <= 0.0 {
            return;
        }
        if self.centre > 0.0 {
            for c in plan().iter().filter(|c| c.band == 351) {
                let off = c.hz - self.centre;
                if off.abs() < 0.42 * self.fs {
                    self.cand.push((c, off));
                }
            }
            if self.cand.len() < 2 {
                self.cand.clear();
                for c in plan().iter().filter(|c| c.band != 351) {
                    let off = c.hz - self.centre;
                    if off.abs() < 0.42 * self.fs {
                        self.cand.push((c, off));
                    }
                }
            }
        }
        self.plan_in_span = self.cand.len();
        if self.plan_in_span >= 2 && self.fs >= 100_000.0 {
            self.scan = true;
            self.acc = vec![0.0; FFT_N];
            self.acc_blocks = 0;
            self.blk.clear();
            self.win = (0..FFT_N)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FFT_N as f64).cos()) as f32)
                .collect();
            return;
        }
        if let Some(c) = DcrChan::new("", self.fs, 0.0, self.now()) {
            self.chans.push(c);
        }
    }

    pub(super) fn detect(&mut self, x: &[C32]) {
        for &s in x {
            self.blk.push(s);
            if self.blk.len() == FFT_N {
                for (v, w) in self.blk.iter_mut().zip(self.win.iter()) {
                    *v *= *w;
                }
                fftx(&mut self.blk);
                for (a, v) in self.acc.iter_mut().zip(self.blk.iter()) {
                    *a += v.norm_sqr();
                }
                self.blk.clear();
                self.acc_blocks += 1;
                if (self.acc_blocks * FFT_N) as f64 >= 0.25 * self.fs {
                    self.evaluate();
                    self.acc.fill(0.0);
                    self.acc_blocks = 0;
                }
            }
        }
    }

    pub(super) fn evaluate(&mut self) {
        let bin = self.fs / FFT_N as f64;
        let p: Vec<f64> = self
            .cand
            .iter()
            .map(|(_, off)| {
                (0..FFT_N)
                    .filter(|&k| {
                        let f = if k < FFT_N / 2 {
                            k as f64
                        } else {
                            k as f64 - FFT_N as f64
                        } * bin;
                        (f - off).abs() <= 2500.0
                    })
                    .map(|k| self.acc[k] as f64)
                    .sum()
            })
            .collect();
        if p.is_empty() {
            return;
        }
        let mut q = p.clone();
        q.sort_by(|a, b| a.total_cmp(b));
        let floor_p = q[q.len() / 5].max(1e-18);
        let now = self.now();
        for (i, (ch, off)) in self.cand.clone().into_iter().enumerate() {
            let strong = p[i] > 10.0 * floor_p;
            let have = self.chans.iter().any(|c| c.tag == ch.label);
            let cooled = self.start_of.get(&ch.label).is_none_or(|t| now - t > 20.0);
            if strong
                && !have
                && cooled
                && self.chans.len() < 8
                && let Some(c) = DcrChan::new(&ch.label, self.fs, off, now)
            {
                self.start_of.insert(ch.label.clone(), now);
                self.chans.push(c);
            }
        }
    }

    pub(super) fn prune(&mut self) {
        let now = self.now();
        let start_of = &self.start_of;
        let (mut rc, mut rv, mut rf) = (0, 0, 0);
        self.chans.retain(|c| {
            let idle =
                now - c.last_good > 8.0 && now - start_of.get(&c.tag).copied().unwrap_or(0.0) > 8.0;
            if idle && !c.call.active {
                rc += c.st.calls;
                rv += c.st.voice_frames;
                rf += c.st.frames;
                false
            } else {
                true
            }
        });
        self.retired_calls += rc;
        self.retired_voice += rv;
        self.retired_frames += rf;
    }
}

impl Decoder for DcrDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        if DcrChan::new("", fs, 0.0, 0.0).is_none() {
            return false;
        }
        self.build();
        true
    }
    fn set_center_hz(&mut self, hz: f64) {
        if hz == self.centre {
            return;
        }
        self.centre = hz;
        if self.fs > 0.0 {
            self.build();
        }
    }
    fn reset(&mut self) {
        self.n_in = 0;
        self.build();
        self.acc.fill(0.0);
        self.acc_blocks = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        if self.scan {
            self.detect(x);
        }
        for c in self.chans.iter_mut() {
            c.feed(x, out);
        }
        self.n_in += x.len() as u64;
        if self.scan {
            self.prune();
        }
    }
    fn fill(&self, t: &mut Tel) {
        let mut sum = Stats::default();
        let mut active = 0;
        let mut best: Option<&DcrChan> = None;
        for c in &self.chans {
            if c.decoding() {
                active += 1;
            }
            let s = &c.st;
            sum.frames += s.frames;
            sum.sacch_ok += s.sacch_ok;
            sum.sacch_bad += s.sacch_bad;
            sum.rich_bad += s.rich_bad;
            sum.pich_ok += s.pich_ok;
            sum.data_ok += s.data_ok;
            sum.voice_frames += s.voice_frames;
            sum.calls += s.calls;
            if best.is_none_or(|b| c.last_good > b.last_good) {
                best = Some(c);
            }
        }
        sum.calls += self.retired_calls;
        sum.voice_frames += self.retired_voice;
        sum.frames += self.retired_frames;
        let total = self.chans.len();
        match best {
            Some(b) if sum.sacch_ok + sum.pich_ok + sum.data_ok > 0 => {
                let c = &b.call;
                t.headline = if c.active {
                    format!(
                        "{}call: user code {}, manufacturer {}, {}, {} frames",
                        if self.scan && !b.tag.is_empty() {
                            format!("{}: ", b.tag)
                        } else {
                            String::new()
                        },
                        c.uc,
                        c.mfr,
                        if c.comm == 1 {
                            "privacy scrambled"
                        } else {
                            "normal"
                        },
                        c.frames
                    )
                } else {
                    format!(
                        "DCR heard on {total} channel{}: {} calls, no call now",
                        if total == 1 { "" } else { "s" },
                        sum.calls
                    )
                };
            }
            _ => {
                t.headline = if self.scan {
                    format!(
                        "scanning {} channels of the plan, no DCR frame yet",
                        self.plan_in_span
                    )
                } else {
                    "searching for a DCR frame sync (4-level FSK, 2400 Bd)".into()
                };
            }
        }
        if self.centre > 0.0 {
            t.fact(
                "channel",
                match find_channel(self.centre) {
                    Some(c) => format!("{} ({:.5} MHz)", c.label, c.hz / 1e6),
                    None => format!("{:.5} MHz (not on the DCR plan)", self.centre / 1e6),
                },
            );
        }
        t.fact(
            "mode",
            if self.scan {
                format!(
                    "scan: {} plan channels in the span, {total} with a decoder, {active} decoding",
                    self.plan_in_span
                )
            } else {
                "single channel".into()
            },
        );
        if let Some(b) = best {
            let s = &b.st;
            if s.frames > 0 {
                t.fact(
                    "deviation / polarity",
                    format!(
                        "{:.0} Hz outer, {}",
                        s.dev_hz,
                        if s.inverted { "inverted" } else { "normal" }
                    ),
                );
                t.fact("carrier offset", format!("{:+.0} Hz", s.cfo_hz));
                t.fact("bit errors", format!("{:.2} %", s.ber_pct));
            }
            if b.last_uc >= 0 {
                t.fact("last user code", b.last_uc.to_string());
            }
            if !b.last_csm.is_empty() {
                t.fact("last call sign", b.last_csm.clone());
            }
        }
        t.fact(
            "frames",
            format!(
                "{} seen, SACCH {} good / {} bad, RICH parity bad {}",
                sum.frames, sum.sacch_ok, sum.sacch_bad, sum.rich_bad
            ),
        );
        t.fact(
            "voice frames",
            format!(
                "{} counted (AMBE+2, 20 ms each); this mode shows them, it does not play audio",
                sum.voice_frames
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::<DcrDec>::default(),
    ))
}

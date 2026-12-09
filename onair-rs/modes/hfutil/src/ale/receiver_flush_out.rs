// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AleReceiver {
    pub(super) fn flush_out(&mut self, out: &mut RxOutput) {
        push_text(out, "words", &std::mem::take(&mut self.pending_words));
        for e in std::mem::take(&mut self.pending_events) {
            let mut s = format!("{} {}", e.typ, e.from);
            if !e.to.is_empty() {
                s.push_str(&format!(" -> {}", e.to));
            }
            if !e.amd.is_empty() {
                s.push_str(&format!("  AMD: {}", e.amd));
            }
            let mut d = Decode::new(ID, s)
                .field("type", &e.typ)
                .field("from", &e.from)
                .field("to", &e.to)
                .field("conclusion", if e.tis { "TIS" } else { "TWS" })
                .field("words", e.words)
                .field("ber", format!("{:.3}", e.ber))
                .field("snr_db", format!("{:.1}", e.snr_db))
                .field("cfo_hz", format!("{:.1}", e.cfo_hz))
                .field("time_s", format!("{:.3}", e.time));
            if !e.amd.is_empty() {
                d = d.field("amd", &e.amd);
            }
            if !e.cmd.is_empty() {
                d = d.field("cmd", &e.cmd);
            }
            if e.dial_hz > 0.0 {
                d = d.field("dial_hz", format!("{:.0}", e.dial_hz));
            }
            out.decodes.push(d);
            let mut t = format!("{} {}", e.typ, e.from);
            if !e.to.is_empty() {
                t.push_str(&format!(" -> {}", e.to));
            }
            if !e.amd.is_empty() {
                t.push_str(&format!("  AMD: {}", e.amd));
            }
            if !e.cmd.is_empty() {
                t.push_str(&format!("  [{}]", e.cmd));
            }
            t.push('\n');
            push_text(out, "rx", &t);
        }
        if self.stations_changed {
            self.stations_changed = false;
            out.tables.push(TableOut {
                key: "stations".into(),
                title: "ALE stations".into(),
                columns: [
                    "Address",
                    "Last heard (s)",
                    "Calls",
                    "Last type",
                    "SNR dB",
                    "BER",
                    "Dial kHz",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows: self
                    .stations
                    .iter()
                    .map(|s| {
                        vec![
                            s.address.clone(),
                            format!("{:.1}", s.last),
                            s.count.to_string(),
                            s.typ.clone(),
                            format!("{:.1}", s.snr),
                            format!("{:.3}", s.ber),
                            if s.dial > 0.0 {
                                format!("{:.1}", s.dial / 1e3)
                            } else {
                                String::new()
                            },
                        ]
                    })
                    .collect(),
            });
        }
    }
}

impl Receiver for AleReceiver {
    fn mode(&self) -> ModeId {
        ID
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
        let mut text = if self.locked {
            "ALE: receiving words".to_string()
        } else {
            "ALE: listening".to_string()
        };
        text.push_str(&format!(
            ", {} words, {} calls, tuning {:+.0} Hz",
            self.words_ok, self.calls, self.afc
        ));
        RxStatus {
            locked: self.locked,
            level_db: self.level,
            snr_db: (self.words_ok > 0).then_some(self.last_snr),
            text,
            decodes: self.calls,
        }
    }
    fn reset(&mut self) {
        // after a retune: the calls and stations stay (as the C++)
        let events = std::mem::take(&mut self.events);
        let stations = std::mem::take(&mut self.stations);
        let nets = std::mem::take(&mut self.nets);
        let learned = std::mem::take(&mut self.learned_nets);
        let (dial, calls) = (self.dial_hz, self.calls);
        *self = AleReceiver::new();
        self.events = events;
        self.stations = stations;
        self.nets = nets;
        self.learned_nets = learned;
        self.dial_hz = dial;
        self.calls = calls;
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial_hz = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

// ---- Generator ----
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GenKind {
    Sounding,
    Individual,
    Net,
    Group,
    Amd,
    AllCall,
}

#[derive(Clone, Debug)]
pub struct GenCall {
    pub kind: GenKind,
    pub from: String,
    pub to: String,
    /// Net: the members that answer; Group: the addresses called (THRU).
    pub members: Vec<String>,
    /// Amd: the message (ASCII-64).
    pub text: String,
    /// Sounding: TWS, else TIS.
    pub tws: bool,
    pub scan_words: usize,
    pub reps: usize,
    /// Individual / Amd: the called station answers and the caller acknowledges.
    pub answer: bool,
    pub lqa: bool,
}

impl GenCall {
    pub(super) fn new(kind: GenKind) -> Self {
        GenCall {
            kind,
            from: "LY2ABC".into(),
            to: "OH2XYZ".into(),
            members: vec![],
            text: String::new(),
            tws: true,
            scan_words: 6,
            reps: 4,
            answer: false,
            lqa: false,
        }
    }
}

pub(super) fn add_words(v: &mut Vec<u32>, w: &[u32], times: usize) {
    for _ in 0..times {
        v.extend_from_slice(w);
    }
}

/// The transmissions of one call (the call, then its answers), as words.
pub fn call_words(c: &GenCall) -> Vec<Vec<u32>> {
    let mut out = Vec::new();
    let mut w = Vec::new();
    match c.kind {
        GenKind::Sounding => {
            add_words(
                &mut w,
                &address_words(if c.tws { TWS } else { TIS }, &c.from),
                c.reps,
            );
            out.push(w);
        }
        GenKind::Individual | GenKind::Amd | GenKind::AllCall | GenKind::Net => {
            let to = if c.kind == GenKind::AllCall {
                "@?@"
            } else {
                c.to.as_str()
            };
            add_words(&mut w, &address_words(TO, to), c.scan_words);
            if c.lqa {
                w.push(lqa_word(2, 24, 1));
            }
            if c.kind == GenKind::Amd {
                add_words(&mut w, &amd_words(&c.text), 1);
            }
            add_words(
                &mut w,
                &address_words(if c.kind == GenKind::AllCall { TWS } else { TIS }, &c.from),
                1,
            );
            out.push(w);
            if c.kind == GenKind::Net {
                for m in &c.members {
                    let mut r = Vec::new();
                    add_words(&mut r, &address_words(TO, &c.from), 2);
                    add_words(&mut r, &address_words(TIS, m), 1);
                    out.push(r);
                }
                let mut k = Vec::new();
                add_words(&mut k, &address_words(TO, &c.to), 2);
                add_words(&mut k, &address_words(TWS, &c.from), 1);
                out.push(k);
            } else if c.answer {
                let (mut r, mut k) = (Vec::new(), Vec::new());
                add_words(&mut r, &address_words(TO, &c.from), 2);
                if c.lqa {
                    r.push(lqa_word(1, 26, 0));
                }
                add_words(&mut r, &address_words(TIS, &c.to), 1);
                out.push(r);
                add_words(&mut k, &address_words(TO, &c.to), 2);
                add_words(&mut k, &address_words(TWS, &c.from), 1);
                out.push(k);
            }
        }
        GenKind::Group => {
            for _ in 0..(c.scan_words / 2).max(1) {
                for m in &c.members {
                    add_words(&mut w, &address_words(THRU, m), 1);
                }
            }
            add_words(&mut w, &address_words(TIS, &c.from), 1);
            out.push(w);
        }
    }
    out
}

/// The test calls: a sounding, an individual call (answered, acknowledged, with LQA), a net call, an AMD message, a
/// group call and a sounding with a long address.
pub fn test_calls() -> Vec<GenCall> {
    let mut v = vec![GenCall::new(GenKind::Sounding)];
    let mut c = GenCall::new(GenKind::Individual);
    c.answer = true;
    c.lqa = true;
    v.push(c);
    let mut c = GenCall::new(GenKind::Net);
    c.from = "K1ABC".into();
    c.to = "HFN".into();
    c.members = vec!["W2XYZ".into(), "VE3ABC".into()];
    v.push(c);
    let mut c = GenCall::new(GenKind::Amd);
    c.from = "G4XYZ".into();
    c.to = "LY2ABC".into();
    c.text = "QSY 14109 USB PSE".into();
    v.push(c);
    let mut c = GenCall::new(GenKind::Group);
    c.from = "EA1ABC".into();
    c.members = vec!["F5XYZ".into(), "I2ABC".into()];
    c.scan_words = 4;
    v.push(c);
    let mut c = GenCall::new(GenKind::Sounding);
    c.from = "DL5ABCDEF".into();
    c.tws = false;
    c.reps = 3;
    v.push(c);
    v
}

/// The calls as one burst of complex baseband at `rate` (the dial at 0 Hz): 8-FSK, continuous phase, 2 ms ramps,
/// `lead` s of silence first and `gap` s between transmissions.
pub fn burst(calls: &[GenCall], rate: f64, lead: f64, gap: f64) -> Vec<Complex32> {
    let mut o = vec![Complex32::default(); (lead * rate) as usize];
    let mut ph = 0.0f64;
    for call in calls {
        for words in call_words(call) {
            let mut bits = Vec::new();
            for w in words {
                bits.extend_from_slice(&word_bits(w));
            }
            let nsym = bits.len() / 3;
            let dur = nsym as f64 / BAUD;
            let n = (dur * rate).round() as usize;
            for i in 0..n {
                let t = i as f64 / rate;
                let sym = ((t * BAUD) as usize).min(nsym - 1);
                let tb = (bits[3 * sym] << 2) | (bits[3 * sym + 1] << 1) | bits[3 * sym + 2];
                let f = TONE0 + TONE_STEP * tone(tb as i32) as f64;
                ph = (ph + 2.0 * PI * f / rate) % (2.0 * PI);
                let edge = (t.min(dur - t) / 0.002).min(1.0);
                let a = 0.5 - 0.5 * (PI * edge).cos();
                o.push(Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32));
            }
            o.extend(std::iter::repeat_n(
                Complex32::default(),
                (gap * rate) as usize,
            ));
        }
    }
    o
}

pub struct AleGen(pub(super) LoopGen);

impl AleGen {
    pub fn new(opt: &LoopOpt) -> Self {
        AleGen(LoopGen::new(burst(&test_calls(), opt.rate, 0.6, 1.2), opt))
    }
}

impl Generator for AleGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AleReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AleGen::new(&LoopOpt {
        rate: RATE,
        snr_db: Some(20.0),
        amp: 0.3,
        gap_sec: 3.0,
        ..LoopOpt::default()
    }))
}

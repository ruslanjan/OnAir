// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The test signal of an FSK mode: ITA2 text in upper case (letters and figures with shift codes); G-TOR and EFR
/// carry the text as bytes. 24 kHz complex, no noise.
pub fn gen_fsk(c: &FskGenCfg, text: &str) -> Vec<C> {
    let fs = 24_000.0;
    let mut ita = vec![31];
    {
        let mut fig = false;
        for ch in text.bytes() {
            encode_ita(ch, &mut fig, &mut ita);
        }
    }
    let mut bits: Vec<i32> = Vec::new();
    let mut baud = c.baud;
    let mut shift = c.shift;
    let centre = c.centre;
    let push_word = |bits: &mut Vec<i32>, w: i32, n: usize| {
        for i in 0..n {
            bits.push((w >> i) & 1);
        }
    };
    match c.kind {
        FskKind::ArqE | FskKind::ArqN => {
            let mut words: Vec<i32> = vec![-1; c.idle_chars];
            words.extend(&ita);
            words.extend(std::iter::repeat_n(-1, c.idle_chars));
            for (i, &wd) in words.iter().enumerate() {
                let mut w = if wd < 0 {
                    1 | (0x15 << 1)
                } else {
                    (wd & 31) << 1
                };
                if (w & 0x3F).count_ones() % 2 == 0 {
                    w |= 1 << 6;
                }
                if c.kind == FskKind::ArqE && c.cycle > 0 && i % c.cycle == c.cycle - 1 {
                    w = !w & 0x7F;
                }
                push_word(&mut bits, w, 7);
            }
        }
        FskKind::Autospec | FskKind::Spread => {
            let s = if c.kind == FskKind::Autospec {
                1
            } else {
                c.depth.max(1)
            };
            let mut chars: Vec<i32> = vec![21; c.idle_chars];
            chars.extend(&ita);
            chars.extend(std::iter::repeat_n(21, c.idle_chars));
            let n = chars.len();
            let mut stream = vec![0; n * 10 + 9 * s + 1];
            for (ch, &d) in chars.iter().enumerate() {
                let w = d | (bauer_check(d) << 5);
                for k in 0..10 {
                    stream[10 * ch + k * s] = (w >> k) & 1;
                }
            }
            bits = stream;
        }
        FskKind::GTor => {
            baud = c.gtor_baud as f64;
            shift = 170.0;
            let n_bytes = (baud * 0.24) as usize;
            let g = gtor_golay_table();
            let data = text.as_bytes();
            let payload = n_bytes.saturating_sub(3);
            let mut pos = 0;
            let mut seq: Vec<f64> = Vec::new();
            let mut fr = 0;
            while pos < data.len() || fr < 2 {
                let mut f: Vec<u8> = Vec::new();
                for _ in 0..payload {
                    f.push(if pos < data.len() { data[pos] } else { 0x1E });
                    pos += 1;
                }
                f.push((fr & 3) as u8);
                let crc = gtor_crc(&f);
                f.push((crc >> 8) as u8);
                f.push(crc as u8);
                let mut tri: Vec<i32> = Vec::new();
                for i in (0..f.len().saturating_sub(2)).step_by(3) {
                    tri.push(((f[i] as i32) << 4) | (f[i + 1] as i32 >> 4));
                    tri.push(((f[i + 1] as i32 & 15) << 8) | f[i + 2] as i32);
                }
                if c.gtor_golay {
                    for t in tri.iter_mut() {
                        *t = g[*t as usize & 0xFFF] as i32;
                    }
                }
                for b in (0..12).rev() {
                    for t in &tri {
                        seq.push(if (t >> b) & 1 != 0 { 1.0 } else { 0.0 });
                    }
                }
                for _ in 0..(baud * 0.48) as usize {
                    seq.push(-1.0);
                }
                fr += 1;
            }
            let n_sym = (fs / baud) as usize;
            let mut ph = 0.0f64;
            let mut sig = vec![C::default(); (c.lead_sec * fs) as usize];
            for &v in &seq {
                for _ in 0..n_sym {
                    if v < 0.0 {
                        sig.push(C::default());
                        continue;
                    }
                    let f = centre + if v > 0.5 { shift / 2.0 } else { -shift / 2.0 };
                    ph += 2.0 * PI * f / fs;
                    if ph > 2.0 * PI {
                        ph -= 2.0 * PI;
                    }
                    sig.push(C::new(ph.cos() as f32, ph.sin() as f32) * 0.3);
                }
            }
            sig.extend(std::iter::repeat_n(
                C::default(),
                (c.tail_sec * fs) as usize,
            ));
            return sig;
        }
        FskKind::Efr => {
            baud = 200.0;
            shift = 340.0;
            let add_byte = |bits: &mut Vec<i32>, b: i32| {
                let p = (b as u32).count_ones() as i32 & 1;
                bits.push(0);
                for i in 0..8 {
                    bits.push((b >> i) & 1);
                }
                bits.push(p);
                bits.push(1);
            };
            let msg = text.as_bytes();
            for _ in 0..2 {
                let mut payload: Vec<u8> = vec![37, 12, 34];
                payload.extend(&msg[..msg.len().min(16)]);
                bits.extend(std::iter::repeat_n(1, 30));
                add_byte(&mut bits, 0x68);
                add_byte(&mut bits, payload.len() as i32);
                add_byte(&mut bits, payload.len() as i32);
                add_byte(&mut bits, 0x68);
                let mut sum = 0i32;
                for &b in &payload {
                    add_byte(&mut bits, b as i32);
                    sum = (sum + b as i32) & 255;
                }
                add_byte(&mut bits, sum);
                add_byte(&mut bits, 0x16);
                bits.extend(std::iter::repeat_n(1, 120));
            }
        }
        FskKind::Piccolo6 | FskKind::Coquelet8 => {
            let picc = c.kind == FskKind::Piccolo6;
            let (base, sp) = if picc { (460.0, 20.0) } else { (773.0, 26.67) };
            let mut tones: Vec<f64> = Vec::new();
            let mut tone = |n: usize, t: &mut Vec<f64>| t.push(base + n as f64 * sp - centre);
            let idle = |i: usize, t: &mut Vec<f64>, tone: &mut dyn FnMut(usize, &mut Vec<f64>)| {
                if picc {
                    if i.is_multiple_of(2) {
                        tone(3, t);
                        tone(4, t);
                    } else {
                        tone(4, t);
                        tone(3, t);
                    }
                } else {
                    tone(0, t);
                    tone(7, t);
                }
            };
            for i in 0..c.idle_chars {
                idle(i, &mut tones, &mut tone);
            }
            for &v in &ita {
                if picc {
                    let (mut a, mut b) = (usize::MAX, 0);
                    if v == 31 {
                        (a, b) = (4, 5);
                    } else if v == 27 {
                        (a, b) = (5, 5);
                    } else {
                        let ch = (LTR[v as usize & 31] as char).to_string();
                        'f: for t1 in 0..6 {
                            for t2 in 0..6 {
                                if !PICC[t1][t2].is_empty() && PICC[t1][t2] == ch {
                                    (a, b) = (t1, t2);
                                    break 'f;
                                }
                            }
                        }
                    }
                    if a != usize::MAX {
                        tone(a, &mut tones);
                        tone(b, &mut tones);
                    }
                } else {
                    let mut wire = 0;
                    for i in 0..5 {
                        if v & (1 << i) != 0 {
                            wire |= 1 << (4 - i);
                        }
                    }
                    let t1 = (0..8).rfind(|&i| COQ1[i] == wire & 7).unwrap_or(0);
                    let t2 = (0..4).rfind(|&i| COQ2[i] == (wire >> 3) & 3).unwrap_or(0);
                    tone(t1, &mut tones);
                    tone(4 + t2, &mut tones);
                }
            }
            for i in 0..c.idle_chars {
                idle(i, &mut tones, &mut tone);
            }
            let mut o = vec![C::default(); (c.lead_sec * fs) as usize];
            tone_burst(centre, &tones, c.tone_ms * 1e-3, &mut o);
            o.extend(std::iter::repeat_n(
                C::default(),
                (c.tail_sec * fs) as usize,
            ));
            return o;
        }
    }
    let ns = fs / baud;
    let mut o = vec![C::default(); (c.lead_sec * fs) as usize];
    let mut ph = 0.0f64;
    let mut acc = 0.0f64;
    for &v in &bits {
        let f = centre + if v != 0 { shift / 2.0 } else { -shift / 2.0 };
        acc += ns;
        let n = acc.floor();
        acc -= n;
        for _ in 0..n as usize {
            ph += 2.0 * PI * f / fs;
            if ph > 2.0 * PI {
                ph -= 2.0 * PI;
            }
            o.push(C::new(ph.cos() as f32, ph.sin() as f32) * 0.3);
        }
    }
    o.extend(std::iter::repeat_n(
        C::default(),
        (c.tail_sec * fs) as usize,
    ));
    o
}

// ---- Receiver ----
#[derive(Clone, Debug, Default)]
pub struct FskStatus {
    /// 0 searching, 1 tones found, 2 characters decoded.
    pub state: i32,
    pub centre_hz: f64,
    pub shift_hz: f64,
    pub baud: f64,
    /// For example "cycle 8", "SPREAD 21", "200 Bd".
    pub detail: String,
    pub good: u64,
    pub bad: u64,
}

/// One EFR telegram (DIN 19244 frame) with a good checksum.
#[derive(Clone, Debug, PartialEq)]
pub struct EfrTelegram {
    pub message: u8,
    pub addr1: u8,
    pub addr2: u8,
    pub data: Vec<u8>,
}

/// A G-TOR frame with a good CRC.
#[derive(Clone, Debug, PartialEq)]
pub struct GtorFrame {
    pub baud: f64,
    pub command: &'static str,
    pub block: u8,
    pub golay: bool,
    pub inverted: bool,
    pub text: String,
}

/// What the decoder found since the last `take`.
#[derive(Default, Debug)]
pub struct FskEvents {
    pub text: String,
    pub events: Vec<String>,
    pub efr: Vec<EfrTelegram>,
    pub gtor: Vec<GtorFrame>,
}

/// Energies of the tones `f0` and `f1` (Hz) over `y[a..b]`.
pub(super) fn energies(y: &[C], a: usize, b: usize, f0: f64, f1: f64) -> (f64, f64) {
    let b = b.min(y.len());
    if a >= b {
        return (0.0, 0.0);
    }
    let w0 = C::new(
        (-2.0 * PI * f0 / FS).cos() as f32,
        (-2.0 * PI * f0 / FS).sin() as f32,
    );
    let w1 = C::new(
        (-2.0 * PI * f1 / FS).cos() as f32,
        (-2.0 * PI * f1 / FS).sin() as f32,
    );
    let (mut r0, mut r1) = (C::new(1.0, 0.0), C::new(1.0, 0.0));
    let (mut e0, mut e1) = (C::default(), C::default());
    for (i, &v) in y[a..b].iter().enumerate() {
        e0 += v * r0;
        e1 += v * r1;
        r0 *= w0;
        r1 *= w1;
        if i & 127 == 127 {
            r0 /= r0.norm();
            r1 /= r1.norm();
        }
    }
    (e0.norm_sqr() as f64, e1.norm_sqr() as f64)
}

pub struct FskRx {
    pub(super) kind: FskKind,
    pub(super) forced_baud: f64,
    pub(super) forced_shift: f64,
    pub(super) st: FskStatus,
    pub(super) dec: FirDecimator<C>,
    pub(super) dtmp: Vec<C>,
    pub(super) y: Vec<C>,
    pub(super) since_pump: usize,
    pub(super) consumed: usize,
    pub(super) fft: Option<FftC>,
    // tone search
    pub(super) f0: f64,
    pub(super) f1: f64,
    pub(super) baud: f64,
    pub(super) have_tones: bool,
    pub(super) have_mfsk: bool,
    pub(super) refined: bool,
    pub(super) mf_base: f64,
    // symbols
    pub(super) t_next: f64,
    pub(super) prev_soft: f64,
    pub(super) mbits: Vec<u8>,
    // words
    pub(super) ita: Ita2,
    pub(super) lock_off: i64,
    pub(super) lock_pol: u8,
    pub(super) lock_cycle: usize,
    pub(super) lock_phase: usize,
    pub(super) lock_depth: usize,
    pub(super) word_index: u64,
    pub(super) lock_err: f64,
    pub(super) golay: Vec<u16>,
    pub(super) efr_bytes: Vec<u8>,
    // MFSK
    pub(super) slot_tones: Vec<usize>,
    pub(super) slot_pos: usize,
    pub(super) mf_ts: f64,
    pub(super) mf_next: f64,
    pub(super) mf_ready: bool,
    pub(super) pair_phase: i32,
    pub(super) idle_run: usize,
    pub(super) ev: FskEvents,
}

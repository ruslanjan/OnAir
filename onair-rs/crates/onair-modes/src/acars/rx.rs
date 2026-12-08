// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS receiver for one channel (after core/src/acars/acars_chan.cpp and acars_rx.cpp).
//!
//! Channel filter, AM envelope with the carrier taken out, 12 kHz audio. MSK demodulator (ARINC 618: 2400
//! bit/s, 1200 and 2400 Hz, 2400 Hz when a bit equals the one before it): mix down by 1800 Hz, then MSK as
//! offset QPSK: a half-sine matched filter at the bit boundaries, a decision-directed carrier reference and
//! an early-late bit clock. Three demodulators with bit clocks a third of a bit apart run side by side; the
//! framer of each looks for SYN SYN SOH (either polarity), collects the block up to ETX / ETB and the check
//! sequence. Twins of one block from the demodulators are merged; only a block whose check sequence is right
//! (after the parity-guided repair of `onair_acars`) is output.

use super::signal::{DEL, ETB, ETX, SOH, SYN};
use onair_acars::{block, crc, label};
use onair_core::{Complex32, Decode, ModeId, RxOutput, RxStatus};
use onair_dsp::{ComplexFir, FirDecimator, Nco, fir};

const RATE: f32 = 48_000.0;
const AUDIO_RATE: f64 = 12_000.0;
const BAUD: f64 = 2400.0;
const BIT_LEN: f64 = AUDIO_RATE / BAUD;
/// Bit clock correction a bit, as a fraction of a bit at full early-late error.
const TIMING_GAIN: f64 = 0.015;
/// Memory of the carrier reference, per bit.
const REF_KEEP: f32 = 0.97;
/// Parity errors the framer lets through before it gives a block up.
const MAX_PARITY_ERR: i32 = 3;
const RING: usize = 64;
const INSTANCES: usize = 3;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum St {
    WaitSyn,
    Syn2,
    Soh,
    Text,
    Crc1,
    Crc2,
    End,
}

#[derive(Clone)]
struct RawBlock {
    txt: Vec<u8>,
    ok: bool,
    fixed_bits: i32,
    level_db: f32,
}

struct Inst {
    /// Position (audio samples) of the next bit boundary.
    t: f64,
    n: usize,
    reference: Complex32,
    prev_pos: bool,
    prev_bit: bool,
    inv: bool,
    st: St,
    outbits: u8,
    nbits: i32,
    txt: Vec<u8>,
    crc: [u8; 2],
    perr: i32,
    lvl_sum: f64,
    lvl_n: u32,
}

impl Inst {
    fn new(k: usize) -> Self {
        Inst {
            t: BIT_LEN * (1.0 + k as f64 / INSTANCES as f64),
            n: 0,
            reference: Complex32::new(1.0, 0.0),
            prev_pos: true,
            prev_bit: false,
            inv: false,
            st: St::WaitSyn,
            outbits: 0,
            nbits: 1,
            txt: Vec::with_capacity(256),
            crc: [0; 2],
            perr: 0,
            lvl_sum: 0.0,
            lvl_n: 0,
        }
    }
    fn framer_reset(&mut self) {
        self.st = St::WaitSyn;
        self.nbits = 1;
    }
}

struct Pending {
    at: i64,
    block: RawBlock,
}

pub struct AcarsReceiver {
    chan: ComplexFir,
    carrier: f32,
    dec: FirDecimator<f32>,
    dec_out: Vec<f32>,
    lo: Nco,
    bb: ComplexFir,
    ring: [Complex32; RING],
    count: i64,
    inst: Vec<Inst>,
    pending: Vec<Pending>,
    // status
    power: f64,
    /// Noise floor: the lowest power of 10 ms blocks, rising slowly.
    floor: f64,
    blk_sum: f64,
    blk_n: u32,
    good: u64,
    bad: u64,
    frames: u64,
    last_good: i64,
    snr_db: Option<f32>,
}

impl Default for AcarsReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AcarsReceiver {
    pub fn new() -> Self {
        AcarsReceiver {
            // +-2.4 kHz audio, plus up to 2 kHz of carrier offset
            chan: ComplexFir::new(fir::lowpass_taps(5_500.0 / RATE, 3_000.0 / RATE)),
            carrier: 0.0,
            dec: FirDecimator::with_taps(4, fir::lowpass_taps(4_000.0 / RATE, 2_500.0 / RATE)),
            dec_out: Vec::with_capacity(8),
            lo: Nco::new(AUDIO_RATE, -1800.0),
            bb: ComplexFir::new(fir::lowpass_taps(
                1_600.0 / AUDIO_RATE as f32,
                1_000.0 / AUDIO_RATE as f32,
            )),
            ring: [Complex32::default(); RING],
            count: 0,
            inst: (0..INSTANCES).map(Inst::new).collect(),
            pending: Vec::new(),
            power: 0.0,
            floor: 0.0,
            blk_sum: 0.0,
            blk_n: 0,
            good: 0,
            bad: 0,
            frames: 0,
            last_good: i64::MIN / 2,
            snr_db: None,
        }
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let (mut p, mut np) = (0.0f64, 0usize);
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e6 && x.im.abs() < 1e6
            {
                x
            } else {
                Complex32::default()
            };
            let pw = x.norm_sqr() as f64;
            p += pw;
            np += 1;
            self.blk_sum += pw;
            self.blk_n += 1;
            if self.blk_n == 480 {
                let m = self.blk_sum / 480.0;
                self.floor = if self.floor <= 0.0 || m < self.floor {
                    m
                } else {
                    self.floor * 1.01
                };
                self.blk_sum = 0.0;
                self.blk_n = 0;
            }
            let y = self.chan.process_sample(x);
            let env = y.norm();
            let env = if env.is_finite() { env } else { 0.0 };
            // leaky mean of the envelope (about 4 ms): the carrier, taken out of the audio
            self.carrier += (env - self.carrier) * 0.005;
            let a = env - self.carrier;
            self.dec.process(&[a], &mut self.dec_out);
            if let Some(&s) = self.dec_out.first() {
                self.audio(s, out);
            }
        }
        if np > 0 {
            let m = p / np as f64;
            self.power = if self.power > 0.0 {
                self.power + 0.1 * (m - self.power)
            } else {
                m
            };
        }
    }

    fn audio(&mut self, a: f32, out: &mut RxOutput) {
        let z0 = Complex32::new(a, 0.0) * self.lo.next_sample();
        let z = self.bb.process_sample(z0);
        self.count += 1;
        self.ring[self.count as usize % RING] = if z.re.is_finite() && z.im.is_finite() {
            z
        } else {
            Complex32::default()
        };
        for i in 0..self.inst.len() {
            self.demod(i);
        }
        // blocks are held for a moment so that the twins from the other demodulators can be compared
        let hold = (0.05 * AUDIO_RATE) as i64;
        let now = self.count;
        let mut k = 0;
        while k < self.pending.len() {
            if now - self.pending[k].at > hold {
                let p = self.pending.remove(k);
                self.output(p.block, out);
            } else {
                k += 1;
            }
        }
    }

    /// Matched-filter value at a bit boundary at audio position `t` (half-sine window two bits long).
    fn boundary(&self, t: f64) -> Complex32 {
        let mut y = Complex32::default();
        let k0 = (t - BIT_LEN).ceil() as i64;
        let k1 = (t + BIT_LEN).floor() as i64;
        for k in k0..=k1 {
            let w = (std::f64::consts::PI * (k as f64 - t) / (2.0 * BIT_LEN)).cos() as f32;
            y += self.ring[k.rem_euclid(RING as i64) as usize] * w;
        }
        y
    }

    fn demod(&mut self, i: usize) {
        let carrier = self.carrier;
        {
            let d = &mut self.inst[i];
            if matches!(d.st, St::Text | St::Crc1 | St::Crc2) {
                d.lvl_sum += carrier as f64;
                d.lvl_n += 1;
            }
        }
        let q = BIT_LEN / 4.0;
        const ROT: [Complex32; 4] = [
            Complex32::new(1.0, 0.0),
            Complex32::new(0.0, -1.0),
            Complex32::new(-1.0, 0.0),
            Complex32::new(0.0, 1.0),
        ];
        while self.inst[i].t + q + BIT_LEN + 1.0 <= self.count as f64 {
            let t = self.inst[i].t;
            let n = self.inst[i].n;
            // at the boundaries the signal alternates between the real and the imaginary axis; turned back by
            // (-j)^n it is real, and its sign flips exactly when the bit was sent as 1200 Hz
            let u = self.boundary(t) * ROT[n & 3];
            let el = self.boundary(t + q).norm();
            let ee = self.boundary(t - q).norm();
            let d = &mut self.inst[i];
            d.n = (n + 1) & 3;
            let pos = (u * d.reference.conj()).re >= 0.0;
            d.reference = d.reference * REF_KEEP + if pos { u } else { -u };
            if !(d.reference.re.is_finite() && d.reference.im.is_finite()) {
                d.reference = Complex32::new(1.0, 0.0);
            }
            let e = ((el - ee) / (el + ee + 1e-12)) as f64;
            let e = if e.is_finite() { e } else { 0.0 };
            d.t += BIT_LEN * (1.0 + TIMING_GAIN * e);
            if pos != d.prev_pos {
                d.prev_bit = !d.prev_bit;
            }
            d.prev_pos = pos;
            let bit = d.prev_bit != d.inv;
            self.put_bit(i, bit);
        }
    }

    fn put_bit(&mut self, i: usize, bit: bool) {
        let d = &mut self.inst[i];
        d.outbits >>= 1;
        if bit {
            d.outbits |= 0x80;
        }
        d.nbits -= 1;
        if d.nbits <= 0 {
            self.byte_ready(i);
        }
    }

    fn byte_ready(&mut self, i: usize) {
        let d = &mut self.inst[i];
        let r = d.outbits;
        match d.st {
            St::WaitSyn => {
                if r == SYN {
                    d.st = St::Syn2;
                    d.nbits = 8;
                } else if r == !SYN {
                    d.inv = !d.inv;
                    d.st = St::Syn2;
                    d.nbits = 8;
                } else {
                    d.nbits = 1;
                }
            }
            St::Syn2 => {
                if r == SYN {
                    d.st = St::Soh;
                    d.nbits = 8;
                } else if r == !SYN {
                    d.inv = !d.inv;
                    d.nbits = 8;
                } else {
                    d.framer_reset();
                }
            }
            St::Soh => {
                if r == SOH {
                    d.st = St::Text;
                    d.nbits = 8;
                    d.txt.clear();
                    d.perr = 0;
                    d.lvl_sum = 0.0;
                    d.lvl_n = 0;
                    if i == 0 {
                        self.frames += 1;
                    }
                } else {
                    d.framer_reset();
                }
            }
            St::Text => {
                d.txt.push(r);
                if !crc::parity_ok(r) {
                    d.perr += 1;
                    if d.perr > MAX_PARITY_ERR + 1 {
                        d.framer_reset();
                        return;
                    }
                }
                if r == ETX || r == ETB {
                    d.st = St::Crc1;
                    d.nbits = 8;
                } else if d.txt.len() > 20 && r == DEL {
                    // the suffix was lost: the check bytes sit just before the DEL
                    let n = d.txt.len() - 3;
                    d.crc = [d.txt[n], d.txt[n + 1]];
                    d.txt.truncate(n);
                    self.finish(i);
                } else if d.txt.len() > 240 {
                    d.framer_reset();
                } else {
                    d.nbits = 8;
                }
            }
            St::Crc1 => {
                d.crc[0] = r;
                d.st = St::Crc2;
                d.nbits = 8;
            }
            St::Crc2 => {
                d.crc[1] = r;
                self.finish(i);
            }
            St::End => {
                d.framer_reset();
                d.nbits = 8;
            }
        }
    }

    fn finish(&mut self, i: usize) {
        let now = self.count;
        let d = &mut self.inst[i];
        let mut txt = std::mem::take(&mut d.txt);
        let rep = check_and_repair(&mut txt, d.crc);
        let level_db = if d.lvl_n > 0 {
            20.0 * ((d.lvl_sum / d.lvl_n as f64) as f32).max(1e-6).log10()
        } else {
            -120.0
        };
        let b = RawBlock {
            txt,
            ok: rep.is_some(),
            fixed_bits: rep.unwrap_or(0),
            level_db,
        };
        d.st = St::End;
        d.nbits = 8;
        d.txt = Vec::with_capacity(256);
        // the same block from another demodulator: keep the better one
        let near = (0.03 * AUDIO_RATE) as i64;
        if let Some(p) = self.pending.iter_mut().find(|p| (p.at - now).abs() <= near) {
            if (!p.block.ok && b.ok) || (p.block.ok && b.ok && b.fixed_bits < p.block.fixed_bits) {
                p.block = b;
            }
            return;
        }
        self.pending.push(Pending { at: now, block: b });
    }

    fn output(&mut self, b: RawBlock, out: &mut RxOutput) {
        if !b.ok {
            self.bad += 1;
            return;
        }
        let plain: Vec<u8> = b.txt.iter().map(|c| c & 0x7f).collect();
        let mut decoded = vec![0u8; block::DECODED_CAP];
        let (f, dl) = block::parse(&plain, &mut decoded);
        if f.stage == block::Stage::Rejected || f.stage == block::Stage::Header {
            self.bad += 1;
            return;
        }
        self.good += 1;
        self.last_good = self.count;
        // carrier power over the noise floor of the whole 48 kHz input
        if self.floor > 0.0 {
            let snr = b.level_db - 10.0 * (self.floor as f32).log10();
            if snr.is_finite() {
                self.snr_db = Some(snr);
            }
        }
        let s = |v: &[u8]| String::from_utf8_lossy(v).into_owned();
        let reg_raw = s(&plain[1..8]).replace(|c: char| c.is_control(), ".");
        let reg = s(&f.reg[..f.reg_len]);
        let lab = s(&f.label);
        let text = s(&f.text[..f.text_len]);
        let one_line: String = text
            .chars()
            .map(|c| if c.is_control() { ' ' } else { c })
            .collect();
        let one_line = one_line.split_whitespace().collect::<Vec<_>>().join(" ");
        let short: String = if one_line.chars().count() > 80 {
            one_line.chars().take(77).collect::<String>() + "..."
        } else {
            one_line
        };
        let flight = if f.has_msg_num {
            s(&f.flight_id)
        } else {
            String::new()
        };
        let mut summary = format!("MODE {} {} label {}", f.mode as char, reg_raw, lab);
        if !flight.is_empty() {
            summary.push_str(&format!(" flight {flight}"));
        }
        if f.stage == block::Stage::NoText {
            summary.push_str(" (no text)");
        } else if !short.is_empty() {
            summary.push_str(&format!(": {short}"));
        }
        let label_name = label::label_text(f.label[0], f.label[1])
            .trim_end_matches('\0')
            .to_string();
        let mut d = Decode::new(ModeId::Acars, summary)
            .field("mode", f.mode as char)
            .field("reg", reg)
            .field("label", &lab)
            .field("label_name", label_name)
            .field("block_id", f.block_id as char)
            .field("direction", if f.downlink { "downlink" } else { "uplink" })
            .field("ack", f.ack as char)
            .field("final", f.final_block);
        if f.has_msg_num {
            d = d
                .field("msg_num", format!("{}{}", s(&f.msg_num), f.msg_seq as char))
                .field("flight", flight);
        }
        d = d.field("text", text);
        if dl > 0 {
            d = d.field("decoded", s(&decoded[..dl.min(decoded.len())]));
        }
        if b.fixed_bits > 0 {
            d = d.field("repaired_bits", b.fixed_bits);
        }
        d = d.field("level_db", format!("{:.1}", b.level_db));
        out.decodes.push(d);
    }

    pub fn status(&self) -> RxStatus {
        let level_db = if self.power > 0.0 {
            10.0 * self.power.log10()
        } else {
            -200.0
        } as f32;
        let locked = self
            .inst
            .iter()
            .any(|d| matches!(d.st, St::Text | St::Crc1 | St::Crc2))
            || self.count - self.last_good < (2.0 * AUDIO_RATE) as i64;
        RxStatus {
            locked,
            level_db,
            snr_db: self.snr_db,
            text: format!(
                "{} blocks, {} failed the check, {} frames started",
                self.good, self.bad, self.frames
            ),
            decodes: self.good,
        }
    }
}

/// The check of a block, with a cautious repair. `txt`: the bytes after SOH up to and including the suffix
/// (parity bits on); `check`: the two check bytes. Returns the number of bits repaired, or None when the
/// block is not good.
///
/// `onair_acars::repair::repair_block` (the acarsdec rule) tries every bit of up to 3 bytes with a parity
/// error, any two bits of one byte, and also accepts a residue that a check-byte error would leave: at
/// 0 dB it turned about one bad block in eight into a wrong "good" one. Here only the errors the MSK
/// demodulator makes repair: one bit (it shows as one parity error) or two adjacent bits (a wrong tone
/// flips two neighbouring bits after the differential decoding: in one byte the parity does not see it,
/// across two bytes it shows as two parity errors), in the text or in the check bytes. About one bad block
/// in 150 still passes as good.
pub(crate) fn check_and_repair(txt: &mut [u8], check: [u8; 2]) -> Option<i32> {
    let len = txt.len();
    if len < 13 || len + 2 >= crc::MAX_SYN {
        return None;
    }
    let mut c = crc::crc(txt, 0);
    c = crc::update(c, check[0]);
    c = crc::update(c, check[1]);
    let bad: Vec<usize> = (0..len).filter(|&i| !crc::parity_ok(txt[i])).collect();
    // byte i of the text is this far from the end of the check bytes
    let pos = |i: usize| (len - i + 1) as i32;
    let syn = |p: i32, b: i32| crc::syndrome(p, b);
    match bad.len() {
        0 => {
            if c == 0 {
                return Some(0);
            }
            // two adjacent bits of one byte of the text
            for (i, byte) in txt.iter_mut().enumerate() {
                for b in 0..7 {
                    if syn(pos(i), b) ^ syn(pos(i), b + 1) == c {
                        *byte ^= 3 << b;
                        return Some(2);
                    }
                }
            }
            // the text is right and a check byte took the error (one bit or two adjacent ones)
            for p in 0..2 {
                for b in 0..8 {
                    if syn(p, b) == c || (b < 7 && syn(p, b) ^ syn(p, b + 1) == c) {
                        return Some(0);
                    }
                }
            }
            None
        }
        1 => {
            let i = bad[0];
            for b in 0..8 {
                if syn(pos(i), b) == c {
                    txt[i] ^= 1 << b;
                    return Some(1);
                }
            }
            // the last bit of the byte and the first of the next byte (the next one is the first check byte
            // when this is the suffix)
            if i + 1 == len && syn(pos(i), 7) ^ syn(1, 0) == c {
                txt[i] ^= 0x80;
                return Some(2);
            }
            None
        }
        2 if bad[1] == bad[0] + 1 => {
            let (i, j) = (bad[0], bad[1]);
            if syn(pos(i), 7) ^ syn(pos(j), 0) == c {
                txt[i] ^= 0x80;
                txt[j] ^= 0x01;
                return Some(2);
            }
            None
        }
        _ => None,
    }
}

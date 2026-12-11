// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Inst {
    fn new(k: usize) -> Self {
        Inst {
            t: BIT_LEN * (1.0 + k as f64 / INSTANCES as f64),
            grid: BIT_LEN * k as f64 / INSTANCES as f64,
            n: 0,
            reference: Complex32::new(1.0, 0.0),
            sr: 0,
            inv: false,
            collecting: false,
            soft: Vec::with_capacity(2048),
            abs_sum: 0.0,
            parity_bad: 0,
            tries: 0,
            gone_bytes: 0,
            budget: 0,
            lvl_sum: 0.0,
            lvl_n: 0,
        }
    }
}

impl Default for AcarsReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AcarsReceiver {
    pub fn new() -> Self {
        AcarsReceiver {
            front: front::Front::new(),
            carrier: 0.0,
            lo: Nco::new(AUDIO_RATE, -1800.0),
            bb: ComplexFir::new(fir::lowpass_taps(
                2_600.0 / AUDIO_RATE as f32,
                1_400.0 / AUDIO_RATE as f32,
            )),
            ring: [Complex32::default(); RING],
            count: 0,
            inst: (0..INSTANCES).map(Inst::new).collect(),
            pending: Vec::new(),
            reasm: reasm::Reassembler::default(),
            join_blocks: true,
            messages: 0,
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
            if let Some((a, level)) = self.front.push(x) {
                self.carrier = level;
                self.audio(a, out);
            }
        }
        self.flush_messages(out);
        if np > 0 {
            let m = p / np as f64;
            self.power = if self.power > 0.0 {
                self.power + 0.1 * (m - self.power)
            } else {
                m
            };
        }
    }

    pub(super) fn audio(&mut self, a: f32, out: &mut RxOutput) {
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
    pub(super) fn boundary(&self, t: f64) -> Complex32 {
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
            if d.collecting {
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
            // how far the bit is on its side of the reference: the soft bit
            let l = (u * d.reference.conj()).re / d.reference.norm().max(1e-20);
            let l = if l.is_finite() { l } else { 0.0 };
            let pos = l >= 0.0;
            d.reference = d.reference * REF_KEEP + if pos { u } else { -u };
            if !(d.reference.re.is_finite() && d.reference.im.is_finite()) {
                d.reference = Complex32::new(1.0, 0.0);
            }
            let e = ((el - ee) / (el + ee + 1e-12)) as f64;
            let e = if e.is_finite() { e } else { 0.0 };
            // between blocks the clocks stay spread over the bit; in a block the clock follows the signal
            d.t += BIT_LEN * (1.0 + if d.collecting { TIMING_GAIN * e } else { 0.0 });
            self.put_soft(i, l);
        }
    }

    pub(super) fn output(&mut self, b: RawBlock, out: &mut RxOutput) {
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
        let msg = reasm::Msg {
            mode: f.mode as char,
            reg_raw: s(&plain[1..8]).replace(|c: char| c.is_control(), "."),
            reg: s(&f.reg[..f.reg_len]),
            label: s(&f.label),
            label_name: label::label_text(f.label[0], f.label[1])
                .trim_end_matches('\0')
                .to_string(),
            block_id: f.block_id,
            downlink: f.downlink,
            ack: f.ack as char,
            final_block: f.final_block,
            msg_num: f.has_msg_num.then(|| (s(&f.msg_num), f.msg_seq)),
            flight: if f.has_msg_num {
                s(&f.flight_id)
            } else {
                String::new()
            },
            no_text: f.stage == block::Stage::NoText,
            text: s(&f.text[..f.text_len]),
            decoded: if dl > 0 {
                s(&decoded[..dl.min(decoded.len())])
            } else {
                String::new()
            },
            fixed_bits: b.fixed_bits,
            level_db: b.level_db,
        };
        if !self.join_blocks {
            self.messages += 1;
            out.decodes.push(msg.decode(1, false));
            return;
        }
        let now = self.count as f64 / AUDIO_RATE;
        let mut cut = Vec::new();
        let fed = self.reasm.feed(msg, now, &mut cut);
        self.messages += cut.len() as u64
            + matches!(fed, reasm::Fed::Single(_) | reasm::Fed::Complete(_)) as u64;
        for d in cut {
            out.decodes.push(d.msg.decode(d.blocks, d.incomplete));
        }
        match fed {
            reasm::Fed::Single(m) => out.decodes.push(m.decode(1, false)),
            reasm::Fed::Complete(d) => out.decodes.push(d.msg.decode(d.blocks, d.incomplete)),
            reasm::Fed::Held => {}
        }
    }

    /// Gives out the multi-block messages whose next block is overdue.
    fn flush_messages(&mut self, out: &mut RxOutput) {
        if self.reasm.pending() == 0 {
            return;
        }
        let mut cut = Vec::new();
        self.reasm.flush(self.count as f64 / AUDIO_RATE, &mut cut);
        self.messages += cut.len() as u64;
        for d in cut {
            out.decodes.push(d.msg.decode(d.blocks, d.incomplete));
        }
    }

    pub fn status(&self) -> RxStatus {
        let level_db = if self.power > 0.0 {
            10.0 * self.power.log10()
        } else {
            -200.0
        } as f32;
        let locked = self.inst.iter().any(|d| d.collecting)
            || self.count - self.last_good < (2.0 * AUDIO_RATE) as i64;
        RxStatus {
            locked,
            level_db,
            snr_db: self.snr_db,
            text: format!(
                "{} blocks, {} failed the check, {} frames started",
                self.good, self.bad, self.frames
            ),
            decodes: self.messages,
        }
    }
}

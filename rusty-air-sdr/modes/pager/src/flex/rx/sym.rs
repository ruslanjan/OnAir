// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Symbols, the end of a frame and the decodes.

use super::*;

impl FlexReceiver {
    /// One symbol of a lock. Returns true when the symbol clock was set anew.
    pub(super) fn symbol(&mut self, x: f64, t_cur: f64, out: &mut RxOutput) -> bool {
        let Some(l) = self.lock.as_mut() else {
            return false;
        };
        let bit_of =
            |l: &Lock, x: f64| -> u32 { u32::from(if l.pol > 0.0 { x < l.m } else { x > l.m }) };
        match l.stage {
            Stage::NotCode => {
                l.acc = (l.acc << 1) | bit_of(l, x);
                fit_known(
                    l,
                    x,
                    (u32::from(!l.mode.code) >> (15 - l.cnt)) & 1,
                    bit_of(l, x),
                );
                l.cnt += 1;
                if l.cnt == 16 {
                    if ((l.acc & 0xFFFF) ^ u32::from(!l.mode.code)).count_ones() > 4 {
                        self.lock = None;
                        return false;
                    }
                    l.stage = Stage::NotMarker;
                    l.cnt = 0;
                    l.acc = 0;
                }
            }
            Stage::NotMarker => {
                fit_known(l, x, (!(MARKER >> 16) >> (15 - l.cnt)) & 1, bit_of(l, x));
                l.cnt += 1;
                if l.cnt == 16 {
                    refit(l);
                    l.stage = Stage::Fiw;
                    l.cnt = 0;
                    l.acc = 0;
                }
            }
            Stage::Fiw => {
                // sent complemented against the sync code and marker, like the data
                l.acc = (l.acc << 1) | (1 - bit_of(l, x));
                l.rel[l.cnt] = ((x - l.m).abs() / l.amp.max(0.05)) as f32;
                l.cnt += 1;
                if l.cnt < 32 {
                    return false;
                }
                let c = correct_word(chase_word(l.acc, &l.rel, DOUBT, 4));
                let Some((cycle, frame)) = (if c.ok { fiw_check(rev21(c.data)) } else { None })
                else {
                    // a bad FIW: the frame is lost (the searcher looks for the next one)
                    self.lock = None;
                    return false;
                };
                l.cycle = cycle;
                l.frame = frame;
                l.sps = WORK / f64::from(l.mode.baud);
                l.w = l.sps.round() as i64;
                l.delta = ((l.sps / 4.0).round() as i64).max(1);
                l.t_next = t_cur + l.sps;
                l.stage = Stage::Sync2;
                l.cnt = 0;
                l.sx = 0.0;
                l.sa = 0.0;
                l.sn = 0;
                return true;
            }
            Stage::Sync2 => {
                l.cnt += 1;
                if l.cnt > 6 {
                    l.sx += x;
                    l.sn += 1;
                    l.sa += (x - l.m).abs();
                }
                if l.cnt >= (l.mode.baud * 25 / 1000) as usize {
                    if l.sn > 4 {
                        let m2 = l.sx / l.sn as f64;
                        let a2 = l.sa / l.sn as f64;
                        if (m2 - l.m).abs() < 0.35 * l.amp {
                            l.m = m2;
                        }
                        if a2 > 0.6 * l.amp && a2 < 1.5 * l.amp {
                            l.amp = a2;
                        }
                    }
                    l.stage = Stage::Data;
                    l.data_idx = 0;
                    l.data_total = if l.mode.baud == 1600 {
                        PHASE_BITS
                    } else {
                        2 * PHASE_BITS
                    };
                    for p in 0..4 {
                        self.fb[p].clear();
                        self.fb[p].resize(PHASE_BITS, 0);
                        self.fr[p].clear();
                        self.fr[p].resize(PHASE_BITS, 1.0);
                    }
                }
            }
            Stage::Data => {
                let bidx = l.data_idx;
                let amp = l.amp.max(0.05);
                let (a1, b1, ra, rb);
                if l.mode.levels == 2 {
                    a1 = (1 - bit_of(l, x)) as u8;
                    b1 = 0;
                    ra = ((x - l.m).abs() / amp) as f32;
                    rb = 0.0;
                } else {
                    let y = (x - l.m) / amp * l.pol;
                    (a1, b1) = if y < -0.667 {
                        (0, 0)
                    } else if y < 0.0 {
                        (0, 1)
                    } else if y < 0.667 {
                        (1, 1)
                    } else {
                        (1, 0)
                    };
                    ra = (y.abs() * 3.0) as f32;
                    rb = ((y.abs() - 0.667).abs() * 3.0) as f32;
                }
                let mut put = |ph: usize, at: usize, bit: u8, r: f32| {
                    if let (Some(b), Some(q)) = (self.fb[ph].get_mut(at), self.fr[ph].get_mut(at)) {
                        *b = bit;
                        *q = r;
                    }
                };
                match l.mode.speed {
                    3 => put(0, bidx, a1, ra),
                    5 => {
                        put(0, bidx, a1, ra);
                        put(1, bidx, b1, rb);
                    }
                    4 => put(bidx & 1, bidx >> 1, a1, ra),
                    _ => {
                        let o = (bidx & 1) * 2;
                        put(o, bidx >> 1, a1, ra);
                        put(o + 1, bidx >> 1, b1, rb);
                    }
                }
                l.data_idx += 1;
                if l.data_idx >= l.data_total {
                    self.finish_frame(out);
                }
            }
        }
        false
    }

    pub(super) fn finish_frame(&mut self, out: &mut RxOutput) {
        let Some(l) = self.lock.take() else { return };
        let speed = l.mode.speed;
        let nph = super::super::signal::phases(speed);
        let mut any = false;
        let mut pages = [Page {
            address: 0,
            mtype: 0,
            fixed: 0,
            damaged: false,
            len: 0,
            text: [0; flex::TEXT_MAX],
        }; PHASE_WORDS];
        for p in 0..nph {
            // soft repair; the BIW says where the address words are: those only where the bits are doubtful (a wrong address is a page that
            // was never sent), the vector and message words more boldly
            let mut words = [0u32; PHASE_WORDS];
            let mut rels = [[0f32; 32]; PHASE_WORDS];
            for (i, (wd, rl)) in words.iter_mut().zip(rels.iter_mut()).enumerate() {
                for (j, r) in rl.iter_mut().enumerate() {
                    let at = (i / 8) * 256 + j * 8 + i % 8;
                    *wd = (*wd << 1) | u32::from(self.fb[p][at] & 1);
                    *r = self.fr[p][at];
                }
            }
            let b = correct_word(chase_word(words[0], &rels[0], DOUBT, 4));
            let (aoff, voff) = if b.ok {
                let f0 = rev21(b.data);
                let a = ((f0 >> 8) & 3) as usize + 1;
                (a, (((f0 >> 10) & 0x3F) as usize).max(a))
            } else {
                (1, PHASE_WORDS) // unknown: every word is treated as an address
            };
            for i in 0..PHASE_WORDS {
                let addr = i == 0 || (i >= aoff && i < voff);
                let fixed =
                    chase_word(words[i], &rels[i], if addr { DOUBT } else { DOUBT_TEXT }, 4);
                if fixed != words[i] {
                    for j in 0..32 {
                        self.fb[p][(i / 8) * 256 + j * 8 + i % 8] = ((fixed >> (31 - j)) & 1) as u8;
                    }
                }
            }
            let mut st = PhaseStat::default();
            let n = decode_phase(&self.fb[p], &mut pages, &mut st);
            any |= st.biw_ok;
            if st.biw_ok {
                self.words_ok += st.ok as u64;
                self.words_fixed += st.fixed as u64;
                self.words_failed += st.failed as u64;
            }
            for pg in &pages[..n] {
                self.emit(pg, speed, l.cycle, l.frame, p, out);
            }
        }
        if any {
            self.frames += 1;
            self.last_speed = speed;
            self.snr = None;
        }
    }

    pub(super) fn emit(
        &mut self,
        pg: &Page,
        speed: i32,
        cycle: i32,
        frame: i32,
        phase: usize,
        out: &mut RxOutput,
    ) {
        let text =
            String::from_utf8_lossy(&pg.text[..(pg.len as usize).min(flex::TEXT_MAX)]).into_owned();
        let kind = match pg.mtype {
            T_TONE => "tone",
            T_NUMERIC => "numeric",
            T_ALPHA => "alpha",
            T_SECURE => "secure",
            T_BINARY => "binary",
            _ => "other",
        };
        let summary = if pg.mtype == T_TONE {
            format!("FLEX {} {} tone", speed_name(speed), pg.address)
        } else {
            format!(
                "FLEX {} {} {}: {}",
                speed_name(speed),
                pg.address,
                kind,
                text
            )
        };
        self.pages += 1;
        out.decodes.push(
            Decode::new(self.id, summary)
                .field("speed", speed_name(speed))
                .field("capcode", pg.address)
                .field("type", kind)
                .field("text", text)
                .field("cycle", cycle)
                .field("frame", frame)
                .field("phase", ["A", "B", "C", "D"][phase.min(3)])
                .field("fixed bits", pg.fixed)
                .field("damaged", pg.damaged),
        );
    }
}

/// One known symbol after the marker (`bit` sent, `seen` as sliced) into the fit of centre and amplitude.
fn fit_known(l: &mut Lock, x: f64, bit: u32, seen: u32) {
    // bit 1 lies below the centre for the normal polarity
    let d = if bit == 1 { -l.pol } else { l.pol };
    l.fit[0] += d;
    l.fit[1] += x;
    l.fit[2] += d * d;
    l.fit[3] += d * x;
    l.fit[4] += 1.0;
    l.fit_wrong += u32::from(bit != seen);
}

/// Centre and amplitude again from the 32 known symbols after the marker, for the FIW and the data. The marker's own symbols, which set
/// them first, can be bent: the first frame after a transmitter keys up starts while its carrier is still settling.
fn refit(l: &mut Lock) {
    let [sd, sx, sdd, sdx, n] = l.fit;
    let den = n * sdd - sd * sd;
    if l.fit_wrong > 4 || n < 16.0 || den.abs() < 1e-9 {
        return;
    }
    let amp = (n * sdx - sd * sx) / den;
    let m = (sx - amp * sd) / n;
    if amp > 0.5 * l.amp && amp < 2.0 * l.amp && (m - l.m).abs() < 0.5 * l.amp {
        l.m = m;
        l.amp = amp;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centre_and_amplitude_from_the_known_symbols_after_the_marker() {
        // a marker read while the carrier was still settling: its centre 0.15 too high and its amplitude too small; the complement of
        // the sync code and of the marker's first half, which follow it, are sent at the true centre and amplitude
        let (m, amp) = (0.03, 0.6);
        let mut rx = FlexReceiver::new(super::super::super::ID);
        let code = SPEEDS[0].code;
        rx.start_lock(Hit {
            score: 0.45,
            mean: 0.18,
            pol: 1.0,
            code,
            at: 0,
        });
        let known = (u32::from(!code) << 16) | (!(MARKER >> 16) & 0xFFFF);
        let mut out = RxOutput::default();
        for k in 0..32 {
            let bit = (known >> (31 - k)) & 1;
            let x = if bit == 1 { m - amp } else { m + amp };
            rx.symbol(x, 0.0, &mut out);
        }
        let l = rx.lock.as_ref().expect("still locked");
        assert!(l.stage == Stage::Fiw);
        assert!(
            (l.m - m).abs() < 1e-9 && (l.amp - amp).abs() < 1e-9,
            "{} {}",
            l.m,
            l.amp
        );
    }
}

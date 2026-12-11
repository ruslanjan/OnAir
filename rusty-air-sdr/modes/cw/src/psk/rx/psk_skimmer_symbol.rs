// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PskSkimmer {
    pub(super) fn symbol(&mut self, ci: usize, y: Complex32, ev: &mut Events) {
        let baud = self.baud();
        let qp = self.mode.qpsk();
        let now = self.sec();
        let c = &mut self.chans[ci];
        let Some(prev) = c.prev_y.replace(y) else {
            return;
        };
        let d = y * prev.conj();
        if d.norm() < 1e-20 || !d.re.is_finite() || !d.im.is_finite() {
            return;
        }
        let a = (d.im as f64).atan2(d.re as f64);
        let order = if qp { 4.0 } else { 2.0 };
        let err = {
            let x = a * order;
            x.sin().atan2(x.cos()) / order
        };
        let en = err / (PI / order);
        c.q += 0.1 * ((1.0 - 3.0 * en * en) as f32 - c.q);
        c.err_var += 0.05 * ((err * err) as f32 - c.err_var);
        let old = c.err_hist[c.err_pos];
        c.err_hist[c.err_pos] = c.err_var;
        c.err_pos = (c.err_pos + 1) & 31;
        if c.chars == 0 {
            c.err_shown = c.err_var;
        } else if c.dcd && old > 0.0 {
            c.err_shown = old;
        }
        // the slow carrier detect, for signals too weak for `q`. BPSK: the doubled phase step adds up for a signal
        // and averages out in noise. QPSK: how much better the decoder's best path fits than it does in noise
        if !qp {
            c.slow += SLOW_A * ((d.re * d.re - d.im * d.im) / d.norm_sqr() - c.slow);
        }
        let slow = if qp {
            (c.slow / c.step_pw.max(1e-30) - FIT_NOISE) / (1.0 - FIT_NOISE)
        } else {
            c.slow
        };
        let (open, close, hold) = if qp { SLOW_QPSK } else { SLOW_BPSK };
        let yp = y.norm_sqr();
        c.fast_pw += SQL_A * (yp - c.fast_pw);
        if c.dcd {
            c.dcd_pw += 0.02 * (yp - c.dcd_pw);
        } else {
            c.dcd_pw = c.fast_pw;
        }
        let gone = c.dcd && c.fast_pw < SQL_T * c.dcd_pw;
        // a quick opening (`q`) closes by `q`, as long as the slow detector has not seen the signal too
        let seen = slow > open && c.syms > WARM_UP;
        c.held |= c.dcd && seen;
        let lost = if c.held {
            slow < close || (c.q < 0.25 && slow < hold)
        } else {
            c.q < 0.25
        };
        if !c.dcd && (c.q > 0.5 || seen) {
            c.dcd = true;
            c.held = seen;
        } else if c.dcd && (gone || lost) {
            c.dcd = false;
            c.held = false;
            c.q = c.q.min(0.2);
            // the slow detector starts again, or the end of a signal would open it once more
            c.slow = if qp { FIT_NOISE * c.step_pw } else { 0.0 };
            c.vrx.reset();
            if !c.line.is_empty() {
                let l = std::mem::take(&mut c.line);
                ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
            }
        }
        // AFC: the remaining phase step per symbol is the frequency error
        let ferr = err * baud / (2.0 * PI);
        let gain = if c.dcd { 0.04 } else { 0.1 } * (62.5 / baud).min(1.0);
        if (!c.manual || c.dcd) && (c.q > 0.2 || c.dcd) {
            let mut nf = c.f + gain * ferr;
            if (nf - c.f0).abs() > 2.0 * baud {
                nf = c.f0;
            }
            c.set_freq(nf);
        }
        let mut out: [Sym; 1] = [Sym::None];
        if qp {
            // how much the phase step looks like each of the four symbols, weighted with the strength of the two
            // symbols (the mapping is not a Gray code, so the two bits cannot be weighed apart)
            let mut m = [0f32; 4];
            for k in 0..4u32 {
                let (sn, cs) = (k as f64 * PI / 2.0).sin_cos();
                m[qpsk_symbol(k) as usize] = d.re * cs as f32 + d.im * sn as f32;
            }
            let bit = c.vit.decode_sym(m);
            c.slow += SLOW_A * (c.vit.fit() - c.slow);
            c.step_pw += SLOW_A * (d.norm() - c.step_pw);
            if let Some(bit) = bit
                && c.dcd
            {
                out[0] = c.vrx.bit(bit);
            }
        } else {
            // decision against a phase reference averaged over the last symbols: about 1 dB better than plain
            // differential detection; a reversal is still a change of the decision
            if c.reference.norm_sqr() <= 0.0 || !c.reference.re.is_finite() {
                c.reference = y;
            }
            let sg = if (y * c.reference.conj()).re >= 0.0 {
                1
            } else {
                -1
            };
            let bit = (sg == c.prev_sign) as u8;
            c.prev_sign = sg;
            c.reference = c.reference * (1.0 - REF_A) + y * (sg as f32 * REF_A);
            if c.dcd {
                out[0] = c.vrx.bit(bit);
            }
        }
        match out[0] {
            Sym::None => {}
            Sym::Bad => c.bad += 1,
            Sym::Char(ch) => put_char(c, ch, now, ev),
        }
        if !c.line.is_empty() && now - c.last_active > 5.0 {
            let l = std::mem::take(&mut c.line);
            ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
        }
    }
}

pub(super) fn put_char(c: &mut Chan, ch: u8, now: f64, ev: &mut Events) {
    c.chars += 1;
    c.last_active = now;
    let s = match ch {
        b'\r' | b'\n' => {
            if !c.line.is_empty() {
                let l = std::mem::take(&mut c.line);
                ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
            }
            if c.text.ends_with('\n') || c.text.is_empty() {
                return;
            }
            '\n'
        }
        b'\t' => ' ',
        32..=126 => ch as char,
        _ => return,
    };
    c.text.push(s);
    keep_tail(&mut c.text, TEXT_MAX);
    if s != '\n' {
        c.line.push(s);
        if c.line.len() > 200 {
            let l = std::mem::take(&mut c.line);
            ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
        }
    }
    match ev.text.last_mut() {
        Some((k, t)) if *k == c.channel => t.push(s),
        _ => ev.text.push((c.channel.clone(), s.to_string())),
    }
    if s == ' ' || s == '\n' {
        let flat = c.text.replace('\n', " ");
        for k in crate::cw::morse::callsigns(&flat) {
            if !c.calls.contains(&k) {
                c.calls.push(k);
                if c.calls.len() > 16 {
                    c.calls.remove(0);
                }
            }
        }
    }
}

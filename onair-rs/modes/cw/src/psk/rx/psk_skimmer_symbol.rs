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
        let yp = y.norm_sqr();
        c.fast_pw += SQL_A * (yp - c.fast_pw);
        if c.dcd {
            c.dcd_pw += 0.02 * (yp - c.dcd_pw);
        } else {
            c.dcd_pw = c.fast_pw;
        }
        let gone = c.dcd && c.fast_pw < SQL_T * c.dcd_pw;
        if !c.dcd && c.q > 0.5 {
            c.dcd = true;
        } else if c.dcd && (c.q < 0.25 || gone) {
            c.dcd = false;
            c.q = c.q.min(0.2);
            c.vrx.reset();
            if !c.line.is_empty() {
                let l = std::mem::take(&mut c.line);
                ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
            }
        }
        // AFC: the remaining phase step per symbol is the frequency error
        let ferr = err * baud / (2.0 * PI);
        let gain = if c.dcd { 0.04 } else { 0.1 } * (62.5 / baud).min(1.0);
        if (!c.manual || c.dcd) && c.q > 0.2 {
            let mut nf = c.f + gain * ferr;
            if (nf - c.f0).abs() > 2.0 * baud {
                nf = c.f0;
            }
            c.set_freq(nf);
        }
        let mut out: [Sym; 1] = [Sym::None];
        if qp {
            let mut b1 = [-2f32; 2];
            let mut b0 = [-2f32; 2];
            for k in 0..4u32 {
                let cq = (a - k as f64 * PI / 2.0).cos() as f32;
                let sym = qpsk_symbol(k);
                let (i0, i1) = ((sym & 1) as usize, ((sym >> 1) & 1) as usize);
                b0[i0] = b0[i0].max(cq);
                b1[i1] = b1[i1].max(cq);
            }
            if let Some(bit) = c.vit.decode(b0[1] - b0[0], b1[1] - b1[0])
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

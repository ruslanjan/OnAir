// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DcsReceiver {
    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "dcs_platforms".into(),
            title: format!("{} platforms", self.name),
            columns: [
                "Address",
                "Reports",
                "Channel",
                "Bit/s",
                "SNR dB",
                "Last report",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .plats
                .iter()
                .map(|p| {
                    vec![
                        proto::address_hex(p.address),
                        p.count.to_string(),
                        if p.channel > 0 {
                            p.channel.to_string()
                        } else {
                            "-".into()
                        },
                        p.bps.to_string(),
                        format!("{:.1}", p.snr_db),
                        p.last.clone(),
                    ]
                })
                .collect(),
        }
    }
}

pub(super) fn reset_tracks(s: &mut Slot) {
    s.pending = 0;
    for h in 0..NHYP {
        let p = s.rs / HYPS[h].0 as f64;
        for k in 0..PHASES {
            let t = &mut s.tr[h][k];
            t.hist = 0;
            t.nb = 0;
            t.cand = false;
            t.bits.clear();
            t.t_prev = s.ns as f64 - p * 1.5 + p * k as f64 / PHASES as f64;
            while t.t_prev < s.ns as f64 - p * 2.0 {
                t.t_prev += p;
            }
            t.t_next = t.t_prev + p;
        }
    }
}

pub(super) fn clear_cands(s: &mut Slot) {
    s.pending = 0;
    for row in &mut s.tr {
        for c in row {
            c.cand = false;
            c.bits.clear();
        }
    }
}

pub(super) fn bit_decided(s: &mut Slot, h: usize, k: usize, bit: bool) {
    {
        let t = &mut s.tr[h][k];
        t.hist = (t.hist << 1) | bit as u64;
        t.nb += 1;
        if t.cand {
            // Not 31 + 64 as in the C++: a false candidate of a slower hypothesis takes up to 12 times longer to get its 31 address
            // bits, and the winner's bits in between were lost (a 1200 bit/s report cut after 64 bits).
            if t.bits.len() < CAND_KEEP {
                t.bits.push(bit as u8 ^ t.pol);
                if t.bits.len() == 31 {
                    cand_done(s, h, k);
                }
            }
            return;
        }
        if t.nb < 63 {
            return;
        }
    }
    if s.tr.iter().flatten().any(|c| c.cand && c.bits.len() >= 6) {
        return;
    }
    let t = &mut s.tr[h][k];
    let sw = (t.hist & 0x7FFF) as u32;
    let want = proto::SYNC.iter().fold(0u32, |w, &b| (w << 1) | b as u32);
    let mut d = (sw ^ want).count_ones();
    let d_inv = 15 - d;
    let pol = (d_inv < d) as u8;
    if pol == 1 {
        d = d_inv;
    }
    if d > 1 {
        return;
    }
    let pre = (t.hist >> 15) & 0xFFFF_FFFF_FFFF;
    let alt = (pre ^ (pre >> 1)) & 0x7FFF_FFFF_FFFF;
    let trans = alt.count_ones();
    if d + (47 - trans) > 2 {
        return;
    }
    t.cand = true;
    t.pol = pol;
    t.ne = -1;
    t.strength = 0.0;
    t.bits.clear();
    s.pending += 1;
}

pub(super) fn cand_done(s: &mut Slot, h: usize, k: usize) {
    let w = s.tr[h][k].bits[..31]
        .iter()
        .fold(0u32, |w, &b| (w << 1) | b as u32);
    s.tr[h][k].ne = proto::address_decode(w).map_or(-1, |(_, ne)| ne as i32);
    s.pending -= 1;
    if s.pending > 0 {
        return;
    }
    // Not in the C++, which takes the first of the fewest corrections: a track half a bit off reads a Manchester stream's runs right
    // and can pass the BCH check too, then its timing loop slips a bit into the report. Only tracks within 70 % of the strongest
    // address metric of their hypothesis take part.
    let mut top = [0.0f64; NHYP];
    for hh in 0..NHYP {
        for c in &s.tr[hh] {
            if c.cand && c.ne >= 0 {
                top[hh] = top[hh].max(c.strength);
            }
        }
    }
    let mut best: Option<(usize, usize, i32, f64)> = None;
    for hh in 0..NHYP {
        for kk in 0..PHASES {
            let c = &s.tr[hh][kk];
            if c.cand
                && c.ne >= 0
                && c.strength >= 0.7 * top[hh]
                && best.is_none_or(|b| c.ne < b.2 || (c.ne == b.2 && c.strength > b.3))
            {
                best = Some((hh, kk, c.ne, c.strength));
            }
        }
    }
    let Some((bh, bk, _, _)) = best else {
        clear_cands(s);
        return;
    };
    let wt = &s.tr[bh][bk];
    let ww = wt.bits[..31].iter().fold(0u32, |w, &b| (w << 1) | b as u32);
    let (cc, nn) = proto::address_decode(ww).unwrap_or((ww, 0));
    s.state = 2;
    s.lock_hyp = bh;
    s.lock_tr = bk;
    s.pol = wt.pol;
    s.bps = HYPS[bh].0;
    s.man = HYPS[bh].1;
    s.bits = wt.bits.clone();
    s.addr_word = cc;
    s.addr_fixed = nn;
    clear_cands(s);
}

/// Some(true) when the report ended with EOT, Some(false) when it ran too long.
pub(super) fn locked_bit(s: &mut Slot, bit: bool) -> Option<bool> {
    s.bits.push(bit as u8 ^ s.pol);
    let n = s.bits.len();
    if n >= 31 + 16 && n - 31 >= 8 {
        let c = (0..8).fold(0u8, |c, i| c | s.bits[n - 8 + i] << i);
        if c == proto::EOT {
            let rest = n - 31;
            if rest.is_multiple_of(8) || (rest >= 9 && (rest - 9).is_multiple_of(8)) {
                return Some(true);
            }
        }
    }
    if n > 31 + 9 + 8 * (proto::BYTES_MAX + 2) {
        return Some(false);
    }
    None
}

impl Receiver for DcsReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold
            .count(self.ok_n, iq.len() as f64 / self.rate.max(1.0));
        for chunk in iq.chunks(65536) {
            let x: Vec<Complex32> = chunk
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() {
                        *v
                    } else {
                        Complex32::default()
                    }
                })
                .collect();
            for (i, &v) in x.iter().enumerate() {
                self.fr[self.fill] = v * self.win[self.fill];
                self.fill += 1;
                if self.fill == self.n {
                    self.fill = 0;
                    let mut t = self.fr.clone();
                    self.fft.forward(&mut t);
                    for (a, v) in self.acc.iter_mut().zip(&t) {
                        *a += v.norm_sqr() as f64;
                    }
                    self.frames += 1;
                    if self.frames >= self.m {
                        self.frames = 0;
                        self.time_sec = (self.n_in + i as u64 + 1) as f64 / self.rate;
                        self.spectrum_done();
                    }
                }
            }
            self.n_in += x.len() as u64;
            self.time_sec = self.n_in as f64 / self.rate;
            self.process_slots(&x, out);
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let best = self
            .slots
            .iter()
            .map(|s| s.snr)
            .fold(None, |a: Option<f32>, v| Some(a.map_or(v, |a| a.max(v))));
        let text = if self.ok_n == 0 && self.slots.is_empty() {
            format!("{}: no platform heard", self.name)
        } else {
            format!(
                "{}: {} reports from {} platforms, {} carriers followed{}",
                self.name,
                self.ok_n,
                self.plats.len(),
                self.slots.len(),
                if self.last_text.is_empty() {
                    String::new()
                } else {
                    format!("; last {}", self.last_text)
                }
            )
        };
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.noise_db,
            snr_db: best,
            text,
            decodes: self.ok_n,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        let plan = ["auto", "GOES", "Meteosat"][(self.plan_set + 1) as usize];
        vec![
            Param::choice("plan", "Channel plan", plan, &["auto", "GOES", "Meteosat"]),
            Param::float(
                "threshold_db",
                "Carrier threshold (dB)",
                self.thr_db,
                6.0,
                25.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "plan" => {
                self.plan_set = match value {
                    "auto" => -1,
                    "GOES" => 0,
                    "Meteosat" => 1,
                    _ => {
                        return Err(rusty_air_sdr_core::Error::Format(format!(
                            "\"{value}\": not auto, GOES or Meteosat"
                        )));
                    }
                }
            }
            "threshold_db" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| rusty_air_sdr_core::Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() {
                    return Err(rusty_air_sdr_core::Error::Format(format!(
                        "\"{value}\": not a number"
                    )));
                }
                self.thr_db = v.clamp(6.0, 25.0);
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.centre = center + offset;
    }
}

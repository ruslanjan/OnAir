// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver: audio, the chains, frame commit and release.

use super::*;

impl Scada {
    pub(super) fn new() -> Self {
        let st = -2.0 * PI * AFSK_CENTRE / AUDIO;
        Scada {
            dec: None,
            narrow: Disc::new(NARROW_HZ, WORK),
            wide: Disc::new(WIDE_HZ, WORK),
            audio_dec: Decimator::default(),
            lp_r: [
                Biquad::lowpass(1300.0, AUDIO, 0.5412),
                Biquad::lowpass(1300.0, AUDIO, 1.3066),
            ],
            lp_i: [
                Biquad::lowpass(1300.0, AUDIO, 0.5412),
                Biquad::lowpass(1300.0, AUDIO, 1.3066),
            ],
            nco: C32::new(1.0, 0.0),
            rot: C32::new(st.cos() as f32, st.sin() as f32),
            prev_a: C32::default(),
            dc_x: 0.0,
            dc_y: 0.0,
            af: AfMeter::default(),
            chains: vec![
                Chain::new(0, false, AUDIO, 1200.0, 1.0, 450.0, 250.0, 800.0),
                Chain::new(1, false, WORK, 4800.0, 1.0, 2000.0, 800.0, 4500.0),
                Chain::new(1, true, WORK, 9600.0, 1.0, 3000.0, 1200.0, 6000.0),
                Chain::new(1, true, WORK, 19200.0, 1.0, 4800.0, 2000.0, 9000.0),
                Chain::new(2, false, WORK, 2400.0, 2.0, 1800.0, 800.0, 4000.0),
                Chain::new(2, true, WORK, 4800.0, 2.0, 2400.0, 1000.0, 5500.0),
                Chain::new(2, true, WORK, 9600.0, 2.0, 4000.0, 1600.0, 8000.0),
            ],
            recent: VecDeque::new(),
            cands: VecDeque::new(),
            last_accept: -1e9,
            last_link: String::new(),
            phy: String::new(),
            tr: Tracker::new(),
            hold: VecDeque::new(),
            n_work: 0,
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.n_work as f64 / WORK
    }

    /// The second discriminator of the audio modem, at 24 kHz.
    pub(super) fn audio(&mut self, a: f32) {
        let m = C32::new(a, 0.0) * self.nco;
        self.nco *= self.rot;
        if (self.nco.norm_sqr() - 1.0).abs() > 1e-3 {
            self.nco /= self.nco.norm();
        }
        let re = self.lp_r[0].run(m.re as f64);
        let re = self.lp_r[1].run(re);
        let im = self.lp_i[0].run(m.im as f64);
        let im = self.lp_i[1].run(im);
        let y = C32::new(re as f32, im as f32);
        let f = (y * self.prev_a.conj()).arg() * (AUDIO / (2.0 * PI)) as f32;
        self.prev_a = y;
        self.chains[0].push(f, &mut self.af);
    }

    pub(super) fn work(&mut self, a: C32, out: &mut Sink) {
        let v = self.narrow.push(a);
        let w = self.wide.push(a);
        self.n_work += 1;
        // carrier offset and FM deviation of the audio modem
        self.af.sum_v += v as f64;
        let y = v as f64 - self.dc_x + 0.995 * self.dc_y; // DC block before the tone discriminator
        self.dc_x = v as f64;
        self.dc_y = y;
        self.af.sum_y2 += y * y;
        self.af.n += 1;
        if let Some(s) = self.audio_dec.push(C32::new(y as f32, 0.0)) {
            self.audio(s.re);
        }
        for k in 1..self.chains.len() {
            let x = if self.chains[k].wide { w } else { v };
            self.chains[k].push(x, &mut self.af);
        }
        for k in 0..self.chains.len() {
            if !self.chains[k].out.is_empty() {
                let outs = std::mem::take(&mut self.chains[k].out);
                for o in outs {
                    self.commit(o.f, o.rank, Some(k), o.valid, out);
                }
            }
            if !self.chains[k].cands.is_empty() {
                let cs = std::mem::take(&mut self.chains[k].cands);
                for c in cs {
                    let at = self
                        .cands
                        .iter()
                        .position(|x| x.t0 > c.t0)
                        .unwrap_or(self.cands.len());
                    if self.cands.len() < 256 {
                        self.cands.insert(at, c);
                    }
                }
            }
        }
        if self.n_work.is_multiple_of(TICK) {
            self.flush_cands(out);
            self.release(false, out);
        }
    }

    /// Unknown bursts: once no chain can still give a frame for them (0.5 s after), keep the best-locked chain's bits
    /// of each burst when no valid frame came in its time.
    pub(super) fn flush_cands(&mut self, out: &mut Sink) {
        let now = self.chains.iter().map(|c| c.t()).fold(0.0, f64::max);
        while self.cands.front().is_some_and(|c| now - c.t1 > 0.5) {
            let mut best = self.cands.pop_front().expect("checked");
            let (mut t0, mut t1) = (best.t0, best.t1);
            // the same burst seen by several chains: the cleanest eye names it
            while let Some(c) = self.cands.front() {
                if c.t0 >= t1 + 0.05 {
                    break;
                }
                let c = self.cands.pop_front().expect("checked");
                t0 = t0.min(c.t0);
                t1 = t1.max(c.t1);
                if c.evm < best.evm {
                    best = c;
                }
            }
            if self.last_accept >= t0 - 0.3 && self.last_accept <= t1 + 0.5 {
                continue;
            }
            if self
                .recent
                .iter()
                .any(|r| r.t >= t0 - 0.3 && r.t <= t1 + 0.5)
            {
                continue;
            }
            let f = Frame {
                time_sec: best.t1,
                link: best.link.clone(),
                proto: Some(Proto::Unknown),
                bytes: best.bits.clone(),
                note: format!(
                    "{} bits as sent (packed MSB first, higher frequency = 1)",
                    best.nbits
                ),
                ..Default::default()
            };
            self.commit(f, 0, None, false, out);
        }
    }

    pub(super) fn commit(
        &mut self,
        f: Frame,
        rank: i32,
        ch: Option<usize>,
        valid: bool,
        out: &mut Sink,
    ) {
        while self.recent.front().is_some_and(|r| f.time_sec - r.t > 5.0) {
            self.recent.pop_front();
        }
        let framing = f.link.rsplit(", ").next().unwrap_or("").to_owned();
        for r in self.recent.iter_mut() {
            if r.bytes == f.bytes && (f.time_sec - r.t).abs() < DUP_SEC {
                if rank > r.rank {
                    // the same frame through a stricter framing (8E1 over 8N1): that framing is the link
                    self.tr.relabel(r.id, &f.link);
                    r.rank = rank;
                    self.last_link = f.link.clone();
                    if let Some(k) = ch {
                        self.phy = format!(
                            "{}, {}",
                            self.chains[k].phy_line(&self.af),
                            last_framing(&f.link)
                        );
                    }
                }
                return;
            }
        }
        let id = self.tr.add(&f);
        if let (Some(k), true, Some(p)) = (ch, valid, f.proto)
            && p != Proto::Unknown
        {
            self.phy = format!("{}, {}", self.chains[k].phy_line(&self.af), framing);
        }
        if id == 0 {
            return;
        }
        self.recent.push_back(Recent {
            bytes: f.bytes.clone(),
            t: f.time_sec,
            id,
            rank,
        });
        if self.recent.len() > 256 {
            self.recent.pop_front();
        }
        let q = ch.map_or(0.0, |k| {
            (-20.0 * self.chains[k].evm.max(0.01).log10()) as f32
        });
        if f.proto != Some(Proto::Unknown) {
            self.last_accept = f.time_sec;
            self.last_link = f.link.clone();
            if f.crc_ok {
                let cfo = ch.map_or(0.0, |k| {
                    if self.chains[k].kind == 0 {
                        self.af.dc
                    } else {
                        self.chains[k].c
                    }
                });
                out.good(q, cfo);
            } else {
                out.bad();
            }
        } else {
            out.energy();
        }
        self.hold.push_back((id, f.time_sec));
        if self.hold.len() > 512 {
            self.release(true, out);
        }
    }

    /// Reports the held messages whose framing can no longer change (all of them when `all`, or the oldest when the
    /// queue is full).
    pub(super) fn release(&mut self, force_one: bool, out: &mut Sink) {
        let now = self.now();
        while let Some(&(id, t)) = self.hold.front() {
            if !(force_one || now - t > HOLD_SEC) {
                break;
            }
            self.hold.pop_front();
            if let Some(m) = self.tr.find(id) {
                let (kind, text, fields) = row_of(m);
                out.row_with(kind, format!("{} > {}", m.from, m.to), text, 0.0, fields);
            }
            if force_one {
                break;
            }
        }
    }
}

pub(super) fn last_framing(link: &str) -> &str {
    link.rsplit(", ").next().unwrap_or("")
}

pub(super) fn row_of(m: &Message) -> (&'static str, String, Vec<(String, String)>) {
    let kind = match m.proto {
        Some(Proto::Modbus) => "Modbus RTU",
        Some(Proto::Dnp3) => "DNP3",
        _ => "not recognised",
    };
    let mut text = m.func.clone();
    if !m.summary.is_empty() {
        text += ": ";
        text += &m.summary;
    }
    if m.crc == 0 {
        text += " [CRC failed]";
    }
    if m.rtt_ms >= 0.0 {
        text += &format!(" [{:.0} ms]", m.rtt_ms);
    }
    let mut f = vec![
        ("message_id".to_owned(), m.id.to_string()),
        ("link".into(), m.link.clone()),
        ("protocol".into(), kind.into()),
        ("function".into(), m.func.clone()),
        (
            "crc".into(),
            match m.crc {
                1 => "ok",
                0 => "failed",
                _ => "",
            }
            .into(),
        ),
        (
            "direction".into(),
            ["", "request", "response", "unsolicited"][(m.dir & 3) as usize].into(),
        ),
        ("raw_hex".into(), hex(&m.raw, 4096)),
    ];
    if m.pair != 0 {
        f.push(("pair_id".into(), m.pair.to_string()));
    }
    if m.rtt_ms >= 0.0 {
        f.push(("response_ms".into(), format!("{:.0}", m.rtt_ms)));
    }
    if m.encrypted {
        f.push(("encrypted".into(), "yes".into()));
    }
    (kind, text, f)
}

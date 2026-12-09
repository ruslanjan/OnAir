// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NavIC (IRNSS) L5 SPS: the satellites found and tracked, 50 symbol/s data
// with the EB90 sync word, the 73 x 8 block interleaver, the K = 7 Viterbi
// and CRC-24Q of each 600-symbol subframe, and the time fields (TOWC, week
// number, subframe ID, alert). Ported from core/src/navic/navic.cpp
// (IRNSS SIS ICD for SPS, version 1.1).

use super::*;

/// Sets the CRC (bits 263..286, 1 based) and the six tail zeros.
pub fn set_crc_tail(b: &mut [u8; BITS]) {
    let c = fec::crc24q(&b[..262]);
    fec::put_bits(b, 262, 24, c);
    b[286..].fill(0);
}

pub fn crc_ok(b: &[u8; BITS]) -> bool {
    fec::crc24q(&b[..262]) == fec::bits_u32(b, 262, 24)
}

/// The 600 symbols of a subframe: sync word, then the coded bits written in
/// columns (73 x 8) and read in rows (ICD Table 9).
pub fn encode_subframe(bits: &[u8; BITS]) -> [u8; SYMBOLS] {
    let mut coded = Vec::with_capacity(CODED);
    fec::conv_encode(bits, 0, &mut coded);
    let mut s = [0u8; SYMBOLS];
    s[..16].copy_from_slice(&SYNC);
    for r in 0..8 {
        for c in 0..73 {
            s[16 + r * 73 + c] = coded[c * 8 + r];
        }
    }
    s
}

/// The bits of 584 soft symbols (positive for 0) when the CRC holds.
pub fn decode_symbols(soft: &[f32]) -> Option<[u8; BITS]> {
    if soft.len() < CODED {
        return None;
    }
    let mut de = vec![0f32; CODED];
    for r in 0..8 {
        for c in 0..73 {
            de[c * 8 + r] = soft[r * 73 + c];
        }
    }
    let v = fec::viterbi(&de, Some(0), Some(0));
    let mut b = [0u8; BITS];
    b.copy_from_slice(&v[..BITS]);
    crc_ok(&b).then_some(b)
}

pub fn parse(b: &[u8; BITS]) -> Fields {
    let f = |first: usize, n: usize| fec::bits_u32(b, first - 1, n);
    let subframe = f(28, 2) as u8 + 1;
    Fields {
        towc: f(9, 17),
        alert: b[25] != 0,
        autonav: b[26] != 0,
        subframe,
        wn: (subframe == 1).then(|| f(31, 10)),
        msg_id: (subframe >= 3).then(|| f(31, 6)),
        prn_id: (subframe >= 3).then(|| f(257, 6)),
    }
}

impl NavicLayer {
    pub fn push(&mut self, i: f32, out: &mut Vec<Fields>) {
        let e = self.e;
        self.e += 1;
        let sign = i >= 0.0;
        let tr = sign != self.prev_sign;
        self.prev_sign = sign;
        let Some(edge) = self.edge else {
            // the first 300 ms after the pull-in let the phase loop settle
            if e < 300 {
                return;
            }
            if tr {
                self.hist[(e % 20) as usize] += 1;
            }
            self.hist_n += 1;
            if self.hist_n >= 600 {
                let sum: u32 = self.hist.iter().sum();
                let best = (0..20).max_by_key(|&k| self.hist[k]).unwrap_or(0);
                if sum > 10 && self.hist[best] * 2 > sum {
                    self.edge = Some(best as u64);
                    self.sym_acc = 0.0;
                    self.sym_n = 0;
                }
                self.hist = [0; 20];
                self.hist_n = 0;
            }
            return;
        };
        if e % 20 == edge {
            if self.sym_n == 20 {
                self.symbol(self.sym_acc, out);
            }
            self.sym_acc = 0.0;
            self.sym_n = 0;
        }
        self.sym_acc += i;
        self.sym_n += 1;
    }

    pub(super) fn symbol(&mut self, s: f32, out: &mut Vec<Fields>) {
        self.soft.push(s);
        if self.soft.len() > SYMBOLS {
            self.soft.remove(0);
        }
        if self.soft.len() < SYMBOLS {
            return;
        }
        let w = &self.soft;
        let (mut m1, mut m2) = (0, 0);
        for i in 0..16 {
            let b = w[i] < 0.0;
            if b == (SYNC[i] != 0) {
                m1 += 1;
            } else {
                m2 += 1;
            }
        }
        if m1 < 15 && m2 < 15 {
            return;
        }
        let sign = if m2 > m1 { -1.0 } else { 1.0 };
        let rms = (w[16..].iter().map(|v| v * v).sum::<f32>() / CODED as f32).sqrt() + 1e-9;
        let sc: Vec<f32> = w[16..].iter().map(|v| sign * v / rms).collect();
        if let Some(b) = decode_symbols(&sc) {
            let f = parse(&b);
            self.frames += 1;
            self.last = Some(f);
            if f.wn.is_some() {
                self.wn = f.wn;
            }
            out.push(f);
            self.soft.clear();
        } else {
            self.bad += 1;
        }
    }
}

pub(super) fn all_prns() -> Vec<(u8, [u8; CHIPS])> {
    (1..=MAX_PRN)
        .filter_map(|p| Some((p, dsss::navic_code(p)?)))
        .collect()
}

impl Default for NavicRx {
    fn default() -> Self {
        Self::new()
    }
}

impl NavicRx {
    pub fn new() -> Self {
        NavicRx {
            front: Front::new(all_prns(), 10, 10_000.0, 4.0, 8, 100, L5_HZ),
            layers: BTreeMap::new(),
            found: Vec::new(),
            decodes: 0,
            last_frame_sample: None,
            next_table: FS as u64,
        }
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "navic_sats".into(),
            title: "NavIC satellites".into(),
            columns: [
                "PRN",
                "C/N0 (dB-Hz)",
                "Doppler (Hz)",
                "State",
                "Subframes",
                "Bad",
                "Last subframe",
                "TOWC",
                "Week",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .front
                .channels
                .iter()
                .map(|c| {
                    let l = self.layers.get(&c.prn);
                    let last = l.and_then(|l| l.last);
                    vec![
                        format!("I{:02}", c.prn),
                        if c.cn0.is_finite() {
                            format!("{:.1}", c.cn0)
                        } else {
                            "-".into()
                        },
                        format!("{:.0}", c.doppler()),
                        match l {
                            Some(l) if l.frames > 0 => "subframes",
                            Some(l) if l.edge.is_some() => "bit sync",
                            _ if c.pulled_in() => "tracking",
                            _ => "pull-in",
                        }
                        .to_string(),
                        l.map_or(0, |l| l.frames).to_string(),
                        l.map_or(0, |l| l.bad).to_string(),
                        last.map_or("-".into(), |f| f.subframe.to_string()),
                        last.map_or("-".into(), |f| f.towc.to_string()),
                        l.and_then(|l| l.wn).map_or("-".into(), |w| w.to_string()),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for NavicRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for piece in iq.chunks(65_536) {
            self.front.process(piece);
            let chans = &self.front.channels;
            self.layers.retain(|p, _| chans.iter().any(|c| c.prn == *p));
            for c in self.front.channels.iter_mut() {
                let prompts = std::mem::take(&mut c.prompts);
                let layer = self.layers.entry(c.prn).or_default();
                for &p in &prompts {
                    layer.push(p, &mut self.found);
                }
                for f in self.found.drain(..) {
                    let tow = u64::from(f.towc) * 12;
                    let mut text = format!(
                        "I{:02} subframe {}: TOWC {} ({}d {:02}:{:02}:{:02} of the week)",
                        c.prn,
                        f.subframe,
                        f.towc,
                        tow / 86_400,
                        tow / 3600 % 24,
                        tow / 60 % 60,
                        tow % 60
                    );
                    let mut d = Decode::new(ID, String::new())
                        .field("prn", c.prn)
                        .field("subframe", f.subframe)
                        .field("towc", f.towc)
                        .field("tow_s", tow)
                        .field("alert", f.alert)
                        .field("autonav", f.autonav)
                        .field("cn0_dbhz", format!("{:.1}", c.cn0))
                        .field("doppler_hz", format!("{:.0}", c.doppler()));
                    if let Some(w) = f.wn {
                        text += &format!(", week {w}");
                        d = d.field("week", w);
                    }
                    if let (Some(m), Some(p)) = (f.msg_id, f.prn_id) {
                        text += &format!(", message {m} for PRN {p}");
                        d = d.field("message_id", m).field("prn_id", p);
                    }
                    if f.alert {
                        text += ", ALERT";
                    }
                    d.summary = text;
                    out.decodes.push(d);
                    self.decodes += 1;
                    self.last_frame_sample = Some(self.front.samples);
                }
            }
            if self.front.samples >= self.next_table {
                self.next_table = self.front.samples + FS as u64;
                out.tables.push(self.table());
            }
        }
    }

    fn status(&self) -> RxStatus {
        let locked = self
            .last_frame_sample
            .is_some_and(|t| self.front.samples - t < 15 * FS as u64);
        let best = self
            .front
            .channels
            .iter()
            .map(|c| c.cn0)
            .filter(|v| v.is_finite())
            .fold(f64::NAN, f64::max);
        let wn = self.layers.values().find_map(|l| l.wn);
        let text = if !self.front.channels.is_empty() {
            format!(
                "{} satellites, best {best:.0} dB-Hz, {} subframes{}",
                self.front.channels.len(),
                self.decodes,
                wn.map_or(String::new(), |w| format!(", week {w}"))
            )
        } else {
            format!("searching (PRN {})", self.front.search_prn)
        };
        RxStatus {
            locked,
            level_db: self.front.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.front.reset();
        self.layers.clear();
        self.last_frame_sample = None;
        self.next_table = FS as u64;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "doppler_range",
            "Doppler search (Hz)",
            self.front.range_hz(),
            500.0,
            20_000.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "doppler_range" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.params()[0].kind.check(value)?;
        self.front
            .set_range_hz(value.trim().parse().unwrap_or(10_000.0));
        Ok(())
    }
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            n_sats: 3,
            cn0_db: 45.0,
            doppler_hz: 3000.0,
            clock_ppm: 0.0,
            lead_symbols: 80,
            seed: 3,
        }
    }
}

impl Default for NavicGen {
    fn default() -> Self {
        Self::new(GenOptions::default())
    }
}

impl NavicGen {
    pub fn new(o: GenOptions) -> Self {
        let mut rng = Rng::new(o.seed);
        let amp = dsss::amp_for_cn0(o.cn0_db, f64::from(GEN_NOISE_VAR));
        let lead = o.lead_symbols.min(SYMBOLS);
        let mut sats = Vec::new();
        for (i, &prn) in GEN_PRNS.iter().take(o.n_sats.min(7)).enumerate() {
            let Some(code) = dsss::navic_code(prn) else {
                continue;
            };
            let dop = o.doppler_hz
                * if i == 0 {
                    1.0
                } else if i == 1 {
                    -0.5
                } else {
                    0.25 * i as f64
                };
            let mut s = Sat {
                sig: SigGen::new(&code, L5_HZ, dop, o.clock_ppm, amp, 37.5 * (i + 1) as f64),
                sym: [0; SYMBOLS],
                sym_pos: 0,
                ms: 0,
                sub: 3,
                towc: 4999 + i as u32,
            };
            make_sub(&mut s, &mut rng);
            s.sym_pos = SYMBOLS - lead;
            sats.push(s);
        }
        NavicGen { sats, rng }
    }
}

pub(super) fn make_sub(v: &mut Sat, rng: &mut Rng) {
    let mut b = [0u8; BITS];
    fec::put_bits(&mut b, 8, 17, v.towc);
    fec::put_bits(&mut b, 27, 2, u32::from(v.sub));
    for x in b[30..262].iter_mut() {
        *x = rng.bit();
    }
    if v.sub == 0 {
        fec::put_bits(&mut b, 30, 10, GEN_WEEK);
    }
    set_crc_tail(&mut b);
    v.sym = encode_subframe(&b);
    v.sym_pos = 0;
    v.sub = (v.sub + 1) & 3;
    v.towc += 1;
}

impl Generator for NavicGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let s = (GEN_NOISE_VAR / 2.0).sqrt();
        for o in out.iter_mut() {
            let (a, b) = self.rng.gauss2();
            let mut x = Complex32::new(a * s, b * s);
            for v in self.sats.iter_mut() {
                let sign = if v.sym[v.sym_pos] != 0 { -1.0 } else { 1.0 };
                let (z, wrapped) = v.sig.next(sign);
                x += z;
                if wrapped {
                    v.ms += 1;
                    if v.ms == 20 {
                        v.ms = 0;
                        v.sym_pos += 1;
                        if v.sym_pos == SYMBOLS {
                            make_sub(v, &mut self.rng);
                        }
                    }
                }
            }
            *o = x;
        }
    }
}

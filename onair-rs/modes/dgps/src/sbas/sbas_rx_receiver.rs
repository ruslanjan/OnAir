// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SBAS L1 (WAAS, EGNOS, MSAS, GAGAN, SDCM, BDSBAS, KASS): the geostationary
// satellites found and tracked by their own search (no GPS lock first), the
// 500 symbol/s convolutionally coded 250-bit messages with their CRC, and
// the message content. Ported from core/src/sbas and the SBAS parts of
// core/src/gnss (gnss_msg.cpp, gnss_track.cpp sbasLayer, gnss_sim.cpp).

use super::*;

impl Receiver for SbasRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // in pieces of at most one table period, so the tables come on time
        for piece in iq.chunks(65_536) {
            self.front.process(piece);
            let chans = &self.front.channels;
            self.layers.retain(|p, _| chans.iter().any(|c| c.prn == *p));
            for k in 0..self.front.channels.len() {
                let c = &mut self.front.channels[k];
                let prompts = std::mem::take(&mut c.prompts);
                let (prn, cn0, dop) = (c.prn, c.cn0, c.doppler());
                let layer = self.layers.entry(prn).or_default();
                for &p in &prompts {
                    layer.push(p, &mut self.msgs);
                }
                if !self.msgs.is_empty() {
                    self.handle(prn, cn0, dop, out);
                }
            }
            if self.front.samples >= self.next_table {
                self.next_table = self.front.samples + FS as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let locked = self
            .last_msg_sample
            .is_some_and(|t| self.front.samples - t < 5 * FS as u64);
        let best = self
            .front
            .channels
            .iter()
            .map(|c| c.cn0)
            .filter(|v| v.is_finite())
            .fold(f64::NAN, f64::max);
        let text = if locked {
            let masks = self.net.geos.values().filter(|g| g.mask_valid).count();
            format!(
                "{} satellites tracked, {} messages, {masks} with a PRN mask, best {best:.0} dB-Hz",
                self.front.channels.len(),
                self.net.total
            )
        } else if !self.front.channels.is_empty() {
            format!(
                "tracking {} satellites, best {best:.0} dB-Hz, no message yet",
                self.front.channels.len()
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
        self.net = Network::default();
        self.last_msg_sample = None;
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
            sats: vec![
                GenSat {
                    prn: 123,
                    doppler_hz: 1800.0,
                    cn0_db: 45.0,
                },
                GenSat {
                    prn: 127,
                    doppler_hz: -2300.0,
                    cn0_db: 43.0,
                },
                GenSat {
                    prn: 128,
                    doppler_hz: 650.0,
                    cn0_db: 41.0,
                },
            ],
            clock_ppm: 0.0,
            start_s: 345_595,
            seed: 1,
        }
    }
}

/// The 250 bits of message m of a satellite: a fixed rotation of types, plausible
/// content for the types the decoder reads and random bits for the others.
pub fn gen_message(prn: u8, m: u64) -> [u8; MSG_BITS] {
    let t = msg::TYPES[(m % 16) as usize];
    let mut r = Rng::new(u64::from(prn) * 1_000_003 + m);
    let mut d = [0u8; 212];
    for v in d.iter_mut() {
        *v = r.bit();
    }
    msg::synth_data(prn, m, t, &mut d);
    msg::build_message(m, t, &d)
}

impl Default for SbasGen {
    fn default() -> Self {
        Self::new(GenOptions::default())
    }
}

impl SbasGen {
    pub fn new(o: GenOptions) -> Self {
        let sats = o
            .sats
            .iter()
            .enumerate()
            .filter_map(|(k, s)| {
                let code = dsss::sbas_code(s.prn)?;
                let amp = dsss::amp_for_cn0(s.cn0_db, f64::from(GEN_NOISE_VAR));
                let mut st = SatState {
                    prn: s.prn,
                    sig: SigGen::new(
                        &code,
                        L1_HZ,
                        s.doppler_hz,
                        o.clock_ppm,
                        amp,
                        211.0 * (k + 1) as f64,
                    ),
                    m: o.start_s,
                    syms: Vec::new(),
                    enc: 0,
                };
                // the encoder state after the previous message
                let prev = gen_message(s.prn, o.start_s.wrapping_sub(1));
                let mut tmp = Vec::new();
                st.enc = fec::conv_encode(&prev, 0, &mut tmp);
                st.load();
                Some(st)
            })
            .collect();
        SbasGen {
            sats,
            noise: Rng::new(o.seed),
        }
    }
}

impl SatState {
    pub(super) fn load(&mut self) {
        let b = gen_message(self.prn, self.m);
        self.syms.clear();
        self.enc = fec::conv_encode(&b, self.enc, &mut self.syms);
    }
}

impl Generator for SbasGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let s = (GEN_NOISE_VAR / 2.0).sqrt();
        for o in out.iter_mut() {
            let (a, b) = self.noise.gauss2();
            let mut x = Complex32::new(a * s, b * s);
            for st in self.sats.iter_mut() {
                let k = ((st.sig.epoch % 1000) / 2) as usize;
                let sign = if st.syms.get(k).copied().unwrap_or(0) != 0 {
                    -1.0
                } else {
                    1.0
                };
                let (z, wrapped) = st.sig.next(sign);
                x += z;
                if wrapped && st.sig.epoch % 1000 == 0 {
                    st.m += 1;
                    st.load();
                }
            }
            *o = x;
        }
    }
}

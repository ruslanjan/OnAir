// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium test signal (port of `core/src/iridium/iridium_gen.cpp`): the satellites of a simple Iridium constellation model
// (66 satellites, 6 planes, 780 km, 86.4 degrees) seen from Dubai, each sending ring alerts (IRA) on the simplex channels,
// broadcast (IBC) and sync (ISY) bursts on its broadcast channel, pager messages (MSG), ACARS and SafetyCast in short burst
// data (IDA) and voice-like traffic bursts, with the Doppler shift and rate of its pass. DQPSK at 25 ksym/s, root raised cosine 0.4.

use super::*;

impl IridiumGen {
    pub fn new(id: ModeId, rate: f64, cfg: GenConfig) -> IridiumGen {
        let esn0 = 10f64.powf(cfg.esn0_db / 10.0);
        let k = (esn0 * SYMBOL_RATE * 2.0 / rate).sqrt();
        let sigma = 0.08f64.min(0.15 / k);
        let duplex = (0..240)
            .filter(|&ch| (channel_hz(ch) - cfg.centre_hz).abs() < 0.45 * rate - 45e3)
            .collect();
        IridiumGen {
            id,
            rate,
            t_start: sky_start(cfg.seed, cfg.n_sats.clamp(1, 4)),
            rng: Noise::new(cfg.seed as u64 * 7919 + 17),
            noise: Noise::new(cfg.seed as u64 + 21),
            sigma,
            amp: (sigma * k) as f32,
            dt: 1.0 / (rate * (1.0 + cfg.sro_ppm * 1e-6)),
            duplex,
            produced: 0,
            next_frame: 0,
            msg_idx: 0,
            msg_parts: Vec::new(),
            ida_parts: Vec::new(),
            ida_ctr: 0,
            ida_ch: 0,
            ida_sat: -1,
            ida_down: true,
            sbd_idx: 0,
            busy: Vec::new(),
            pend: Vec::new(),
            cfg,
        }
    }

    pub(super) fn in_band(&self, f: f64) -> bool {
        f.abs() < 0.45 * self.rate - 25e3
    }

    pub(super) fn sat_amp(&self, s: &SkySat) -> f32 {
        (self.amp as f64 * 10f64.powf(-4.0 * (1.0 - s.elev_deg.to_radians().sin()) / 20.0)) as f32
    }

    /// False when the burst would collide with one already scheduled.
    pub(super) fn add(
        &mut self,
        bits: Vec<u8>,
        downlink: bool,
        preamble: usize,
        ts: f64,
        f_abs: f64,
        s: &SkySat,
        amp: f32,
    ) -> bool {
        let (fd, dr) = if self.cfg.doppler {
            (s.doppler_hz, s.doppler_rate)
        } else {
            (0.0, 0.0)
        };
        let f_rel = f_abs + fd + self.cfg.cfo_hz - self.cfg.centre_hz;
        if !self.in_band(f_rel) {
            return false;
        }
        let dur = (preamble + UW_LEN + bits.len() / 2 + 2) as f64 / SYMBOL_RATE;
        if self
            .busy
            .iter()
            .any(|q| ts < q.t1 + 0.0008 && q.t0 < ts + dur + 0.0008 && (q.f - f_rel).abs() < 45e3)
        {
            return false;
        }
        self.busy.push(Slot {
            t0: ts,
            t1: ts + dur,
            f: f_rel,
        });
        let b = TestBurst {
            bits,
            downlink,
            preamble,
            start_sec: ts,
            freq_hz: f_rel,
            doppler_rate: dr,
            amplitude: amp,
            phase: (self.rng.next_u32() & 0xffff) as f64 * (2.0 * PI / 65536.0),
        };
        self.pend.push(shape(&b));
        true
    }

    pub(super) fn schedule_frame(&mut self, fno: i64) {
        let t = fno as f64 * 0.09;
        self.busy.retain(|q| q.t1 >= t - 0.01);
        let mut skyv = sky(self.t_start + t, 1.0, 1626e6);
        skyv.truncate(self.cfg.n_sats.clamp(1, 4));
        skyv.sort_by_key(|s| s.id);
        let ahead = sky(self.t_start + t + 1.0, -90.0, 1626e6);
        // pager messages from the first satellite, a part every 5 frames, on simplex access 11
        if let Some(s) = skyv.first().copied()
            && fno % 5 == 0
        {
            if self.msg_parts.is_empty() {
                let m = self.msg_idx % 4;
                self.msg_parts =
                    build_msg_parts(PAGER_RIC[m], (self.msg_idx % 64) as i32, PAGER_TEXTS[m]);
                self.msg_idx += 1;
            }
            let amp = self.sat_amp(&s);
            let bits = self.msg_parts[0].clone();
            if self.add(
                bits,
                true,
                PREAMBLE_LONG,
                t + 0.0002,
                channel_hz(250),
                &s,
                amp,
            ) {
                self.msg_parts.remove(0);
            }
        }
        // short burst data: ACARS and SafetyCast as IDA fragments, one a frame in the second downlink slot
        if self.cfg.sbd && !skyv.is_empty() && !self.duplex.is_empty() {
            if self.ida_parts.is_empty() && fno % 25 == 0 {
                let i = self.sbd_idx % 4;
                self.ida_down = i == 3 || !ACARS[i].4;
                let pk = if i == 3 {
                    build_sbd_safetycast(
                        1,
                        31,
                        "09",
                        1,
                        SAFETYCAST_TEXT,
                        (self.sbd_idx % 256) as u8,
                        false,
                    )
                } else {
                    let a = ACARS[i];
                    build_sbd_acars(a.0, a.1, a.2, a.3, a.4, a.5, i == 1)
                };
                self.ida_parts = split_ida(&pk);
                self.ida_ctr = 0;
                self.ida_ch = self.duplex[(self.sbd_idx * 53 + 7) % self.duplex.len()];
                self.ida_sat = skyv[0].id;
                self.sbd_idx += 1;
            }
            if !self.ida_parts.is_empty() {
                match skyv.iter().find(|q| q.id == self.ida_sat).copied() {
                    None => self.ida_parts.clear(),
                    Some(s) => {
                        let more = self.ida_parts.len() > 1;
                        let amp = self.sat_amp(&s);
                        let bits = build_ida(&self.ida_parts[0], self.ida_ctr, more);
                        let ch = channel_hz(self.ida_ch);
                        if self.add(
                            bits,
                            self.ida_down,
                            PREAMBLE_SHORT,
                            t + 0.0558 + 0.00828,
                            ch,
                            &s,
                            amp,
                        ) {
                            self.ida_parts.remove(0);
                            self.ida_ctr = (self.ida_ctr + 1) % 8;
                        }
                    }
                }
            }
        }
        for (j, s) in skyv.iter().enumerate() {
            let amp = self.sat_amp(s);
            let mut heading = 0.0;
            for q in &ahead {
                if q.id == s.id {
                    heading = ((q.lon - s.lon) * s.lat.to_radians().cos()).atan2(q.lat - s.lat);
                }
            }
            let beam = ((fno + 13 * s.id as i64) % 48) as i32;
            let (mut lat, mut lon, mut alt) = (s.lat, s.lon, s.alt_km);
            if fno % 2 == 0 {
                (lat, lon) = beam_centre(s, heading, beam);
                alt = 0.0;
            }
            let mut tmsi = Vec::new();
            if self.rng.next_u32() % 100 < 15 {
                let np = 1 + self.rng.next_u32() % 2;
                for _ in 0..np {
                    tmsi.push(self.rng.next_u32());
                }
            }
            const RA_CH: [i32; 4] = [246, 243, 240, 249];
            let bits = build_ira(s.id, beam, lat, lon, alt, &tmsi);
            self.add(
                bits,
                true,
                PREAMBLE_LONG,
                t + 0.0002,
                channel_hz(RA_CH[j & 3]),
                s,
                amp,
            );
            if !self.duplex.is_empty() {
                let bc = self.duplex[(s.id as usize * 37) % self.duplex.len()];
                let t_dl = t + 0.0558;
                let bits = if fno % 2 == 0 {
                    build_ibc(s.id, beam, SYNTH_EPOCH + t_dl)
                } else {
                    build_isy()
                };
                self.add(bits, true, PREAMBLE_SHORT, t_dl, channel_hz(bc), s, amp);
                if self.cfg.voice {
                    for slot in 1..4 {
                        if self.rng.next_u32() % 100 >= 40 {
                            continue;
                        }
                        let ch = self.duplex[self.rng.next_u32() as usize % self.duplex.len()];
                        let bits = build_voice_like(&mut self.rng);
                        self.add(
                            bits,
                            true,
                            PREAMBLE_SHORT,
                            t_dl + slot as f64 * 0.00828,
                            channel_hz(ch),
                            s,
                            amp,
                        );
                    }
                }
            }
        }
    }

    /// Fill `out` with the next samples (bursts plus noise).
    pub fn fill(&mut self, out: &mut [C]) {
        out.fill(C::default());
        let n = out.len() as u64;
        let t0 = self.produced as f64 * self.dt;
        let t1 = (self.produced + n) as f64 * self.dt;
        while (self.next_frame as f64) * 0.09 < t1 + 0.1 {
            let f = self.next_frame;
            self.schedule_frame(f);
            self.next_frame += 1;
        }
        let mut i = 0;
        while i < self.pend.len() {
            if self.pend[i].ts - 0.001 < t1 {
                render(&self.pend[i], t0, self.dt, out);
            }
            if self.pend[i].end_sec() < t1 {
                self.pend.swap_remove(i);
            } else {
                i += 1;
            }
        }
        self.noise.add_sigma(out, self.sigma);
        self.produced += n;
    }

    /// Noise sigma per component (for SNR figures).
    pub fn sigma(&self) -> f64 {
        self.sigma
    }
}

impl Generator for IridiumGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C]) {
        self.fill(out);
    }
}

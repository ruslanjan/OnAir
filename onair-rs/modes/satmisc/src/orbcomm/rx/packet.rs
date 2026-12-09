// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A spectrum of the input (Hann, about 60 Hz bins, averaged, smoothed over 5 kHz) finds the downlinks: peaks 4 dB over
// the median floor, narrower than 15 kHz (the APT weather satellites nearby are wider), inside 137.15 - 137.85 MHz when
// the tuned frequency is known. Each downlink gets a decoder: mixed to 0 Hz, filtered and decimated in two steps to
// about 50 kHz, the carrier from the square of the signal (SDPSK is a BPSK at +-1200 Hz: the square holds two lines
// 4800 Hz apart), then a fine mixer steered by a frequency locked loop on the differential phase, AGC, the RRC matched
// filter, a symbol clock with interpolation, differential detection, the sync word search in both polarities, 12-byte
// packets with their Fletcher checksum, 600-byte frames. A decoder without frames for some seconds lets its downlink go.

use super::*;

impl OrbcommRx {
    pub(super) fn packet(&mut self, i: usize, p: &[u8; PKT_BYTES]) {
        let now = self.now();
        if !fletcher_ok(p) {
            self.dec[i].pkt_bad += 1;
            self.blocks_bad += 1;
            let s = self.dec[i].sat;
            if s >= 0 {
                self.sat_entry(s).bad += 1;
            }
            return;
        }
        self.dec[i].pkt_ok += 1;
        self.blocks_ok += 1;
        self.dec[i].last_good = now;
        let ty = type_of(p[0]);
        self.type_count[ty as usize] += 1;
        if ty == PktType::Sync {
            let id = i32::from(p[3]);
            if self.dec[i].sat != id {
                self.dec[i].sat = id;
                let f = self.abs_hz(&self.dec[i]);
                let dop = f - self.nominal_hz(f);
                let first = !self.sats.contains_key(&id);
                self.say(&format!(
                    "satellite {id} on {:.4} MHz (Doppler {dop:+.0} Hz)",
                    f / 1e6
                ));
                if first {
                    self.decodes.push(
                        Decode::new(
                            ID,
                            format!(
                                "Orbcomm satellite {id} on {:.4} MHz, Doppler {dop:+.0} Hz",
                                f / 1e6
                            ),
                        )
                        .field("satellite", id)
                        .field("mhz", format!("{:.5}", f / 1e6))
                        .field("doppler_hz", format!("{dop:.0}")),
                    );
                }
            }
            self.dec[i].frames += 1;
            let s = self.dec[i].sat;
            self.sat_entry(s).frames += 1;
        }
        let sat = self.dec[i].sat;
        if sat >= 0 {
            let f = self.abs_hz(&self.dec[i]);
            let nominal = self.nominal_hz(f);
            let snr = db(1.0 / self.dec[i].var.max(1e-4)) as f32;
            let s = self.sat_entry(sat);
            s.packets += 1;
            s.last_heard = now;
            s.chan = i as i32;
            s.freq_hz = f;
            s.nominal_hz = nominal;
            s.doppler_hz = f - nominal;
            s.snr_db = snr;
            let mut dec = None;
            match ty {
                PktType::Ephemeris => {
                    let (x, y, z, _) = unpack_ephemeris(p);
                    let (la, lo, h) = ecef_to_geo(x, y, z);
                    s.lat = la;
                    s.lon = lo;
                    s.alt_km = h;
                    s.has_pos = true;
                    s.pos_time = now;
                    if now - s.last_pos_decode >= 10.0 {
                        s.last_pos_decode = now;
                        dec = Some(
                            Decode::new(ID, format!("Orbcomm {sat}: {la:.2} {lo:.2}, {h:.0} km"))
                                .field("satellite", sat)
                                .field("altitude_km", format!("{h:.1}"))
                                .at(la, lo),
                        );
                    }
                }
                PktType::Elements => {
                    let first = !s.has_elements;
                    s.has_elements = true;
                    s.incl_deg = f32::from(u16_at(p, 2)) / 100.0;
                    s.raan_deg = f32::from(u16_at(p, 4)) / 100.0;
                    s.arg_lat_deg = f32::from(u16_at(p, 6)) / 100.0;
                    s.period_min = f32::from(u16_at(p, 8)) / 100.0;
                    if first {
                        dec = Some(
                            Decode::new(ID, format!("Orbcomm {sat}: {}", describe(p)))
                                .field("satellite", sat)
                                .field("inclination", s.incl_deg)
                                .field("raan", s.raan_deg)
                                .field("period_min", s.period_min),
                        );
                    }
                }
                PktType::Downlink | PktType::Uplink => {
                    let up = ty == PktType::Uplink;
                    let base = if up { 148.0 } else { 137.0 };
                    let v: Vec<f64> = (0..usize::from(p[1]).min(4))
                        .map(|k| base + f64::from(u16_at(p, 2 + 2 * k)) * 0.0025)
                        .collect();
                    let tgt = if up {
                        &mut s.uplinks_mhz
                    } else {
                        &mut s.downlinks_mhz
                    };
                    if *tgt != v {
                        *tgt = v;
                        dec = Some(
                            Decode::new(ID, format!("Orbcomm {sat}: {}", describe(p)))
                                .field("satellite", sat),
                        );
                    }
                }
                _ => {}
            }
            if let Some(d) = dec {
                self.decodes.push(d);
            }
        }
        if ty == PktType::Sync || ty == PktType::Fill {
            return;
        }
        let line = format!("sat {sat:3}  ch {i}  {}", describe(p));
        self.say(&line);
        if ty == PktType::Message {
            let key = ((sat & 0xFFFF) << 8) | i32::from(p[1]);
            // the parts must arrive in order: a message with a part missing (a bad checksum) is dropped
            let part = p[2] & 0x7F;
            if self.msg_parts.len() > 256 {
                self.msg_parts.clear();
            }
            let m = self
                .msg_parts
                .entry(key)
                .or_insert_with(|| (String::new(), u8::MAX));
            if part == 0 {
                *m = (String::new(), 0);
            }
            if m.1 != part {
                m.1 = u8::MAX;
                return;
            }
            m.1 = part.saturating_add(1);
            if m.0.len() < 1024 {
                m.0.extend(p[3..10].iter().map(|&c| {
                    if (32..127).contains(&c) {
                        c as char
                    } else {
                        '.'
                    }
                }));
            }
            if p[2] & 0x80 != 0 {
                let text = m.0.trim_end().to_owned();
                self.msg_parts.remove(&key);
                if self.msg_parts.len() > 64 {
                    self.msg_parts.clear();
                }
                self.messages += 1;
                self.say(&format!("message {} complete: {text}", p[1]));
                self.decodes.push(
                    Decode::new(ID, format!("Orbcomm {sat} message {}: {text}", p[1]))
                        .field("satellite", sat)
                        .field("message_id", p[1])
                        .field("text", text),
                );
            }
        }
    }

    pub(super) fn interp(d: &Dec, t: f64) -> Complex32 {
        let i = t.floor() as i64;
        let fr = (t - i as f64) as f32;
        let a = d.hist[i.rem_euclid(HIST as i64) as usize];
        let b = d.hist[(i + 1).rem_euclid(HIST as i64) as usize];
        a + (b - a) * fr
    }

    pub(super) fn symbol_out(&mut self, i: usize, y: Complex32, m: Complex32) {
        let sps = self.sps;
        let d = &mut self.dec[i];
        d.sym_pw = 0.99 * d.sym_pw + 0.01 * y.norm_sqr();
        if !d.have_prev {
            d.y_prev = y;
            d.have_prev = true;
            return;
        }
        let e = (((y - d.y_prev) * m.conj()).re / d.sym_pw.max(1e-9)).clamp(-1.0, 1.0);
        let e = f64::from(e);
        let (kp, ki) = (0.02 * sps, 2e-4 * sps);
        d.sps_adj = (d.sps_adj - ki * e).clamp(-0.01 * sps, 0.01 * sps);
        d.t_next += sps + d.sps_adj - kp * e;
        d.sps_avg += 0.002 * (d.sps_adj - d.sps_avg);
        let z = y * d.y_prev.conj();
        d.y_prev = y;
        let az = z.norm();
        if !(az > 1e-12) {
            return;
        }
        let zu = z / az;
        let th = 0.5 * f64::from((-(zu * zu)).arg());
        let kf = if d.locked { 0.008 } else { 0.02 };
        d.fd += kf * th * SYMBOL_RATE / (2.0 * PI);
        d.th_avg = 0.95 * d.th_avg + 0.05 * th;
        d.var = 0.995 * d.var + 0.005 * th * th;
        let zr = zu * Complex32::from_polar(1.0, -d.th_avg as f32);
        let bit = u8::from(zr.im > 0.0);
        self.frame_bit(i, bit);
    }

    pub(super) fn dec_sample(&mut self, i: usize, s: Complex32) {
        {
            let d = &mut self.dec[i];
            d.level_db = 0.999 * d.level_db + 0.001 * (10.0 * (s.norm_sqr() + 1e-20).log10());
            if d.state == DecState::Acquiring {
                d.acq.push(s);
                if d.acq.len() >= ACQ_N {
                    self.acquire(i);
                }
                return;
            }
        }
        let sps = self.sps;
        let fs1 = self.fs1;
        let d = &mut self.dec[i];
        d.ph_b -= 2.0 * PI * d.fd / fs1;
        if d.ph_b.abs() > PI {
            d.ph_b = ieee_rem(d.ph_b, 2.0 * PI);
        }
        let mut s = s * Complex32::from_polar(1.0, d.ph_b as f32);
        d.pw = 0.995 * d.pw + 0.005 * s.norm_sqr();
        s /= d.pw.max(1e-20).sqrt();
        let r = d.rrc.push(s).unwrap_or_default();
        d.hist[(d.n_s.rem_euclid(HIST as i64)) as usize] = r;
        d.n_s += 1;
        let mut guard = 0;
        while self.dec[i].t_next <= self.dec[i].n_s as f64 - 2.0
            && self.dec[i].state >= DecState::Tracking
            && guard < 8
        {
            guard += 1;
            let t = self.dec[i].t_next;
            let y = Self::interp(&self.dec[i], t);
            let m = Self::interp(&self.dec[i], t - sps / 2.0);
            self.symbol_out(i, y, m);
            let d = &mut self.dec[i];
            if d.t_next <= t {
                d.t_next = t + sps;
            }
            // far behind (a stall): jump to now
            if d.t_next < d.n_s as f64 - HIST as f64 / 2.0 {
                d.t_next = d.n_s as f64;
            }
        }
        let tn = self.now();
        let d = &mut self.dec[i];
        if d.state == DecState::Tracking && tn - d.start_track > 3.5 {
            d.attempts += 1;
            if d.attempts >= 3 {
                self.release(i, true);
            } else {
                d.state = DecState::Acquiring;
                d.acq.clear();
            }
        } else if d.state == DecState::Locked && tn - d.last_good > 5.0 {
            d.locked = false;
            d.state = DecState::Tracking;
            d.start_track = tn;
            d.sync_lost += 1;
        }
        if self.dec[i].state >= DecState::Tracking && self.dec[i].fd.abs() > 11e3 {
            self.release(i, false);
        }
    }

    pub(super) fn feed_one(&mut self, x: Complex32) {
        self.detect_feed(x);
        for i in 0..CHANNELS {
            if self.dec[i].state == DecState::Free {
                continue;
            }
            let d = &mut self.dec[i];
            let v = Complex64::new(f64::from(x.re), f64::from(x.im)) * d.rot_a;
            d.rot_a *= d.step_a;
            d.rot_n += 1;
            if d.rot_n >= 4096 {
                d.rot_a /= d.rot_a.norm();
                d.rot_n = 0;
            }
            let mut a = Complex32::new(v.re as f32, v.im as f32);
            if let Some(fa) = d.fa.as_mut() {
                match fa.push(a) {
                    Some(y) => a = y,
                    None => continue,
                }
            }
            let Some(b) = d.fb.push(a) else { continue };
            self.dec_sample(i, b);
        }
        self.n_in += 1;
    }

    pub(super) fn dedupe(&mut self) {
        for i in 0..CHANNELS {
            for j in i + 1..CHANNELS {
                let (a, b) = (&self.dec[i], &self.dec[j]);
                if a.state < DecState::Tracking || b.state < DecState::Tracking {
                    continue;
                }
                if (a.fc + a.fd - b.fc - b.fd).abs() < 3e3 {
                    let k = if a.pkt_ok >= b.pkt_ok { j } else { i };
                    self.release(k, false);
                }
            }
        }
        for i in self.max_ch..CHANNELS {
            if self.dec[i].state != DecState::Free {
                self.release(i, false);
            }
        }
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let chans = self.channels();
        for (i, d) in self.dec.iter().enumerate() {
            for s in self.sats.values_mut() {
                if s.chan == i as i32 && (d.state == DecState::Free || d.sat != s.id) {
                    s.chan = -1;
                }
            }
        }
        let st = |s: DecState| match s {
            DecState::Free => "free",
            DecState::Acquiring => "acquiring",
            DecState::Tracking => "tracking",
            DecState::Locked => "frame lock",
        };
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Orbcomm decoders".into(),
            columns: [
                "Decoder",
                "State",
                "MHz",
                "Doppler Hz",
                "SNR dB",
                "Satellite",
                "Clock ppm",
                "Packets",
                "Bad",
                "Frames",
            ]
            .map(String::from)
            .to_vec(),
            rows: chans
                .iter()
                .enumerate()
                .filter(|(_, c)| c.state != DecState::Free)
                .map(|(i, c)| {
                    vec![
                        i.to_string(),
                        st(c.state).into(),
                        format!("{:.4}", c.freq_hz / 1e6),
                        format!("{:+.0}", c.doppler_hz),
                        format!("{:.1}", c.snr_db),
                        if c.sat >= 0 {
                            c.sat.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:+.0}", c.clock_ppm),
                        c.pkt_ok.to_string(),
                        c.pkt_bad.to_string(),
                        c.frames.to_string(),
                    ]
                })
                .collect(),
        });
        let list = |v: &[f64]| {
            v.iter()
                .map(|f| format!("{f:.4}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        out.tables.push(TableOut {
            key: "satellites".into(),
            title: "Orbcomm satellites".into(),
            columns: [
                "Satellite",
                "MHz",
                "Doppler Hz",
                "SNR dB",
                "Lat",
                "Lon",
                "Alt km",
                "Incl",
                "Period min",
                "Packets",
                "Bad",
                "Frames",
                "Heard s ago",
                "Downlinks MHz",
                "Uplinks MHz",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .sats
                .values()
                .map(|s| {
                    vec![
                        s.id.to_string(),
                        format!("{:.4}", s.freq_hz / 1e6),
                        format!("{:+.0}", s.doppler_hz),
                        format!("{:.1}", s.snr_db),
                        if s.has_pos {
                            format!("{:.2}", s.lat)
                        } else {
                            String::new()
                        },
                        if s.has_pos {
                            format!("{:.2}", s.lon)
                        } else {
                            String::new()
                        },
                        if s.has_pos {
                            format!("{:.0}", s.alt_km)
                        } else {
                            String::new()
                        },
                        if s.has_elements {
                            format!("{:.2}", s.incl_deg)
                        } else {
                            String::new()
                        },
                        if s.has_elements {
                            format!("{:.2}", s.period_min)
                        } else {
                            String::new()
                        },
                        s.packets.to_string(),
                        s.bad.to_string(),
                        s.frames.to_string(),
                        format!("{:.0}", now - s.last_heard),
                        list(&s.downlinks_mhz),
                        list(&s.uplinks_mhz),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "types".into(),
            title: "Orbcomm packet types".into(),
            columns: vec!["Type".into(), "Count".into()],
            rows: (0..TYPE_SLOTS)
                .map(|k| {
                    let t = [
                        PktType::Sync,
                        PktType::Message,
                        PktType::Uplink,
                        PktType::Downlink,
                        PktType::Ephemeris,
                        PktType::Elements,
                        PktType::Network,
                        PktType::Fill,
                        PktType::Other,
                    ][k];
                    vec![type_label(t).into(), self.type_count[k].to_string()]
                })
                .collect(),
        });
    }

    pub(super) fn flush(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.decodes);
        if !self.log.is_empty() {
            out.text.push(TextOut {
                channel: "packets".into(),
                text: std::mem::take(&mut self.log),
            });
        }
    }
}

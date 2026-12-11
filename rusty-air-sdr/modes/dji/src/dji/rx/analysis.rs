// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DJI drone receiver (port of `core/src/dji/dji_rx.cpp`). Receive only; the encrypted video link is never decoded.
//
// A power envelope in 10 us steps against a running noise floor cuts the input into bursts. Each burst's spectrum (1024-point
// FFTs, the idle noise spectrum taken off) gives up to three signals 3 MHz or wider; each is mixed to the centre, resampled to
// 15.36 Msps (30.72 for a wide one), its on-time measured and its cyclic-prefix correlation (OFDM-likeness at 15 kHz spacing)
// taken. Bursts are gathered into tracks by frequency and width, and a track is classified from its width, burst period,
// duty cycle and OFDM-likeness as OcuSync-like, Lightbridge-like or unknown wideband OFDM: a guess from the signal's shape,
// with a confidence. A burst of DroneID's length and width is handed to the DroneID receiver (proto.rs): when its two
// Zadoff-Chu symbols are found and the CRC-24 holds, the drone's serial number, position, home point and pilot position are
// read as sent in the clear.

use super::*;

impl DjiReceiver {
    pub(super) fn analyze(&mut self, start: u64, end: u64, out: &mut RxOutput) {
        let pad = (PAD_SEC * self.fs) as u64;
        let oldest = self.total.saturating_sub(self.ring.len() as u64);
        let s0 = oldest.max(start.saturating_sub(pad));
        let s1 = self.total.min(end + pad);
        if s1 <= s0 + 64 || start < oldest {
            return;
        }
        let seg = self.copy_out(s0, (s1 - s0) as usize);
        let specs = self.measure(&seg, (start - s0) as usize, (end - s0) as usize);
        for sp in specs {
            self.analyze_signal(&seg, s0, sp, out);
        }
    }

    pub(super) fn analyze_signal(
        &mut self,
        seg: &[Complex32],
        s0: u64,
        (off_hz, bw_hz, clipped): (f64, f64, bool),
        out: &mut RxOutput,
    ) {
        // the signal alone: mixed to the centre and filtered, at a rate that gives a whole prefix length
        let narrow = bw_hz <= 12e6;
        let ro = if narrow { proto::FS } else { 2.0 * proto::FS };
        let mut mixed = seg.to_vec();
        mix_in_place(&mut mixed, -off_hz, self.fs, 0.0);
        let n_out = (mixed.len() as f64 * ro / self.fs) as usize;
        let r = if narrow {
            &self.rs_narrow
        } else {
            &self.rs_wide
        }
        .run(&mixed, 0.0, n_out);
        // its envelope in 10 us steps: where it is on
        let eb = ((ro * BIN_SEC).round() as usize).max(16);
        let ne = r.len() / eb;
        if ne < 8 {
            return;
        }
        let env: Vec<f64> = (0..ne)
            .map(|j| {
                r[j * eb..(j + 1) * eb]
                    .iter()
                    .map(|v| f64::from(v.norm_sqr()))
                    .sum::<f64>()
                    / eb as f64
            })
            .collect();
        let mut sorted = env.clone();
        sorted.sort_by(f64::total_cmp);
        let lo = sorted[ne / 6];
        let hi = sorted[ne * 2 / 3..].iter().sum::<f64>() / (ne - ne * 2 / 3) as f64;
        if hi < 2.0 * lo || hi <= 0.0 {
            return;
        }
        let thr = lo + 0.35 * (hi - lo);
        let (mut best_a, mut best_b, mut ca, mut gap) = (-1i64, -1i64, -1i64, 0);
        for j in 0..=ne as i64 {
            let on = (j as usize) < ne && env[j as usize] > thr;
            if on {
                if ca < 0 {
                    ca = j;
                }
                gap = 0;
                if best_a < 0 || j - ca > best_b - best_a {
                    best_a = ca;
                    best_b = j;
                }
            } else if ca >= 0 {
                gap += 1;
                if gap > 2 || j == ne as i64 {
                    ca = -1;
                    gap = 0;
                }
            }
        }
        if best_a < 0 || best_b - best_a < 1 {
            return;
        }
        let dur_s = (best_b - best_a + 1) as f64 * eb as f64 / ro;
        let t = s0 as f64 / self.fs + best_a as f64 * eb as f64 / ro;
        if dur_s < 20e-6 {
            return;
        }
        let pw = env[best_a as usize..=best_b as usize].iter().sum::<f64>()
            / (best_b - best_a + 1) as f64;
        let level_db = db10(pw);
        let snr_db = db10((pw - lo).max(lo * 1e-3) / lo.max(1e-30));
        self.bursts_total += 1;
        let (o0, o1) = (
            best_a as usize * eb,
            r.len().min((best_b as usize + 1) * eb),
        );
        let mut rho = 0.0f32;
        if o1 > o0 + 1000 {
            let a = o0.saturating_sub(400);
            let nfft = (ro / 15e3).round() as usize;
            let cp = (nfft as f64 * 72.0 / 1024.0).round() as usize;
            let lim = (o1 - a).min(14 * (nfft + cp) + 2 * (nfft + cp) + nfft);
            let xs = &r[a..a + lim];
            rho = cp_metric(xs, nfft, cp).max(cp_metric(xs, nfft / 2, (cp / 2).max(2)));
        }
        if rho >= if bw_hz > 12e6 { 0.6 } else { 0.35 } {
            self.bursts_ofdm += 1;
        }
        let ki = self.associate(off_hz, bw_hz, t);
        let center = self.center_hz;
        let k = &mut self.tracks[ki];
        let a = if k.bursts > 0 { 0.2 } else { 1.0 };
        k.offset_hz += a * (off_hz - k.offset_hz);
        k.bw_mhz += a * (bw_hz / 1e6 - k.bw_mhz);
        k.clipped = clipped;
        k.bursts += 1;
        k.level_db = level_db as f32;
        k.snr_db = snr_db as f32;
        k.last_sec = t;
        k.obs.push_back((t, dur_s, rho));
        if k.obs.len() > 64 {
            k.obs.pop_front();
        }
        self.last_snr = snr_db as f32;
        self.dirty = true;
        // DroneID: a burst of its length and width (longer when something else is on at the same time), on a signal that
        // is not a fast burst train
        let dur_us = dur_s * 1e6;
        if self.decode_id
            && narrow
            && (520.0..=1500.0).contains(&dur_us)
            && (6.5e6..=11.8e6).contains(&bw_hz)
            && k.allow_decode()
        {
            let br = proto::receive_burst(&r);
            if br.zc {
                k.zc = true;
                match br.id {
                    Some(id) => {
                        k.decoded += 1;
                        self.ok += 1;
                        self.last_id_sec = t;
                        let freq = if center > 0.0 {
                            (center + k.offset_hz) / 1e6
                        } else {
                            0.0
                        };
                        let track_id = k.id;
                        let cfo = br.cfo_hz + off_hz;
                        self.drone(id, t, br.snr_db, freq, track_id, cfo, out);
                    }
                    None => {
                        k.failed += 1;
                        self.bad += 1;
                    }
                }
            }
        }
        Self::classify(&mut self.tracks[ki], center);
    }

    pub(super) fn drone(
        &mut self,
        id: DroneId,
        t: f64,
        snr: f32,
        freq_mhz: f64,
        track: u32,
        cfo: f64,
        out: &mut RxOutput,
    ) {
        let mut d = Decode::new(ID, "")
            .field("serial", &id.serial)
            .field("seq", id.seq)
            .field("state", format!("0x{:04X}", id.state))
            .field("altitude_m", format!("{:.2}", id.altitude_m()))
            .field("height_m", format!("{:.2}", id.height_m()))
            .field("v_north", id.v_north)
            .field("v_east", id.v_east)
            .field("v_up", id.v_up)
            .field("yaw", id.yaw)
            .field("gps_ms", id.gps_ms)
            .field("device_type", id.device_type)
            .field("version", id.version)
            .field("duml_crc_ok", id.crc16_ok)
            .field("snr_db", format!("{snr:.1}"))
            .field("offset_hz", format!("{cfo:.0}"))
            .field("track", track);
        if !id.uuid.is_empty() {
            d = d.field("uuid", &id.uuid);
        }
        if freq_mhz > 0.0 {
            d = d
                .field("freq_mhz", format!("{freq_mhz:.2}"))
                .field("band", band_of(freq_mhz));
        }
        let mut s = format!("DroneID {}", id.serial);
        if proto::sane(id.lat(), id.lon()) {
            s += &format!(
                " {} {} alt {:.1} m height {:.1} m",
                fmt_lat(id.lat()),
                fmt_lon(id.lon()),
                id.altitude_m(),
                id.height_m()
            );
            d = d
                .field("lat", format!("{:.6}", id.lat()))
                .field("lon", format!("{:.6}", id.lon()))
                .at(id.lat(), id.lon());
        } else {
            s += " (no position)";
        }
        if proto::sane(id.home_lat(), id.home_lon()) {
            d = d
                .field("home_lat", format!("{:.6}", id.home_lat()))
                .field("home_lon", format!("{:.6}", id.home_lon()));
            s += &format!(
                ", home {} {}",
                fmt_lat(id.home_lat()),
                fmt_lon(id.home_lon())
            );
        }
        if proto::sane(id.app_lat(), id.app_lon()) {
            d = d
                .field("pilot_lat", format!("{:.6}", id.app_lat()))
                .field("pilot_lon", format!("{:.6}", id.app_lon()));
            s += &format!(
                ", pilot {} {}",
                fmt_lat(id.app_lat()),
                fmt_lon(id.app_lon())
            );
        }
        d.summary = s;
        out.decodes.push(d);
        match self.drones.iter_mut().find(|x| x.last.serial == id.serial) {
            Some(x) => {
                x.last = id;
                x.packets += 1;
                x.last_sec = t;
                x.snr_db = snr;
                x.freq_mhz = freq_mhz;
            }
            None => {
                if self.drones.len() >= DRONES_MAX
                    && let Some(old) = self
                        .drones
                        .iter()
                        .enumerate()
                        .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                        .map(|x| x.0)
                {
                    self.drones.remove(old);
                }
                self.drones.push(Drone {
                    last: id,
                    packets: 1,
                    last_sec: t,
                    snr_db: snr,
                    freq_mhz,
                });
            }
        }
    }

    pub(super) fn tables(&mut self, out: &mut RxOutput) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let tn = self.now();
        let mut tr: Vec<&Track> = self.tracks.iter().collect();
        tr.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec).then(a.id.cmp(&b.id)));
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "dji_signals".into(),
            title: "Wideband signals (classified by shape: a guess unless DroneID was decoded)"
                .into(),
            columns: s(&[
                "Track",
                "Class",
                "Conf %",
                "MHz",
                "Offset MHz",
                "Width MHz",
                "Period ms",
                "Regular %",
                "Burst us",
                "Duty %",
                "OFDM",
                "Bursts",
                "DroneID ok",
                "SNR dB",
                "Age s",
                "Note",
            ]),
            rows: tr
                .iter()
                .map(|k| {
                    let f = if self.center_hz > 0.0 {
                        (self.center_hz + k.offset_hz) / 1e6
                    } else {
                        0.0
                    };
                    vec![
                        k.id.to_string(),
                        k.cls.name().into(),
                        format!("{:.0}", k.conf * 100.0),
                        if f > 0.0 {
                            format!("{f:.2}")
                        } else {
                            String::new()
                        },
                        format!("{:+.2}", k.offset_hz / 1e6),
                        format!("{:.1}", k.bw_mhz),
                        if k.period_ms > 0.0 {
                            format!("{:.2}", k.period_ms)
                        } else {
                            String::new()
                        },
                        format!("{:.0}", k.period_q * 100.0),
                        format!("{:.0}", k.dur_us),
                        format!("{:.0}", k.duty * 100.0),
                        format!("{:.2}", k.ofdm),
                        k.bursts.to_string(),
                        k.decoded.to_string(),
                        format!("{:.1}", k.snr_db),
                        format!("{:.1}", tn - k.last_sec),
                        k.note.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "dji_drones".into(),
            title: "DJI DroneID".into(),
            columns: s(&[
                "Serial",
                "Lat",
                "Lon",
                "Alt m",
                "Height m",
                "Home lat",
                "Home lon",
                "Pilot lat",
                "Pilot lon",
                "Packets",
                "MHz",
                "SNR dB",
                "Age s",
            ]),
            rows: self
                .drones
                .iter()
                .map(|d| {
                    let id = &d.last;
                    let p = |ok: bool, v: f64| if ok { format!("{v:.6}") } else { String::new() };
                    let (a, h, ap) = (
                        proto::sane(id.lat(), id.lon()),
                        proto::sane(id.home_lat(), id.home_lon()),
                        proto::sane(id.app_lat(), id.app_lon()),
                    );
                    vec![
                        id.serial.clone(),
                        p(a, id.lat()),
                        p(a, id.lon()),
                        format!("{:.1}", id.altitude_m()),
                        format!("{:.1}", id.height_m()),
                        p(h, id.home_lat()),
                        p(h, id.home_lon()),
                        p(ap, id.app_lat()),
                        p(ap, id.app_lon()),
                        d.packets.to_string(),
                        if d.freq_mhz > 0.0 {
                            format!("{:.2}", d.freq_mhz)
                        } else {
                            String::new()
                        },
                        format!("{:.1}", d.snr_db),
                        format!("{:.1}", tn - d.last_sec),
                    ]
                })
                .collect(),
        });
    }
}

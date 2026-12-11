// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl LrptReceiver {
    pub(super) fn got_frame(&mut self) {
        let mut v = vec![0u8; VCDU_BYTES];
        let Some(e) = ccsds::decode_frame(&self.frame, 4, false, &mut v) else {
            self.frames_bad += 1;
            self.bad_run += 1;
            if self.bad_run >= 3 {
                self.search_lock = false;
                self.frame_lock = false;
                self.pairs.clear();
                self.pairs_since = 0;
            }
            return;
        };
        self.bad_run = 0;
        self.line_hold = false;
        if !self.narrowed && self.n_sym > (self.rs * 0.5) as i64 {
            self.narrowed = true;
            self.loop_gains(NARROW_BN);
            self.kp *= NARROW_KP;
            self.ki *= NARROW_KP * NARROW_KP;
        }
        self.frames_ok += 1;
        self.rs_corrected += e as u64;
        self.last_good = self.now();
        let Some(vc) = parse_vcdu(&v) else { return };
        self.scid = Some(vc.scid);
        let mut pk = Vec::new();
        self.demux[vc.vcid].push(vc.counter, 1 << 24, vc.fhp, vc.data, &mut pk);
        for p in pk {
            self.packets += 1;
            if (FIRST_APID..FIRST_APID + NUM_CHANNELS as u16).contains(&p.apid) {
                let Some(s) = decode_image_packet(&p.data) else {
                    continue;
                };
                self.last_q = s.q;
                let c = (p.apid - FIRST_APID) as usize;
                let k = s.mcu / MCU_PER_PACKET;
                let row = self.rows.place(c, p.seq as i32, k as i32, s.ms);
                if row >= MAX_ROWS {
                    continue;
                }
                self.ch_packets[c] += 1;
                for y in 0..8 {
                    if let Some(ln) = self.pic.line_mut(row * 8 + y) {
                        let at = c * IMAGE_WIDTH + k * 112;
                        ln[at..at + 112].copy_from_slice(&s.px[y]);
                    }
                }
            }
        }
    }

    pub(super) fn supervise(&mut self) {
        let now = self.now();
        if self.search_lock && now - self.last_good.max(self.last_asm) > 3.0 {
            self.search_lock = false;
            self.frame_lock = false;
            self.pairs.clear();
        }
        let since = now - self.last_good.max(self.mod_start);
        if self.coarse_done
            && !self.search_lock
            && since > if self.inter { 40.0 } else { 8.0 }
            && now - self.lock_lost > 2.0
        {
            self.lock_lost = now;
            if self.mod_setting == 0 {
                let m = match self.md {
                    1 => 2,
                    2 => 3,
                    _ => 1,
                };
                self.set_mod(m);
            }
            self.coarse_hz = 0.0;
            self.init_demod();
            self.mod_start = now;
        }
    }

    pub(super) fn has(&self, c: usize) -> bool {
        self.ch_packets[c] > 0
    }

    /// The channels behind red, green and blue of a view (meteor_comp.cpp).
    pub fn view_channels(&self, view: &str) -> [usize; 3] {
        match view {
            "124" => [0, 1, 3],
            "vegetation" => [1, 0, 0],
            "avhrr221" => [1, 1, 0],
            "123" => [0, 1, 2],
            "125" => [0, 1, 4],
            v if v.len() == 1 => {
                let c = v.parse::<usize>().unwrap_or(1).clamp(1, 6) - 1;
                [c, c, c]
            }
            _ => {
                if self.has(0) && self.has(1) && self.has(2) {
                    [0, 1, 2]
                } else if self.has(0) && self.has(1) && self.has(4) {
                    [0, 1, 4]
                } else if self.has(0) && self.has(1) && self.has(3) {
                    [0, 1, 3]
                } else {
                    (0..6)
                        .find(|&c| self.has(c))
                        .map(|c| [c, c, c])
                        .unwrap_or([0, 1, 2])
                }
            }
        }
    }

    pub fn image(&self) -> ImageOut {
        let ch = self.view_channels(&self.view);
        let mut im = if ch[0] == ch[1] && ch[1] == ch[2] {
            self.pic
                .channel_image(ch[0], &format!("channel {}", ch[0] + 1))
        } else {
            self.pic.composite(
                ch,
                [false; 3],
                &format!("colour {}{}{}", ch[0] + 1, ch[1] + 1, ch[2] + 1),
                "colour",
            )
        };
        im.key = "lrpt".into();
        im.partial = self.now() - self.last_good < 3.0;
        im
    }

    pub(super) fn report(&mut self, out: &mut RxOutput) {
        self.supervise();
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64).max(1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        if self.pic.dirty {
            self.pic.dirty = false;
            if self.pic.height() > 0 {
                out.images.push(self.image());
            }
        }
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        self.pic.dirty = false;
        if self.pic.height() > 0 {
            out.images.push(self.image());
        }
    }

    pub(super) fn snr_db(&self) -> f32 {
        let a4 = (1.5 * self.m2 * self.m2 - 0.5 * self.m4).max(0.0);
        let a2 = a4.sqrt();
        let s2 = (self.m2 - a2).max(1e-6);
        if a2 > 0.0 {
            (10.0 * (a2 / s2).log10()).min(40.0) as f32
        } else {
            -10.0
        }
    }
}

pub(super) fn mod_name(m: u8) -> &'static str {
    match m {
        1 => "OQPSK 72k",
        2 => "QPSK 72k",
        3 => "OQPSK 80k",
        _ => "automatic",
    }
}

impl Receiver for LrptReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let rate = self.rate;
        for &x in iq {
            let x = finite(x);
            self.power += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            self.n_power += 1;
            let v = Complex64::new(x.re as f64, x.im as f64) * self.rot;
            self.rot *= self.step;
            if self.n_in & 1023 == 0 {
                let n = self.rot.norm();
                self.rot = if n > 0.0 && n.is_finite() {
                    self.rot / n
                } else {
                    Complex64::new(1.0, 0.0)
                };
            }
            self.n_in += 1;
            if let Some(y) = self.lpf.push(Complex32::new(v.re as f32, v.im as f32)) {
                self.decimated(y);
            }
            if self.n_in >= self.next_report {
                self.next_report = self.n_in + (PUB_SEC * rate) as i64;
                self.report(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let good = self.now() - self.last_good < 2.0;
        let state = if good {
            format!(
                "{}, {} lines, {} frames",
                mod_name(self.md),
                self.pic.height(),
                self.frames_ok
            )
        } else if self.frame_lock {
            format!("{}, frame sync, RS failing", mod_name(self.md))
        } else if self.coarse_done && self.lock_avg > 0.5 {
            format!("{}, symbols, no frame sync", mod_name(self.md))
        } else {
            format!("searching ({})", mod_name(self.md))
        };
        RxStatus {
            locked: good,
            level_db: self.level_db,
            snr_db: Some(self.snr_db()),
            text: format!(
                "{state}; carrier {:+.0} Hz, RS corrected {}, quality {}",
                self.coarse_hz + self.omega * self.rs / (2.0 * PI),
                self.rs_corrected,
                self.last_q
            ),
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        let (m, v) = (self.mod_setting, self.view.clone());
        let pic = std::mem::replace(
            &mut self.pic,
            Picture::new("lrpt", "MSU-MR", IMAGE_WIDTH, NUM_CHANNELS, MAX_ROWS * 8),
        );
        let chp = self.ch_packets;
        let rows = self.rows.clone();
        *self = LrptReceiver::new(self.rate);
        self.set_modulation(m);
        self.view = v;
        // the picture stays through a reset (as in the C++): only "clear" empties it
        self.pic = pic;
        self.ch_packets = chp;
        self.rows = rows;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "modulation",
                "Modulation",
                MOD_CHOICES[self.mod_setting as usize],
                &MOD_CHOICES,
            ),
            Param::choice("view", "View", &self.view, &VIEWS),
            Param::bool("clear", "New picture", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "modulation" => {
                let m = MOD_CHOICES
                    .iter()
                    .position(|&c| c == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))?;
                self.set_modulation(m as u8);
                Ok(())
            }
            "view" => {
                if !VIEWS.contains(&value) {
                    return Err(Error::Format(format!(
                        "\"{value}\": not one of the choices"
                    )));
                }
                self.view = value.into();
                self.pic.dirty = true;
                Ok(())
            }
            "clear" => {
                if parse_bool(value)? {
                    self.pic.clear();
                    self.ch_packets = [0; NUM_CHANNELS];
                    self.rows = StripRows::default();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

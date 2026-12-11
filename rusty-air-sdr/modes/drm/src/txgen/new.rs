// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Transmitter {
    /// `None` for a configuration with no room for the audio.
    pub fn new(cfg: TxConfig) -> Option<Transmitter> {
        let mut cfg = cfg;
        let mode = cfg.mode;
        let e = mode == MODE_E;
        if e {
            cfg.occupancy = 0;
            cfg.slideshow = false;
        }
        let l = layout(mode, cfg.occupancy)?;
        let mp = mode_params(mode);
        let (n, g) = (mp.tu12 * SPT, mp.tg12 * SPT);
        let qb = match cfg.msc_qam {
            64 if !e => 6,
            16 => 4,
            4 if e => 2,
            _ => return None,
        };
        let levels = (qb / 2) as usize;
        if cfg.prot_b < 0 || msc_prot_levels(mode, qb) <= cfg.prot_b {
            return None;
        }
        let xhe = cfg.audio_coding == 3;
        let n_audio = if xhe {
            0
        } else {
            rusty_air_sdr_drm::aac::num_frames(e, cfg.audio_rate_hz) as usize
        };
        if !xhe && n_audio == 0 {
            return None;
        }
        let hdr = if xhe {
            0
        } else {
            rusty_air_sdr_drm::aac::header_bytes(n_audio as i32) as usize
        };
        let text_bytes = if cfg.text.is_some() { 4 } else { 0 };
        let mut p = MlcParams {
            levels,
            ..Default::default()
        };
        for lv in 0..levels {
            let b = msc_rate(mode, qb, cfg.prot_b, lv);
            p.rx_b[lv] = b.rx;
            p.ry_b[lv] = b.ry;
            p.rx_a[lv] = b.rx;
            p.ry_a[lv] = b.ry;
        }
        p.n2 = l.n_mux;
        let msc = MlcCode::new(p)?;
        let capacity = msc.info_bits() / 8;
        let mut len_b = capacity;
        let data_len = if cfg.slideshow && !e {
            cfg.data_packets * (cfg.data_packet_len + 3)
        } else {
            0
        };
        len_b = len_b.checked_sub(data_len)?;
        if len_b > 4095 || len_b < 40 + text_bytes {
            return None;
        }
        let half_bytes = len_b - text_bytes;
        let payload = (if e { 2 * half_bytes } else { half_bytes }).checked_sub(hdr + n_audio)?;
        if payload < n_audio.max(1) * 8 || (xhe && payload >= 0xFFE) {
            return None;
        }
        let mut s = MlcParams {
            n2: l.n_sdc,
            ..Default::default()
        };
        if e {
            s.ry_b[0] = if cfg.sdc_mode == 0 { 2 } else { 4 };
        } else if cfg.sdc_mode == 0 {
            s.levels = 2;
            s.rx_b = [1, 2, 1];
            s.ry_b = [3, 3, 2];
        }
        let sdc = MlcCode::new(s)?;
        let f = MlcParams {
            levels: 1,
            n2: l.n_fac,
            fac: true,
            rx_b: [if e { 1 } else { 3 }; 3],
            ry_b: [if e { 4 } else { 5 }; 3],
            ..Default::default()
        };
        let fac = MlcCode::new(f)?;
        let mut text = TextEncoder::default();
        if let Some(t) = &cfg.text {
            text.set(t);
        }
        let mut pw = 0.0f64;
        for ps in &l.pilots {
            pw += ps.iter().map(|p| p.r.norm_sqr() as f64).sum::<f64>();
        }
        pw += (l.n_fac * l.frames + l.n_sdc + l.n_sfa) as f64;
        pw /= l.symbols() as f64;
        // the IFFT at 192 kHz: unit cell power gives a sample power of cells / n^2 per bin
        let scale = (n as f64 / pw.sqrt()) as f32;
        let fft = FftPlanner::new().plan_fft_inverse(n);
        let depth = if cfg.long_interleave { mp.depth } else { 1 };
        let carousel = (data_len > 0).then(|| SlideCarousel::new(cfg.seed));
        let mut t = Transmitter {
            sdc_field_bytes: sdc_data_bytes(mode, cfg.occupancy, cfg.sdc_mode),
            xhe_rng: Rng::new(cfg.seed as u64 + 99),
            cfg,
            l,
            n,
            g,
            msc,
            sdc,
            fac,
            levels,
            len_a: 0,
            len_b,
            text_bytes,
            n_audio,
            payload,
            half_bytes,
            second_half: Vec::new(),
            mux_made: 0,
            depth,
            hist: Vec::new(),
            text,
            audio_index: 0,
            entity_rotation: 0,
            fft,
            scale,
            data_len,
            data_q: Vec::new(),
            data_pos: 0,
            data_ci: 0,
            carousel,
            xhe: xhe.then(XhePacker::default),
            elapsed: 0.0,
        };
        for _ in 0..depth.saturating_sub(1) {
            let z = t.mux_cells();
            t.hist.insert(0, z);
        }
        Some(t)
    }

    pub fn config(&self) -> &TxConfig {
        &self.cfg
    }
    /// Bytes of the audio stream's logical frame (text message included).
    pub fn stream_bytes(&self) -> usize {
        self.len_a + self.len_b
    }
    pub fn audio_payload(&self) -> usize {
        self.payload
    }
    pub fn audio_frames(&self) -> usize {
        self.n_audio
    }
    /// Carrier offset of the centre of the occupied carriers from the reference frequency, Hz.
    pub fn centre_offset_hz(&self) -> f64 {
        0.5 * (self.l.kmin + self.l.kmax) as f64 * mode_params(self.cfg.mode).spacing_hz()
    }
    pub fn bandwidth_hz(&self) -> f64 {
        occupancy_khz(self.cfg.mode, self.cfg.occupancy) * 1000.0
    }

    pub(super) fn data_packet(&mut self) -> Vec<u8> {
        let pl = self.cfg.data_packet_len;
        if self.data_pos >= self.data_q.len() {
            self.data_q = self
                .carousel
                .as_mut()
                .map(|c| c.next_unit())
                .unwrap_or_default();
            self.data_pos = 0;
        }
        let empty = self.data_q.is_empty();
        let remaining = self.data_q.len() - self.data_pos;
        let first = empty || self.data_pos == 0;
        let ppi = empty || remaining < pl;
        let take = if empty {
            0
        } else {
            remaining.min(pl - ppi as usize)
        };
        let last = empty || take == remaining;
        let mut pk = vec![0u8; pl + 3];
        pk[0] = (if first { 0x80 } else { 0 })
            | (if last { 0x40 } else { 0 })
            | (1 << 4)
            | (if ppi { 0x08 } else { 0 })
            | (self.data_ci & 7);
        let mut at = 1;
        if ppi {
            pk[1] = take as u8;
            at = 2;
        }
        pk[at..at + take].copy_from_slice(&self.data_q[self.data_pos..self.data_pos + take]);
        self.data_pos += take;
        let c = crc16_bytes(&pk[..pl + 1]);
        pk[pl + 1..].copy_from_slice(&c.to_be_bytes());
        self.data_ci = (self.data_ci + 1) & 7;
        pk
    }

    pub(super) fn audio_super_frame(&mut self, total: usize) -> Vec<u8> {
        if let Some(px) = &mut self.xhe {
            while px.queued() < total {
                let n = 40 + (self.xhe_rng.next_u64() % 200) as usize;
                let mut au: Vec<u8> = (0..n).map(|_| self.xhe_rng.next_u64() as u8).collect();
                au[0] = if self.audio_index.is_multiple_of(8) {
                    au[0] | 0x80
                } else {
                    au[0] & 0x7F
                };
                self.audio_index += 1;
                px.push(&au);
            }
            return px.pack(total).unwrap_or_else(|| vec![0; total]);
        }
        let (frames, crc) =
            pattern_frames(self.cfg.seed, self.audio_index, self.n_audio, self.payload);
        self.audio_index += 1;
        aac_super_frame_build(&frames, &crc, 0, total).unwrap_or_else(|| vec![0; total])
    }

    /// The cells (before the time interleaver) of the next multiplex frame.
    pub(super) fn mux_cells(&mut self) -> Vec<Complex32> {
        let e = self.cfg.mode == MODE_E;
        let frames = self.l.frames as i64;
        let pos = (self.mux_made as i64 - (self.depth as i64 - 1)).rem_euclid(frames);
        self.mux_made += 1;
        let mut lf = if !e || pos % 2 == 0 || self.second_half.is_empty() {
            let total = if e {
                2 * self.half_bytes
            } else {
                self.half_bytes
            };
            let mut sf = self.audio_super_frame(total);
            if e {
                self.second_half = sf.split_off(self.half_bytes);
                if pos % 2 == 1 {
                    sf = std::mem::take(&mut self.second_half);
                }
            }
            sf
        } else {
            std::mem::take(&mut self.second_half)
        };
        if self.text_bytes > 0 {
            lf.extend_from_slice(&self.text.next_unit());
        }
        if self.data_len > 0 {
            for _ in 0..self.cfg.data_packets {
                let p = self.data_packet();
                lf.extend_from_slice(&p);
            }
        }
        let nb = self.msc.info_bits();
        let mut u = vec![0u8; nb];
        for (i, &b) in lf.iter().enumerate() {
            for j in 0..8 {
                if i * 8 + j < nb {
                    u[i * 8 + j] = (b >> (7 - j)) & 1;
                }
            }
        }
        scramble(&mut u);
        let mut z = Vec::new();
        self.msc.encode(&u, &mut z);
        z
    }

    pub(super) fn mux_frame(&mut self) -> Vec<Complex32> {
        let z = self.mux_cells();
        let m = z.len();
        let pi = interleave_perm(m, 5);
        let mut out = vec![Complex32::default(); m];
        for i in 0..m {
            let g = if self.depth > 1 { i % self.depth } else { 0 };
            out[i] = if g == 0 {
                z[pi[i]]
            } else {
                self.hist[g - 1][pi[i]]
            };
        }
        if self.depth > 1 {
            self.hist.insert(0, z);
            self.hist.truncate(self.depth - 1);
        }
        out
    }

    pub(super) fn sdc_field(&mut self) -> Vec<u8> {
        let mut mx = SdcMux {
            present: 1,
            n_streams: 1 + (self.data_len > 0) as i32,
            prot_a: 0,
            prot_b: self.cfg.prot_b,
            ..Default::default()
        };
        mx.stream[0].len_a = self.len_a as i32;
        mx.stream[0].len_b = self.len_b as i32;
        mx.stream[1].len_b = self.data_len as i32;
        let xhe = self.cfg.audio_coding == 3;
        let mut a = SdcAudio {
            short_id: 0,
            stream_id: 0,
            coding: self.cfg.audio_coding,
            text: self.text_bytes.min(1) as u8,
            ..Default::default()
        };
        a.rate_code = if xhe {
            [16000, 19200, 24000, 32000, 38400, 48000]
                .iter()
                .position(|&r| r == self.cfg.audio_rate_hz)
                .map(|p| p as i32 + 2)
                .unwrap_or(4)
        } else {
            match self.cfg.audio_rate_hz {
                12000 => 1,
                48000 => 5,
                _ => 3,
            }
        };
        if xhe {
            a.n_config = 1;
        }
        let mut field = Vec::new();
        sdc_put_entity(&mut field, 0, 0, &sdc_entity_mux(&mx));
        sdc_put_entity(&mut field, 9, 0, &sdc_entity_audio(&a));
        if self.data_len > 0 {
            sdc_put_entity(
                &mut field,
                5,
                0,
                &sdc_entity_app_packet(1, 1, true, 1, self.cfg.data_packet_len as u8, 0, &[0, 2]),
            );
        }
        let mut opt: Vec<Vec<u8>> = Vec::new();
        let mut ent = |typ: u8, body: Vec<u8>| {
            let mut e = Vec::new();
            sdc_put_entity(&mut e, typ, 0, &body);
            opt.push(e);
        };
        ent(
            1,
            sdc_entity_label(0, &self.cfg.label.chars().take(16).collect::<String>()),
        );
        if self.data_len > 0 {
            ent(
                1,
                sdc_entity_label(1, &self.cfg.data_label.chars().take(16).collect::<String>()),
            );
        }
        ent(
            12,
            sdc_entity_lang(0, &self.cfg.language3, &self.cfg.country2),
        );
        let minutes = (self.cfg.hour * 60 + self.cfg.minute) as i64 + (self.elapsed / 60.0) as i64;
        let mjd0 = rusty_air_sdr_drm::data::date_to_mjd(self.cfg.year, self.cfg.month, self.cfg.day) as i64;
        let t = SdcTime {
            present: 1,
            mjd: (mjd0 + minutes / 1440) as i32,
            hour: ((minutes % 1440) / 60) as i32,
            minute: (minutes % 60) as i32,
            ..Default::default()
        };
        ent(8, sdc_entity_time(&t));
        for i in 0..opt.len() {
            let e = &opt[(self.entity_rotation + i) % opt.len()];
            if field.len() + e.len() <= self.sdc_field_bytes {
                field.extend_from_slice(e);
            }
        }
        self.entity_rotation += 1;
        field
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MacRx {
    pub(super) fn decode_line(&mut self) {
        let v = self.variant;
        let (mut cl, mut cq) = (0f32, 0f32);
        for s in 213..=223 {
            let x = self.at(self.o + s as f64 * self.step);
            cl += x;
            cq += x * x;
        }
        cl /= 11.0;
        cq = cq / 11.0 - cl * cl;
        cl -= 0.5;
        let is625 = self.line_no == Some(625);
        let nbn = v.burst_bits();
        let nb = nbn;
        let maxb = v.line625_bits() + 4;
        let mut a = vec![0i8; maxb];
        let mut bits = vec![0u8; maxb];
        let mut y = vec![0f32; maxb];
        let decide =
            |this: &Self, i0: usize, i1: usize, a: &mut [i8], bits: &mut [u8], y: &mut [f32]| {
                for i in i0..=i1 {
                    let x = (this.val(v.bit_sample(i) as f64) - 0.5) / DATA_AMP;
                    y[i] = x;
                    a[i] = if x.abs() > 0.5 {
                        if x > 0.0 { 1 } else { -1 }
                    } else {
                        0
                    };
                    bits[i] = (a[i] != 0) as u8;
                }
            };
        decide(self, 1, nbn, &mut a, &mut bits, &mut y);
        let (mut e1, mut e2) = (0, 0);
        for b in 0..6 {
            e1 += (bits[b + 1] != lsw_bit(true, b)) as u32;
            e2 += (bits[b + 1] != lsw_bit(false, b)) as u32;
        }
        let lsw_ok = e1.min(e2) <= 1;
        self.lsw_win += 1;
        self.lsw_ok_win += lsw_ok as u32;
        self.lsw_bad_run = if lsw_ok { 0 } else { self.lsw_bad_run + 1 };
        let fe: usize = (0..96).filter(|&i| bits[i + 7] != fsd_bit(i)).count();
        let fsw = fe <= 12 || fe >= 84;
        if fsw {
            self.info.fsw_found += 1;
            if self.line_no != Some(625) {
                self.fsw_mismatch += 1;
                if self.line_no.is_none() || self.fsw_mismatch >= 2 {
                    self.line_no = Some(625);
                    self.fsw_mismatch = 0;
                    self.have_line.iter_mut().for_each(|h| *h = false);
                }
            } else {
                self.fsw_mismatch = 0;
            }
            self.last_fsw_line = self.line_counter;
        }
        if !is625 && !fsw && cq < 0.004 * self.gain * self.gain {
            self.clamp_off = cl;
        }
        if self.line_no != Some(625) {
            let (mut e, mut ne) = (0f64, 0);
            let sp = v.bit_spacing() as f64;
            for i in 1..nb {
                if a[i] == a[i + 1] {
                    continue;
                }
                let am = if i > 1 { a[i - 1] as f32 } else { 0.0 };
                let ap = if i + 2 <= nb { a[i + 2] as f32 } else { 0.0 };
                let rf = 9.0 / 16.0 * (a[i] + a[i + 1]) as f32 - 1.0 / 16.0 * (am + ap);
                let m = (self.val(v.bit_sample(i) as f64 + 0.5 * sp) - 0.5) / DATA_AMP;
                e += ((m - rf) * if a[i + 1] > a[i] { 1.0 } else { -1.0 }) as f64;
                ne += 1;
            }
            if ne > 8 && lsw_ok {
                let tau = e / ne as f64 / TIMING_SLOPE * sp;
                self.o += -0.25 * tau * self.step;
                self.step *= 1.0 - 0.004 * tau / LINE_SAMPLES as f64;
                self.step = self
                    .step
                    .clamp(self.step_nom * 0.999, self.step_nom * 1.001);
            }
            let (mut amp_acc, mut an) = (0f32, 0);
            for i in 7..=nb {
                let x = y[i];
                if a[i] != 0 {
                    self.eye_err += ((x.abs() - 1.0) * (x.abs() - 1.0)) as f64;
                    amp_acc += x.abs();
                    an += 1;
                } else {
                    self.eye_err += (x * x) as f64;
                }
                self.eye_n += 1;
            }
            if an > 10 && lsw_ok {
                let g = amp_acc / an as f32;
                self.gain *= 1.0 + 0.02 * (g - 1.0);
            }
        }
        if let Some(ln) = self.line_no {
            if (1..=DATA_LINES).contains(&ln) {
                let pr = prbs_frame(v);
                let per = v.line625_bits();
                if ln == 1 {
                    self.pk_fill = [0; 2];
                    self.pk_count = [0; 2];
                }
                for s in 0..v.subframes() {
                    for i in 0..SUBFRAME_BITS {
                        let bit = 7 + s * SUBFRAME_BITS + i;
                        if self.pk_count[s] >= PACKETS_PER_FRAME {
                            break;
                        }
                        let f = self.pk_fill[s];
                        self.pk[s][f] = bits[bit] ^ pr[(ln - 1) * per + (bit - 7)];
                        self.pk_fill[s] += 1;
                        if self.pk_fill[s] == PACKET_BITS {
                            let p = std::mem::take(&mut self.pk[s]);
                            self.packet(&p);
                            self.pk[s] = p;
                            self.pk_fill[s] = 0;
                            self.pk_count[s] += 1;
                        }
                    }
                }
            }
            if (FIELD1_FIRST..=622).contains(&ln) {
                for j in 0..LUMA_N {
                    self.luma[ln * LUMA_N + j] = self.val((LUMA_FIRST + j) as f64);
                }
                for c in 0..CHROMA_N {
                    self.chroma[ln * CHROMA_N + c] = self.val((CHROMA_FIRST + c) as f64);
                }
                self.have_line[ln] = true;
            }
            if ln == 624 {
                self.line624();
            }
            if ln == 625 {
                decide(self, nbn + 1, v.line625_bits(), &mut a, &mut bits, &mut y);
                let (sdf, _good) = line625_decode(&bits[103..103 + 546]);
                if let Some(s) = sdf {
                    if self
                        .info
                        .sdf
                        .is_none_or(|o| o.mvscg != s.mvscg || o.chid != s.chid)
                    {
                        self.decodes += 1;
                        self.pending.push(
                            Decode::new(
                                self.id,
                                format!(
                                    "Line 625: channel id {:04X}, {}, {}",
                                    s.chid,
                                    if s.wide() { "16:9" } else { "4:3" },
                                    s.vsam_text()
                                ),
                            )
                            .field("chid", format!("{:04X}", s.chid))
                            .field("aspect", if s.wide() { "16:9" } else { "4:3" })
                            .field("scrambling", s.vsam_text()),
                        );
                    }
                    self.info.sdf = Some(s);
                }
                self.end_frame();
            }
        }
        self.line_counter += 1;
        if let Some(ln) = self.line_no {
            self.line_no = Some(if ln == 625 { 1 } else { ln + 1 });
        }
        if self.line_counter - self.last_fsw_line > 4 * LINES as i64 {
            self.line_no = None;
        }
        self.o += LINE_SAMPLES as f64 * self.step;
        if self.lsw_bad_run > 60 {
            self.mode = Mode::Search;
            self.scan_from = self.o as i64;
            self.line_no = None;
        }
    }

    pub(super) fn line624(&mut self) {
        let mean = |this: &Self, s0: usize, s1: usize| -> f32 {
            let (mut s, mut n) = (0f32, 0);
            for x in (s0..=s1).step_by(2) {
                s += this.val(x as f64);
                n += 1;
            }
            s / n.max(1) as f32
        };
        let w = mean(self, REF_WHITE.0, REF_WHITE.1);
        let b = mean(self, REF_BLACK.0, REF_BLACK.1);
        if w - b < -0.3 && !self.invert {
            self.invert = true;
            self.info.inverted = true;
            return;
        }
        if w - b < 0.3 {
            return;
        }
        if !self.calib {
            self.black = b;
            self.white = w;
            self.calib = true;
        } else {
            self.black += 0.2 * (b - self.black);
            self.white += 0.2 * (w - self.white);
        }
    }

    pub(super) fn end_frame(&mut self) {
        self.info.frames += 1;
        let have = (FIELD1_FIRST..=622).filter(|&l| self.have_line[l]).count();
        if have < 400 {
            return;
        }
        self.frame_n += 1;
        if !self.frame_n.is_multiple_of(3) {
            return;
        }
        let wide = self
            .info
            .sdf
            .map(|s| s.wide())
            .or(self.vconf_wide)
            .unwrap_or(false);
        let (w, h) = (768usize, 576usize);
        let mut rgba = vec![255u8; w * h * 4];
        let bl = if self.calib { self.black } else { 0.0 };
        let sc = if self.calib {
            1.0 / (self.white - self.black).max(0.3)
        } else {
            1.0
        };
        let neutral = vec![0.5f32; CHROMA_N];
        let row = |l: usize| &self.chroma[l * CHROMA_N..(l + 1) * CHROMA_N];
        let (su, sv) = (sc / U_SCALE, sc / V_SCALE);
        for r_out in 0..h {
            let fl = r_out & 1;
            let r = r_out >> 1;
            let first = if fl == 1 { FIELD2_FIRST } else { FIELD1_FIRST };
            let l = first + r;
            let ok_y = l <= 622 && self.have_line[l] && r > 0;
            let ok_a = r > 0 && l > first && self.have_line[l - 1];
            let ok_b0 = l >= first + 2 && self.have_line[l - 2];
            let ok_b1 = l <= 622 && self.have_line[l];
            let a_is_u = chroma_is_u(l - 1);
            let ca: &[f32] = if ok_a { row(l - 1) } else { &neutral };
            let cb0: &[f32] = if ok_b0 {
                row(l - 2)
            } else if ok_b1 {
                row(l)
            } else {
                &neutral
            };
            let cb1: &[f32] = if ok_b1 { row(l) } else { cb0 };
            let yr = &self.luma[l.min(LINES) * LUMA_N..(l.min(LINES) + 1) * LUMA_N];
            let px = &mut rgba[r_out * w * 4..(r_out + 1) * w * 4];
            for x in 0..w {
                let j = (x as f64 + 0.5) * LUMA_N as f64 / w as f64 - 0.5;
                let jj = j.clamp(0.0, LUMA_N as f64 - 1.001);
                let (j0, jf) = (jj as usize, (jj - jj.floor()) as f32);
                let c = ((j + 4.0) / 2.0).clamp(0.0, CHROMA_N as f64 - 1.001);
                let (c0, cf) = (c as usize, (c - c.floor()) as f32);
                let av = ca[c0] + (ca[c0 + 1] - ca[c0]) * cf - 0.5;
                let b0 = cb0[c0] + (cb0[c0 + 1] - cb0[c0]) * cf;
                let b1 = cb1[c0] + (cb1[c0 + 1] - cb1[c0]) * cf;
                let bv = 0.5 * (b0 + b1) - 0.5;
                let by = (if a_is_u { av } else { bv }) * su;
                let ry = (if a_is_u { bv } else { av }) * sv;
                let yy = if ok_y {
                    (yr[j0] + (yr[j0 + 1] - yr[j0]) * jf - bl) * sc
                } else {
                    0.0
                };
                let gy = -(0.299 * ry + 0.114 * by) / 0.587;
                let q = |v: f32| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
                px[4 * x] = q(yy + ry);
                px[4 * x + 1] = q(yy + gy);
                px[4 * x + 2] = q(yy + by);
            }
        }
        let title = format!(
            "{} {}",
            self.variant.name(),
            if self.info.channel_name.is_empty() {
                ""
            } else {
                &self.info.channel_name
            }
        );
        self.images.push(picture(
            "video",
            title.trim(),
            w,
            h,
            &rgba,
            960,
            if wide { 16.0 / 9.0 } else { 4.0 / 3.0 },
        ));
    }

    pub(super) fn packet(&mut self, bits: &[u8]) {
        let (p, e) = parse_packet(bits);
        self.info.packets += 1;
        if e > 0 {
            self.info.packets_corrected += 1;
        }
        if p.address == 1023 {
            return;
        }
        if p.address == 0 {
            if let Some((_tg, cmds)) = self.si.push(&p) {
                self.si_group(&cmds);
            }
            return;
        }
        if Some(p.address) == self.ecm_addr {
            self.info.ecm_packets += 1;
            return;
        }
        let pt = p.data[0];
        let bc = pt == PT_BC1 || pt == PT_BC2;
        if self.sound_addr.is_none() && bc {
            if self.sound_cand.len() < 64 || self.sound_cand.contains_key(&p.address) {
                let c = self.sound_cand.entry(p.address).or_insert(0);
                *c += 1;
                if *c >= 8 {
                    self.sound_addr = Some(p.address);
                }
            }
            return;
        }
        if Some(p.address) != self.sound_addr || !bc {
            return;
        }
        self.info.sound_packets += 1;
        if let Some(l) = self.last_sound_ci
            && p.ci != (l + 1) & 3
        {
            self.info.sound_errors += 1;
        }
        self.last_sound_ci = Some(p.ci);
        if self.info.sound_scrambled || (!self.sound_from_si && self.info.frames < 50) {
            return;
        }
        let mut x = [0i16; 64];
        self.info.sound_errors += sound_decode(&p.data[1..], false, &mut x) as u64;
        for v in x {
            let s = self.j17.run(v as f32 / 8192.0);
            if self.aud.len() < 48_000 {
                self.aud.push(s);
            }
        }
    }

    pub(super) fn si_group(&mut self, cmds: &[SiCommand]) {
        for c in cmds {
            if c.ci == CI_NETWORK {
                for p in &c.params {
                    if p.pi == PI_NWO && p.field.len() >= 3 {
                        self.info.sat_channel =
                            (p.field[0] >> 4) as i32 * 10 + (p.field[0] & 15) as i32;
                        self.info.country = si_text(&p.field, 3);
                    } else if p.pi == PI_NWNAME {
                        self.info.network_name = si_text(&p.field, 0);
                    } else if p.pi == PI_LISTX
                        && p.field.len() >= 4
                        && p.field[0] == 1
                        && !self.sound_from_si
                    {
                        let acc = (p.field[2] as u16) << 8 | p.field[3] as u16;
                        if acc & 0x3FF != 0 {
                            self.sound_addr = Some(acc & 0x3FF);
                        }
                    }
                }
            } else if c.ci == CI_TV {
                self.walk(&c.params, false);
            }
        }
        if self.info.channel_name.is_empty() && !self.info.network_name.is_empty() {
            self.info.channel_name = self.info.network_name.clone();
        }
    }

    pub(super) fn walk(&mut self, ps: &[SiParam], in_ca: bool) {
        let ca_here = in_ca || ps.iter().any(|p| p.pi == PI_ACCM);
        for p in ps {
            if p.pi == PI_PG {
                self.walk(&p.group, in_ca);
            } else if p.pi == PI_SREF && !p.field.is_empty() {
                let n = si_text(&p.field, 1);
                if !n.is_empty() && n != self.info.channel_name {
                    self.info.channel_name = n.clone();
                    self.decodes += 1;
                    let mut d = Decode::new(self.id, format!("Channel \"{n}\"")).field("name", &n);
                    if !self.info.network_name.is_empty() {
                        d = d.field("network", &self.info.network_name);
                    }
                    self.pending.push(d);
                }
            } else if p.pi == PI_VCONF && !p.field.is_empty() {
                self.vconf_wide = Some(((p.field[0] >> 3) & 7) == 6);
            } else if p.pi == PI_ACCM && p.field.len() >= 2 {
                let v = (p.field[0] as u16) << 8 | p.field[1] as u16;
                if (v >> 15) & 1 == 1 {
                    self.ecm_addr = Some(v & 0x3FF);
                }
                let ca = p.field.get(2).copied();
                if !self.accm {
                    self.decodes += 1;
                    self.pending.push(Decode::new(
                        self.id,
                        format!(
                            "Conditional access: {}",
                            ca.map_or("conditional access", ca_system_name)
                        ),
                    ));
                }
                self.accm = true;
                self.ca_byte = ca;
            } else if p.pi == PI_TVSOUND && p.field.len() >= 3 {
                let acc = (p.field[1] as u16) << 8 | p.field[2] as u16;
                if acc & 0x3FF != 0 {
                    self.sound_addr = Some(acc & 0x3FF);
                    self.sound_from_si = true;
                }
                self.info.sound_scrambled = ca_here;
            }
        }
    }
}

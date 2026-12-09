// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HamdrmDecoder {
    pub(super) fn decode_frame(&mut self) {
        let g = self.g;
        let w = g.width();
        // the reference symbol's channel, smoothed over three carriers
        let h0: Vec<Complex32> = (g.kmin..=g.kmax)
            .map(|k| self.frame[0][(k - g.kmin) as usize] * ref_cell(k).conj())
            .collect();
        let h: Vec<Complex32> = (0..w)
            .map(|i| {
                let mut s = h0[i] * 2.0;
                let mut n = 2.0;
                if i > 0 {
                    s += h0[i - 1];
                    n += 1.0;
                }
                if i + 1 < w {
                    s += h0[i + 1];
                    n += 1.0;
                }
                s / n
            })
            .collect();
        // the frame information (in the 2.3 kHz carriers)
        let l0 = self.layout_of(self.mode, 0, 0, 0);
        let mut fz = vec![Complex32::default(); FAC_CELLS];
        let mut fw = vec![0f32; FAC_CELLS];
        let mut hs = Vec::new();
        let mut last_s = usize::MAX;
        for (i, &(s, k)) in l0.fac.iter().enumerate() {
            if s != last_s {
                self.channel(&h, s, g.fmin, g.fmax, &mut hs);
                last_s = s;
            }
            (fz[i], fw[i]) = self.equalised(&hs, s, k);
        }
        normalise(&mut fw);
        let mut fb = [0u8; 32];
        fac_code().decode(&fz, &fw, &mut fb, 1);
        let f = match fac_parse(&fb) {
            Some(f) if f.mode == self.mode => f,
            _ => {
                self.tel.frames_bad += 1;
                return;
            }
        };
        // the data cells
        let lc = self.layout_of(f.mode, f.occ, f.qam, f.prot);
        let n = lc.msc.len();
        let mut z = vec![Complex32::default(); n];
        let mut wt = vec![0f32; n];
        last_s = usize::MAX;
        for (i, &(s, k)) in lc.msc.iter().enumerate() {
            if s != last_s {
                self.channel(&h, s, lc.g.kmin, lc.g.kmax, &mut hs);
                last_s = s;
            }
            let p = lc.perm[i];
            (z[p], wt[p]) = self.equalised(&hs, s, k);
        }
        normalise(&mut wt);
        // signal to noise from the distance to the nearest point
        let lv = f.qam + 1;
        let mut bits = [0u8; 6];
        let mut e = 0f64;
        for &c in &z {
            qam_demap_hard(lv, c, &mut bits);
            e += (c - qam_map(lv, &bits)).norm_sqr() as f64;
        }
        e /= n.max(1) as f64;
        let snr = (10.0 * (1.0 / e.max(1e-6)).log10()) as f32;
        self.tel.snr_db = if self.tel.frames_ok + self.tel.frames_bad == 0 {
            snr
        } else {
            0.7 * self.tel.snr_db + 0.3 * snr
        };
        let mut u = vec![0u8; lc.code.info_bits()];
        lc.code
            .decode(&z, &wt, &mut u, if f.qam > 0 { 2 } else { 1 });
        scramble(&mut u);
        let mut bytes = vec![0u8; lc.payload];
        for i in 0..lc.payload * 8 {
            bytes[i / 8] |= u[i] << (7 - i % 8);
        }
        self.tel.fac = Some(f);
        self.tel.offset_hz = self.cfo;
        match parse_group(&bytes) {
            Some(grp) => {
                self.tel.frames_ok += 1;
                self.handle(grp);
            }
            None => self.tel.frames_bad += 1,
        }
    }

    pub(super) fn handle(&mut self, grp: Group) {
        if grp.kind != GROUP_HEADER_SEG && grp.kind != GROUP_BODY {
            let _ = GROUP_IDLE;
            return;
        }
        if grp.kind == GROUP_BODY && grp.last >= MAX_SEGMENTS {
            return;
        }
        if !self.files.contains_key(&grp.tid) && self.files.len() >= MAX_FILES {
            // the oldest goes
            if let Some(old) = self
                .files
                .iter()
                .min_by_key(|(_, f)| f.order)
                .map(|(k, _)| *k)
            {
                self.files.remove(&old);
            }
        }
        self.order += 1;
        let (order, lock_no) = (self.order, self.lock_no);
        let f = self.files.entry(grp.tid).or_default();
        f.order = order;
        self.cur = Some(grp.tid);
        self.heard_this_lock = true;
        if f.heard_in != lock_no {
            f.heard_in = lock_no;
            f.transmissions += 1;
        }
        if f.done {
            return;
        }
        if grp.kind == GROUP_HEADER_SEG {
            if let Some(h) = parse_header(&grp.data) {
                if f.header.is_none() {
                    let what = if h.name.is_empty() {
                        "a file".to_string()
                    } else {
                        h.name.clone()
                    };
                    let from = if h.callsign.is_empty() {
                        String::new()
                    } else {
                        format!(" from {}", h.callsign)
                    };
                    self.log
                        .push(format!("receiving {what}{from}, {} bytes", h.body));
                }
                f.header = Some(h);
            }
        } else {
            if f.last.is_none() {
                f.last = Some(grp.last);
                f.segs = vec![None; grp.last + 1];
            }
            if f.last == Some(grp.last) && f.segs[grp.seg].is_none() {
                f.segs[grp.seg] = Some(grp.data);
                f.have_n += 1;
            }
        }
        if f.header.is_some() && f.last.is_some_and(|l| f.have_n == l + 1) {
            self.finish(grp.tid);
        }
    }

    pub(super) fn finish(&mut self, tid: u16) {
        let Some(f) = self.files.get_mut(&tid) else {
            return;
        };
        let mut data: Vec<u8> = f.segs.iter().flatten().flatten().copied().collect();
        if let Some(h) = &f.header
            && h.body > 0
            && h.body < data.len()
        {
            data.truncate(h.body);
        }
        f.done = true;
        f.segs = Vec::new();
        let h = f.header.clone().unwrap_or_default();
        let mime = if f.header.is_some() {
            h.mime
        } else if data.first() == Some(&0x89) {
            "image/png"
        } else {
            "image/jpeg"
        };
        let out = HamdrmFile {
            id: self.next_file_id,
            name: h.name,
            callsign: h.callsign,
            mime,
            data,
            transmissions: f.transmissions,
        };
        self.next_file_id += 1;
        self.tel.files_done += 1;
        self.log.push(format!(
            "received {}{}{}, {} bytes, after {} transmission{}",
            if out.name.is_empty() {
                "a file"
            } else {
                &out.name
            },
            if out.callsign.is_empty() {
                ""
            } else {
                " from "
            },
            out.callsign,
            out.data.len(),
            out.transmissions,
            if out.transmissions == 1 { "" } else { "s" }
        ));
        self.finished.push(out);
    }

    /// (segments received, segments in all, name) of the file being received.
    pub(super) fn progress(&self) -> Option<(usize, Option<usize>, String)> {
        let f = self.files.get(&self.cur?)?;
        if f.done {
            return None;
        }
        Some((
            f.have_n,
            f.last.map(|l| l + 1),
            f.header
                .as_ref()
                .map(|h| h.name.clone())
                .unwrap_or_default(),
        ))
    }
}

pub(super) fn normalise(w: &mut [f32]) {
    let m = w.iter().map(|&v| v as f64).sum::<f64>() / w.len().max(1) as f64;
    if m > 0.0 && m.is_finite() {
        w.iter_mut().for_each(|v| *v = (*v as f64 / m) as f32);
    }
}

/// The picture of a received JPEG file as RGBA (None: not a JPEG, or not one this decoder reads).
pub fn jpeg_rgba(data: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
        return None;
    }
    let mut d = jpeg_decoder::Decoder::new(data);
    d.set_max_decoding_buffer_size(16 << 20);
    let px = d.decode().ok()?;
    let info = d.info()?;
    let (w, h) = (info.width as usize, info.height as usize);
    let mut rgba = Vec::with_capacity(w * h * 4);
    match info.pixel_format {
        jpeg_decoder::PixelFormat::RGB24 => px
            .chunks_exact(3)
            .for_each(|p| rgba.extend_from_slice(&[p[0], p[1], p[2], 255])),
        jpeg_decoder::PixelFormat::L8 => px
            .iter()
            .for_each(|&v| rgba.extend_from_slice(&[v, v, v, 255])),
        jpeg_decoder::PixelFormat::L16 => px
            .chunks_exact(2)
            .for_each(|p| rgba.extend_from_slice(&[p[0], p[0], p[0], 255])),
        jpeg_decoder::PixelFormat::CMYK32 => px.chunks_exact(4).for_each(|p| {
            let k = 255 - p[3] as u32;
            let c = |v: u8| ((255 - v as u32) * k / 255) as u8;
            rgba.extend_from_slice(&[c(p[0]), c(p[1]), c(p[2]), 255]);
        }),
    }
    (rgba.len() == w * h * 4).then_some((w as u32, h as u32, rgba))
}

pub struct HamdrmReceiver {
    pub dec: HamdrmDecoder,
    pub(super) level: f32,
}

impl Default for HamdrmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl HamdrmReceiver {
    pub fn new() -> Self {
        HamdrmReceiver {
            dec: HamdrmDecoder::new(),
            level: -200.0,
        }
    }
}

impl Receiver for HamdrmReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            let p: f64 = iq
                .iter()
                .map(|v| v.norm_sqr() as f64)
                .filter(|v| v.is_finite())
                .sum::<f64>()
                / iq.len() as f64;
            self.level = (10.0 * p.max(1e-20).log10()) as f32;
        }
        self.dec.feed(iq);
        for m in std::mem::take(&mut self.dec.log) {
            out.text.push(TextOut {
                channel: "log".into(),
                text: format!("{m}\n"),
            });
        }
        for f in std::mem::take(&mut self.dec.finished) {
            let name = if f.name.is_empty() {
                format!("file {}", f.id)
            } else {
                f.name.clone()
            };
            let mut d = Decode::new(
                ID,
                format!(
                    "{name}{}{}, {} bytes, {}",
                    if f.callsign.is_empty() { "" } else { " from " },
                    f.callsign,
                    f.data.len(),
                    f.mime
                ),
            )
            .field("name", &f.name)
            .field("mime", f.mime)
            .field("bytes", f.data.len())
            .field("transmissions", f.transmissions);
            if !f.callsign.is_empty() {
                d = d.field("callsign", &f.callsign);
            }
            if f.mime == "image/jpeg"
                && let Some((w, h, rgba)) = jpeg_rgba(&f.data)
            {
                d = d.field("width", w).field("height", h);
                out.images.push(ImageOut {
                    key: format!("hamdrm-{}", f.id),
                    title: format!("HamDRM: {name}"),
                    width: w,
                    height: h,
                    rgba,
                    partial: false,
                });
            }
            out.decodes.push(d);
        }
    }
    fn status(&self) -> RxStatus {
        let t = &self.dec.tel;
        let mut text = match (self.dec.state, t.fac) {
            (0, _) => "searching".to_string(),
            (1, _) => format!("mode {}: finding the frame", mode_name(self.dec.mode)),
            (_, Some(f)) => format!(
                "mode {}, {} kHz, {}-QAM, {} protection, offset {:.0} Hz, frames {} ok / {} bad",
                mode_name(f.mode),
                if f.occ == 0 { "2.3" } else { "2.5" },
                qam_points(f.qam),
                if f.prot == 0 { "high" } else { "normal" },
                t.offset_hz,
                t.frames_ok,
                t.frames_bad
            ),
            (_, None) => format!("mode {}: locked", mode_name(self.dec.mode)),
        };
        if let Some((have, all, name)) = self.dec.progress() {
            text += &format!(
                "; {}: {have} of {} segments",
                if name.is_empty() { "file" } else { &name },
                all.map_or("?".into(), |a| a.to_string())
            );
        }
        RxStatus {
            locked: self.dec.state == 2,
            level_db: self.level,
            snr_db: (t.frames_ok > 0).then_some(t.snr_db),
            text,
            decodes: t.files_done,
        }
    }
    fn reset(&mut self) {
        self.dec.reset();
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-2 S-VISSR (port of the S-VISSR parts of core/src/fygeo: fygeo_proto.cpp, fygeo_rx.cpp and
// fygeo_gen.cpp; the layout follows SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

impl SvissrReceiver {
    pub fn new(rate: f64) -> Self {
        let rate = if rate.is_finite() && rate >= 1.4 * SYM_RATE {
            rate
        } else {
            RATE
        };
        SvissrReceiver {
            rate,
            dem: Demod::new(rate, SYM_RATE, Mod::Bpsk, 0.5),
            syms: Vec::new(),
            prev_re: None,
            hist: vec![0; PREAMBLE],
            hist_pos: 0,
            pn: 0,
            raw_sh: 0,
            pn_count: 0,
            collecting: false,
            collected: 0,
            frame: vec![0; FRAME_BYTES],
            bits_locked: 0,
            last_pre_ber: 1.0,
            line_buf: Line::default(),
            pics: None,
            pic_no: 0,
            last_line: None,
            first_line: 0,
            lines_in_pic: 0,
            ok: 0,
            bad: 0,
            syncs: 0,
            rejected: 0,
            usable: 0,
            ber_pre: -1.0,
            ber_data: -1.0,
            line: None,
            n_in: 0,
            next_pub: 0,
            last_ok_at: 0,
            pending: Vec::new(),
        }
    }

    pub(super) fn reset_bits(&mut self) {
        self.prev_re = None;
        self.hist.fill(0);
        self.hist_pos = 0;
        self.pn = 0;
        self.raw_sh = 0;
        self.pn_count = 0;
        self.collecting = false;
        self.collected = 0;
        self.bits_locked = 0;
    }

    pub(super) fn symbol(&mut self, re: f32) {
        if !self.dem.acquired {
            self.bits_locked = -3000;
        }
        self.bits_locked += 1;
        if let Some(p) = self.prev_re {
            self.bit(((re >= 0.0) != (p >= 0.0)) as u8);
        }
        self.prev_re = Some(re);
    }

    /// One decoded bit: the PN follower, the sync window, and the frame behind it.
    pub(super) fn bit(&mut self, bit: u8) {
        self.hist[self.hist_pos] = bit;
        self.hist_pos = (self.hist_pos + 1) % PREAMBLE;
        self.raw_sh = self.raw_sh << 1 | bit as u64;
        let pb = ((self.pn >> 14) ^ (self.pn >> 13)) as u8 & 1;
        self.pn = self.pn << 1 | pb as u64;
        if bit == pb {
            if self.pn_count < 25000 {
                self.pn_count += 5;
            }
        } else {
            self.pn_count -= 6;
            if self.pn_count <= 0 {
                self.pn_count = 5;
                self.pn = self.raw_sh;
            }
        }
        if self.collecting {
            let c = self.collected;
            self.frame[c >> 3] = self.frame[c >> 3] << 1 | bit;
            self.collected += 1;
            if self.collected == FRAME_BITS {
                self.collecting = false;
                self.collected = 0;
                let mut f = std::mem::take(&mut self.frame);
                self.got_frame(&mut f, false);
                self.frame = f;
            }
            return;
        }
        if self.pn != MARKER || self.pn_count <= 4000 {
            return;
        }
        // compare the bits behind the window with the known preamble (only those since the carrier
        // settled count)
        let nb = PREAMBLE.min(self.bits_locked.max(0) as usize);
        self.pn_count = 0;
        if nb < 1000 {
            return;
        }
        let pre = preamble_bits();
        let mism = (PREAMBLE - nb..PREAMBLE)
            .filter(|&i| self.hist[(self.hist_pos + i) % PREAMBLE] != pre[i])
            .count();
        let ber = mism as f64 / nb as f64;
        self.syncs += 1;
        if ber > 0.42 {
            self.rejected += 1;
            self.bad += 1;
            return;
        }
        self.ber_pre = if self.ber_pre < 0.0 {
            ber
        } else {
            0.7 * self.ber_pre + 0.3 * ber
        };
        self.last_pre_ber = ber;
        self.collecting = true;
        self.collected = 0;
        self.frame.fill(0);
    }

    pub(super) fn got_frame(&mut self, f: &mut [u8], descrambled: bool) {
        if !descrambled {
            descramble(f);
        }
        let c = line_counter(f);
        let (se, tot) = spare_errors(f);
        let dber = se as f64 / tot as f64;
        self.ber_data = if self.ber_data < 0.0 {
            dber
        } else {
            0.8 * self.ber_data + 0.2 * dber
        };
        if c >= MAX_LINES || (!descrambled && self.last_pre_ber > 0.42) {
            self.bad += 1;
            return;
        }
        self.ok += 1;
        self.last_ok_at = self.n_in;
        if descrambled || self.last_pre_ber < 0.02 {
            self.usable += 1;
        }
        self.line = Some(c);
        // above this the line counter is noise and the picture would get lines at random places
        if descrambled || self.last_pre_ber < 0.25 {
            self.write_line(f, c);
        }
    }

    pub(super) fn picture_decode(&self) -> Option<Decode> {
        let pics = self.pics.as_ref()?;
        if pics[0].rows == 0 {
            return None;
        }
        Some(
            Decode::new(
                ID,
                format!(
                    "FY-2 S-VISSR picture {}: {} lines ({} .. {})",
                    self.pic_no,
                    self.lines_in_pic,
                    self.first_line,
                    self.last_line.unwrap_or(0)
                ),
            )
            .field("picture", self.pic_no)
            .field("lines", self.lines_in_pic)
            .field("first_line", self.first_line)
            .field("last_line", self.last_line.unwrap_or(0))
            .field("preamble_ber", format!("{:.2e}", self.ber_pre.max(0.0)))
            .field("data_ber", format!("{:.2e}", self.ber_data.max(0.0))),
        )
    }

    pub(super) fn start_picture(&mut self, c: usize) {
        if let Some(d) = self.picture_decode() {
            self.pending.push(d);
        }
        self.pic_no += 1;
        self.first_line = c;
        self.lines_in_pic = 0;
        self.pics = Some(
            (0..5)
                .map(|k| {
                    if k == 4 {
                        Pic::new(VIS_WIDTH / 2, MAX_LINES * 2)
                    } else {
                        Pic::new(IR_WIDTH, MAX_LINES)
                    }
                })
                .collect(),
        );
    }

    pub(super) fn write_line(&mut self, f: &[u8], c: usize) {
        let newer = match self.last_line {
            None => true,
            Some(l) => c + 100 < l,
        };
        if self.pics.is_none() || newer {
            self.start_picture(c);
        }
        self.last_line = Some(c);
        self.lines_in_pic += 1;
        let mut l = std::mem::take(&mut self.line_buf);
        unpack(f, &mut l);
        let Some(pics) = self.pics.as_mut() else {
            return;
        };
        for k in 0..4 {
            pics[k].set_row(c, &l.ir[k]);
        }
        // half resolution: two lines of 2 x 2 pixel means a frame
        let mut row = vec![0u8; VIS_WIDTH / 2];
        for r in 0..2 {
            let (a, b) = (&l.vis[2 * r], &l.vis[2 * r + 1]);
            for (x, d) in row.iter_mut().enumerate() {
                *d = ((a[2 * x] as u32
                    + a[2 * x + 1] as u32
                    + b[2 * x] as u32
                    + b[2 * x + 1] as u32
                    + 2)
                    >> 2) as u8;
            }
            pics[4].set_row(2 * c + r, &row);
        }
        self.line_buf = l;
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput, all: bool) {
        out.decodes.append(&mut self.pending);
        let Some(pics) = self.pics.as_mut() else {
            return;
        };
        for (k, p) in pics.iter_mut().enumerate() {
            if !(p.dirty || all) {
                continue;
            }
            let Some(mr) = p.max_row else {
                continue;
            };
            p.dirty = false;
            let h = mr + 1;
            let step = p.w.max(h).div_ceil(MAX_SIDE).max(1);
            let (ow, oh) = (p.w.div_ceil(step), h.div_ceil(step));
            let mut rgba = Vec::with_capacity(ow * oh * 4);
            for y in 0..oh {
                for x in 0..ow {
                    let v = p.pix[y * step * p.w + x * step];
                    rgba.extend_from_slice(&[v, v, v, 255]);
                }
            }
            out.images.push(ImageOut {
                key: format!("fy2_svissr_{k}"),
                title: format!(
                    "FY-2 S-VISSR picture {}: {}{}",
                    self.pic_no,
                    CHANNELS[k],
                    if step > 1 {
                        format!(" (1:{step})")
                    } else {
                        String::new()
                    }
                ),
                width: ow as u32,
                height: oh as u32,
                rgba,
                partial: true,
            });
        }
    }

    /// The picture so far: channel `k` (0 .. 3 IR, 4 VIS half resolution), width, its pixels.
    pub fn picture(&self, k: usize) -> Option<(usize, &[u8])> {
        let p = self.pics.as_ref()?.get(k)?;
        Some((p.w, &p.pix))
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        if let Some(d) = self.picture_decode() {
            self.pending.push(d);
        }
        self.publish(out, true);
    }
}

impl Receiver for SvissrReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(8192) {
            syms.clear();
            let was = self.dem.acquired;
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            if was && !self.dem.acquired {
                self.reset_bits();
            }
            for &(i, _) in &syms {
                self.symbol(i);
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.rate as u64;
                // a carrier without frames for a long time: look again
                if self.dem.acquired && self.n_in - self.last_ok_at > (6.0 * self.rate) as u64 {
                    self.dem.reacquire();
                    self.reset_bits();
                    self.last_ok_at = self.n_in;
                }
                self.publish(out, false);
            }
        }
        self.syms = syms;
    }
    fn status(&self) -> RxStatus {
        let locked = self.ok > 0 && self.n_in - self.last_ok_at < (4.0 * self.rate) as u64;
        let state = if locked {
            "decoding"
        } else if self.collecting || self.syncs > self.rejected {
            "frames found"
        } else if self.dem.acquired {
            "carrier, looking for frames"
        } else {
            "searching for the 660 ksym/s carrier"
        };
        let mut text = format!(
            "FY-2 S-VISSR {state}: {} lines ({} usable), {} bad, {} syncs ({} rejected), carrier {:+.0} Hz",
            self.ok,
            self.usable,
            self.bad,
            self.syncs,
            self.rejected,
            self.dem.current_cfo()
        );
        if let Some(l) = self.line {
            text.push_str(&format!(
                ", line {l}, BER {:.1e} (preamble) {:.1e} (spare)",
                self.ber_pre.max(0.0),
                self.ber_data.max(0.0)
            ));
        }
        RxStatus {
            locked,
            level_db: 10.0
                * self
                    .dem
                    .agc
                    .max(1e-10)
                    .recip()
                    .powi(2)
                    .log10()
                    .clamp(-200.0, 100.0),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.ok,
        }
    }
    fn reset(&mut self) {
        let pics = self.pics.take();
        let (no, last, first, n) = (
            self.pic_no,
            self.last_line,
            self.first_line,
            self.lines_in_pic,
        );
        *self = SvissrReceiver::new(self.rate);
        self.pics = pics;
        self.pic_no = no;
        self.last_line = last;
        self.first_line = first;
        self.lines_in_pic = n;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear pictures", false)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "clear" => {
                if crate::parse_bool(value)? {
                    self.pics = None;
                    self.last_line = None;
                    self.lines_in_pic = 0;
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

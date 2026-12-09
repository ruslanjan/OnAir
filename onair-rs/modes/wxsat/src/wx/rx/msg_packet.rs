// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl WxReceiver {
    pub(super) fn msg_packet(&mut self, scid: u16, p: &Packet) {
        let Some(s) = seviri_decode(scid, p) else {
            return;
        };
        self.sat = seviri_sat_name(scid);
        if s.chunk == 0 {
            if let Some(last) = self.msg_last {
                if s.line + 1000 < last {
                    self.disc_done();
                }
            }
            self.msg_last = Some(s.line);
        }
        if s.chunk < 11 {
            for k in 0..3 {
                let row = s.line + k;
                if row & 1 != 0 || row >= SEVIRI_NRM_LINES {
                    continue;
                }
                let y = SEVIRI_NRM_OUT_H - 1 - row / 2;
                let c = if seviri_channel_swapped(s.chunk) {
                    2 - k
                } else {
                    k
                };
                let chunk = s.chunk;
                if let Some(ln) = self.pics[0].line_mut(y) {
                    let o = &mut ln[chunk * SEVIRI_NRM_OUT_W..(chunk + 1) * SEVIRI_NRM_OUT_W];
                    for x in 0..SEVIRI_NRM_OUT_W {
                        o[SEVIRI_NRM_OUT_W - 1 - x] =
                            (s.px[c * SEVIRI_NRM_WIDTH + x * 2] >> 2).min(255) as u8;
                    }
                }
            }
        } else {
            let n = if s.chunk < 15 { 2 } else { 1 };
            for k in 0..n {
                let row = s.line + k;
                if row % 3 != 0 || row >= SEVIRI_HRV_LINES {
                    continue;
                }
                let y = SEVIRI_HRV_OUT_H - 1 - row / 3;
                if let Some(ln) = self.pics[1].line_mut(y) {
                    for x in 0..SEVIRI_HRV_OUT_W {
                        ln[SEVIRI_HRV_OUT_W - 1 - x] =
                            (s.px[k * SEVIRI_HRV_WIDTH + x * 3] >> 2).min(255) as u8;
                    }
                }
            }
        }
    }

    pub(super) fn disc_done(&mut self) {
        self.discs += 1;
        for k in 0..self.pics.len() {
            let mut im = self.view_image(k);
            im.partial = false;
            im.key = format!("{}_disc", im.key);
            self.final_images.push(im);
            self.pics[k].clear();
        }
        self.pending.push(
            Decode::new(
                self.info.id,
                format!("{} SEVIRI disc {} finished", self.sat, self.discs),
            )
            .field("satellite", self.sat)
            .field("disc", self.discs),
        );
    }

    // ---- output
    pub(super) fn view_image(&self, k: usize) -> ImageOut {
        let pic = &self.pics[k];
        let v = &self.views[k.min(1)];
        if v == "colour" && pic.channels >= 3 {
            let c0 = 1.min(pic.channels - 1);
            let c2 = 3.min(pic.channels - 1);
            return pic.composite(
                [c0, 0, c2],
                [false, false, true],
                "colour (2, 1, 4)",
                "colour",
            );
        }
        let c = v
            .parse::<usize>()
            .unwrap_or(1)
            .clamp(1, pic.channels.max(1));
        pic.channel_image(c - 1, &format!("channel {c}"))
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput, force: bool) {
        out.images.append(&mut self.final_images);
        out.decodes.append(&mut self.pending);
        for k in 0..self.pics.len() {
            if self.pics[k].dirty || force {
                self.pics[k].dirty = false;
                if self.pics[k].height() > 0 {
                    let im = self.view_image(k);
                    out.images.push(im);
                }
            }
        }
    }

    /// Everything received so far into `out` (tests, end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out, false);
    }

    pub(super) fn supervise(&mut self) {
        let fl = self.def.iter().any(|d| d.locked()) || self.def_ccsds.locked();
        let since = self.n_in.saturating_sub(self.last_good);
        if !fl && self.n_in.saturating_sub(self.last_acq) > self.sec(2.5) && since > self.sec(2.5) {
            self.dem.reacquire();
            self.search_lock = false;
            self.pairs.clear();
            self.last_acq = self.n_in;
        }
    }
}

impl Receiver for WxReceiver {
    fn mode(&self) -> ModeId {
        self.info.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms: Vec<(f32, f32)> = Vec::new();
        // the demodulator hands symbols over in chunks so the frame layers can borrow self
        for chunk in iq.chunks(8192) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, q) in &syms {
                self.symbol(i, q);
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.sec(PUB_SEC).max(1);
                self.supervise();
                self.publish(out, false);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let fl = self.def.iter().any(|d| d.locked()) || self.def_ccsds.locked();
        let lines = self.pics.first().map(|p| p.height()).unwrap_or(0);
        let mut text = format!(
            "{}{}: {} frames ({} bad), {} lines, carrier {:+.0} Hz",
            if self.sat.is_empty() { "" } else { self.sat },
            if self.sat.is_empty() {
                self.info.product
            } else {
                ""
            },
            self.frames_ok,
            self.frames_bad,
            lines,
            self.dem.current_cfo()
        );
        if self.rs_corrected > 0 {
            text.push_str(&format!(", RS corrected {}", self.rs_corrected));
        }
        RxStatus {
            locked: fl,
            level_db: 20.0 * self.dem.agc.max(1e-6).log10(),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        let views = self.views.clone();
        *self = WxReceiver::with_rate(self.p, self.rate);
        self.views = views;
    }
    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        for (k, pic) in self.pics.iter().enumerate() {
            let mut opts: Vec<String> = Vec::new();
            if pic.channels >= 3 {
                opts.push("colour".into());
            }
            for c in 1..=pic.channels {
                opts.push(c.to_string());
            }
            let cur = if opts.contains(&self.views[k.min(1)]) {
                self.views[k.min(1)].clone()
            } else {
                opts[0].clone()
            };
            let refs: Vec<&str> = opts.iter().map(|s| s.as_str()).collect();
            v.push(Param::choice(
                if k == 0 { "view" } else { "view2" },
                &format!("{} view", pic.name),
                &cur,
                &refs,
            ));
        }
        v
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let k = match key {
            "view" => 0,
            "view2" if self.pics.len() > 1 => 1,
            "clear" => {
                if parse_bool(value)? {
                    for p in &mut self.pics {
                        p.clear();
                    }
                    self.line_count = 0;
                    self.last_ms = None;
                }
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        };
        let p = &self.params()[k];
        p.kind.check(value)?;
        self.views[k] = value.to_string();
        self.pics[k].dirty = true;
        Ok(())
    }
}

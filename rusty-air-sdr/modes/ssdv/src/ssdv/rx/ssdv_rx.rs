// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SsdvRx {
    pub fn new() -> SsdvRx {
        let mut chains = Vec::new();
        for inv in [false, true] {
            for b in SYNC_BAUDS {
                chains.push(Chain::new(b, false, inv));
            }
            for b in ASYNC_BAUDS {
                chains.push(Chain::new(b, true, inv));
            }
        }
        SsdvRx {
            fe: FmFront::new(12000.0, 20000.0, Some((3500.0, 7500.0)), 12000.0, 12000.0),
            chains,
            fixed_baud: 0,
            got: Vec::new(),
            packets: VecDeque::new(),
            images: VecDeque::new(),
            ok: 0,
            bad: 0,
            corrected: 0,
            done: 0,
            last_good_sec: -1e9,
            last_baud: 0,
            last_async: false,
            next_report: (0.25 * MID_RATE) as i64,
            save_dir: String::new(),
            pending: Vec::new(),
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.fe.n96 as f64 / MID_RATE
    }

    /// The pictures, newest first.
    pub fn pictures(&self) -> impl Iterator<Item = &Picture> {
        self.images.iter()
    }
    /// Good packets, packets that failed the check, packets the Reed-Solomon code repaired.
    pub fn counts(&self) -> (u64, u64, u64) {
        (self.ok, self.bad, self.corrected)
    }
    /// The speed of the last good packet (baud, RTTY framing).
    pub fn last_speed(&self) -> (u32, bool) {
        (self.last_baud, self.last_async)
    }

    pub(super) fn try_packet(chain: &Chain, cap: &Cap, got: &mut Vec<Got>, bad: &mut u64) {
        let mut p = cap.pkt;
        match check(&mut p) {
            Some(rs) => {
                if got.len() < 64 {
                    got.push(Got {
                        pkt: p,
                        rs,
                        baud: chain.baud,
                        asyn: chain.asyn,
                        inv: chain.inv,
                    });
                }
            }
            None if cap.exact => *bad += 1,
            None => {}
        }
    }

    pub(super) fn push_caps(c: &mut Chain, b: u8, got: &mut Vec<Got>, bad: &mut u64) {
        let mut i = 0;
        while i < c.caps.len() {
            let cp = &mut c.caps[i];
            cp.cur = (cp.cur << 1) | b;
            cp.nbits += 1;
            if cp.nbits == 8 {
                cp.pkt[cp.nbytes] = cp.cur;
                cp.nbytes += 1;
                cp.nbits = 0;
            }
            if cp.nbytes >= PKT_SIZE {
                let done = c.caps.remove(i);
                Self::try_packet(c, &done, got, bad);
                continue;
            }
            i += 1;
        }
    }

    pub(super) fn on_byte(c: &mut Chain, v: u8, got: &mut Vec<Got>, bad: &mut u64) {
        let mut i = 0;
        while i < c.caps.len() {
            let cp = &mut c.caps[i];
            cp.pkt[cp.nbytes] = v;
            cp.nbytes += 1;
            if cp.nbytes >= PKT_SIZE {
                let done = c.caps.remove(i);
                Self::try_packet(c, &done, got, bad);
                continue;
            }
            i += 1;
        }
        c.b1 = c.b0;
        c.b0 = v;
        if c.b1 == 0x55 && (c.b0 == 0x66 || c.b0 == 0x67) {
            c.start_cap(c.b0, true);
        }
    }

    pub(super) fn on_bit(c: &mut Chain, b: u8, got: &mut Vec<Got>, bad: &mut u64) {
        let b = b ^ c.inv as u8;
        if !c.asyn {
            Self::push_caps(c, b, got, bad);
            c.sr = (c.sr << 1) | b as u32;
            let w = c.sr & 0xFFFF;
            let (d6, d7) = (pop16(w ^ 0x5566), pop16(w ^ 0x5567));
            let d = d6.min(d7);
            // counted as a failed packet only when it looks like a real start: a preamble byte before it
            let lead = pop16((c.sr >> 16) & 0xFF ^ 0x55) <= 1;
            if d <= 1 {
                c.start_cap(if d7 < d6 { 0x67 } else { 0x66 }, d == 0 && lead);
            }
            return;
        }
        // UART: start bit 0, eight data bits LSB first, one or two stop bits 1
        match c.astate {
            0 => {
                if b == 0 {
                    c.astate = 1;
                    c.abit = 0;
                    c.acur = 0;
                }
            }
            1 => {
                c.acur |= b << c.abit;
                c.abit += 1;
                if c.abit == 8 {
                    c.astate = 2;
                }
            }
            2 => {
                if b != 1 {
                    c.astate = 0;
                } else {
                    let v = c.acur;
                    Self::on_byte(c, v, got, bad);
                    c.astate = 3;
                }
            }
            _ => {
                if b == 1 {
                    c.astate = 0;
                } else {
                    c.astate = 1;
                    c.abit = 0;
                    c.acur = 0;
                }
            }
        }
    }

    pub(super) fn run_chain(c: &mut Chain, d: &[f32], got: &mut Vec<Got>, bad: &mut u64) {
        let step = (c.baud as f64 / MID_RATE) as f32;
        let dec = (1.0 / (c.sps * 40.0)) as f32;
        let n = c.bx.len();
        for &x in d {
            c.bsum += (x - c.bx[c.bpos]) as f64;
            c.bx[c.bpos] = x;
            c.bpos += 1;
            if c.bpos == n {
                c.bpos = 0;
            }
            let v = (c.bsum / n as f64) as f32;
            if !c.init {
                c.hi = v;
                c.lo = v;
                c.init = true;
            }
            if v > c.hi {
                c.hi = v;
            } else {
                c.hi += (v - c.hi) * dec;
            }
            if v < c.lo {
                c.lo = v;
            } else {
                c.lo += (v - c.lo) * dec;
            }
            let lev = v > 0.5 * (c.hi + c.lo);
            if lev != c.prev_lev {
                c.ph *= 0.8;
            }
            c.prev_lev = lev;
            c.ph += step;
            if c.ph >= 0.5 {
                c.ph -= 1.0;
                Self::on_bit(c, lev as u8, got, bad);
            }
        }
    }

    pub(super) fn accept(&mut self, g: Got) {
        let info = header(&g.pkt);
        let now = self.now();
        self.ok += 1;
        if g.rs > 0 {
            self.corrected += 1;
        }
        self.last_good_sec = now;
        self.last_baud = g.baud;
        self.last_async = g.asyn;
        self.packets.push_front(PacketLog {
            time_sec: now,
            info: info.clone(),
            rs_errors: g.rs,
            baud: g.baud,
            asyn: g.asyn,
            inverted: g.inv,
            snr_db: self.fe.snr_ema as f32,
        });
        self.packets.truncate(PACKETS_MAX);
        let pos = self
            .images
            .iter()
            .position(|i| i.call == info.call && i.image_id == info.image_id);
        let im = match pos {
            Some(p) => &mut self.images[p],
            None => {
                self.images.push_front(Picture {
                    call: info.call.clone(),
                    image_id: info.image_id,
                    asm: Assembler::default(),
                    last_sec: now,
                    rev: 0,
                    built_rev: 0,
                    jpeg: Vec::new(),
                    reported: false,
                    saved_rev: 0,
                });
                if self.images.len() > IMAGES_MAX {
                    self.images.pop_back();
                }
                &mut self.images[0]
            }
        };
        if im.asm.add(&g.pkt) {
            im.rev += 1;
        }
        im.last_sec = now;
    }

    pub(super) fn picture_decode(im: &Picture, complete: bool) -> Decode {
        let a = &im.asm;
        Decode::new(
            ID,
            format!(
                "{} picture {} from {}: {}x{}, {} packets{}",
                if complete { "Complete" } else { "Partial" },
                im.image_id,
                im.call,
                a.width(),
                a.height(),
                a.packets(),
                if complete {
                    String::new()
                } else {
                    format!(", {} missing", a.missing())
                }
            ),
        )
        .field("callsign", &im.call)
        .field("image_id", im.image_id)
        .field("width", a.width())
        .field("height", a.height())
        .field("quality", a.quality())
        .field("packets", a.packets())
        .field("missing", a.missing())
        .field("complete", complete)
        .field("jpeg_bytes", im.jpeg.len())
    }

    pub(super) fn save(dir: &str, im: &mut Picture, complete: bool) {
        if dir.is_empty() || im.jpeg.is_empty() || im.saved_rev == im.rev {
            return;
        }
        let safe: String = im
            .call
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || *c == '-')
            .collect();
        let name = format!(
            "{safe}-{}{}.jpg",
            im.image_id,
            if complete { "" } else { "-partial" }
        );
        let path = std::path::Path::new(dir).join(name);
        if std::fs::create_dir_all(dir).is_ok() && std::fs::write(&path, &im.jpeg).is_ok() {
            im.saved_rev = im.rev;
            if complete {
                let _ = std::fs::remove_file(
                    std::path::Path::new(dir).join(format!("{safe}-{}-partial.jpg", im.image_id)),
                );
            }
        }
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput, force: bool) {
        let t = self.now();
        let dir = self.save_dir.clone();
        let mut changed = false;
        for im in self.images.iter_mut() {
            if im.rev != im.built_rev {
                im.built_rev = im.rev;
                im.jpeg = im.asm.jpeg();
                changed = true;
                let complete = im.asm.complete();
                if let Some(mut rgb) = decode_jpeg(&im.jpeg) {
                    let gaps = im.asm.gap_mcus();
                    if !gaps.is_empty() {
                        fill_gaps(&mut rgb, &gaps, 16);
                    }
                    let rgba = rgb
                        .rgb
                        .chunks_exact(3)
                        .flat_map(|p| [p[0], p[1], p[2], 255])
                        .collect();
                    out.images.push(ImageOut {
                        key: format!("ssdv.{}.{}", im.call, im.image_id),
                        title: format!("SSDV {} picture {}", im.call, im.image_id),
                        width: rgb.w as u32,
                        height: rgb.h as u32,
                        rgba,
                        partial: !complete,
                    });
                }
                if complete && !im.reported {
                    im.reported = true;
                    self.done += 1;
                    self.pending.push(Self::picture_decode(im, true));
                    Self::save(&dir, im, true);
                }
            }
            if !im.reported && (force || t - im.last_sec > 20.0) {
                // the picture stopped coming: what there is of it
                im.reported = true;
                self.pending.push(Self::picture_decode(im, false));
                Self::save(&dir, im, false);
            }
        }
        if changed {
            out.tables.push(self.table());
        }
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "ssdv.packets".into(),
            title: "SSDV packets (newest first)".into(),
            columns: [
                "Time s", "Call", "Image", "Packet", "Size", "MCU", "EOI", "RS fixed", "Speed",
                "SNR dB",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .packets
                .iter()
                .take(50)
                .map(|p| {
                    vec![
                        format!("{:.1}", p.time_sec),
                        p.info.call.clone(),
                        p.info.image_id.to_string(),
                        p.info.packet_id.to_string(),
                        format!("{}x{}", p.info.width, p.info.height),
                        if p.info.mcu_id == 0xFFFF {
                            "-".into()
                        } else {
                            p.info.mcu_id.to_string()
                        },
                        if p.info.eoi {
                            "yes".into()
                        } else {
                            String::new()
                        },
                        p.rs_errors.to_string(),
                        format!(
                            "{} {}{}",
                            p.baud,
                            if p.asyn { "RTTY" } else { "FSK" },
                            if p.inverted { " inv" } else { "" }
                        ),
                        format!("{:.1}", p.snr_db),
                    ]
                })
                .collect(),
        }
    }

    /// Build the pictures now and report the unfinished ones (the end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out, true);
        out.decodes.append(&mut self.pending);
    }
}

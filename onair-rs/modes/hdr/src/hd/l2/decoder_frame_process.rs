// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

use super::*;

impl L2Decoder {
    pub(super) fn frame_process(&mut self, buf: &mut [u8], channel: usize, pci: u32) {
        let has_audio = matches!(
            pci,
            PCI_AUDIO | PCI_AUDIO_OPP | PCI_AUDIO_FIXED | PCI_AUDIO_FIXED_OPP
        );
        let has_fixed = matches!(pci, PCI_AUDIO_FIXED | PCI_AUDIO_FIXED_OPP | PCI_FIXED);
        let mut audio_end = buf.len();
        if has_fixed {
            audio_end = self.fixed_data(buf, channel);
        }
        if !has_audio {
            return;
        }
        let mut offset = 0usize;
        while offset + 96 < audio_end {
            let start = offset;
            {
                let Ok(h) = <&mut [u8; 96]>::try_from(&mut buf[offset..offset + 96]) else {
                    return;
                };
                if rs_decode_header(h).is_none() {
                    return;
                }
            }
            let h: [u8; 14] = match buf[offset..offset + 14].try_into() {
                Ok(h) => h,
                Err(_) => return,
            };
            let codec = (h[8] & 0xF) as i32;
            let stream = ((h[8] >> 4) & 3) as i32;
            let blend = ((h[9] >> 1) & 3) as i32;
            let nop = ((h[12] >> 1) & 0x3F) as usize;
            let hef = h[12] >> 7;
            let la = h[13] as usize;
            offset += 14;
            let lcb = loc_bits(codec, stream);
            let loc_bytes = (lcb * nop + 4) / 8;
            if start + la + 1 < offset + loc_bytes || start + la >= audio_end {
                return;
            }
            let mut loc = Vec::with_capacity(nop);
            {
                let l = &buf[offset..offset + loc_bytes];
                let at = |i: usize| l.get(i).copied().unwrap_or(0) as usize;
                for j in 0..nop {
                    let v = if lcb == 16 {
                        at(2 * j) | at(2 * j + 1) << 8
                    } else if j % 2 == 0 {
                        (at(j / 2 * 3 + 1) & 0xF) << 8 | at(j / 2 * 3)
                    } else {
                        at(j / 2 * 3 + 2) << 4 | at(j / 2 * 3 + 1) >> 4
                    };
                    if (j == 0 && v <= la) || (j > 0 && v <= loc[j - 1]) || start + v >= audio_end {
                        return;
                    }
                    loc.push(v);
                }
            }
            offset += loc_bytes;
            if stream >= 2 {
                let Some(&last) = loc.last() else { return };
                offset = start + last + 1;
                continue;
            }
            let (mut prog_num, mut access, mut ptype) = (0i32, 0i32, -1i32);
            if hef != 0 {
                // header expansion fields (nrsc5 parse_hef()); every element's last byte says whether another follows
                let end = audio_end;
                let mut p = offset;
                loop {
                    if p >= end {
                        p = end;
                        break;
                    }
                    let c = buf[p];
                    let mut bad = false;
                    match (c >> 4) & 7 {
                        1 => {
                            prog_num = ((c >> 1) & 7) as i32;
                            if c & 1 != 0 {
                                if p + 2 >= end { bad = true } else { p += 2 }
                            }
                        }
                        2 => {
                            if p + 1 >= end {
                                bad = true;
                            } else {
                                access = ((c >> 3) & 1) as i32;
                                p += 1;
                                ptype = (((c & 1) as i32) << 7) | (buf[p] & 0x7F) as i32;
                            }
                        }
                        3 => {
                            let k = if c & 8 != 0 { 4 } else { 3 };
                            if p + k >= end { bad = true } else { p += k }
                        }
                        4 => {
                            let k = if c & 8 != 0 { 3 } else { 1 };
                            if p + k >= end { bad = true } else { p += k }
                        }
                        _ => {}
                    }
                    if bad {
                        p = end;
                        break;
                    }
                    let more = buf[p] & 0x80 != 0;
                    p += 1;
                    if !more {
                        break;
                    }
                }
                offset = p;
            }
            self.pdus += 1;
            {
                let pr = &mut self.prog(prog_num).p;
                pr.on_air = true;
                if stream == 0 {
                    pr.codec_mode = codec;
                    pr.blend = blend;
                    pr.access = access;
                    if ptype >= 0 {
                        pr.ptype = ptype;
                    }
                }
            }
            // program service data and the opportunistic AAS packets, in an HDLC stream across the PDUs
            let psd_end = start + la + 1;
            if psd_end > offset {
                let mut acc = std::mem::take(&mut self.prog(prog_num).psd);
                let mut open = self.prog(prog_num).psd_open;
                self.hdlc_feed(
                    &mut acc,
                    &mut open,
                    &buf[offset..psd_end],
                    HdlcKind::Psd,
                    channel,
                );
                let p = self.prog(prog_num);
                p.psd = acc;
                p.psd_open = open;
            }
            offset = psd_end;
            for &l in &loc {
                let last = start + l;
                if last < offset {
                    return;
                }
                let cnt = last - offset;
                let crc_ok = crc8(&buf[offset..=last]) == 0;
                let p = self.prog(prog_num);
                if crc_ok {
                    p.p.packets_ok += 1;
                } else {
                    p.p.packets_bad += 1;
                }
                p.bytes_now[channel] += cnt as u64;
                offset = last + 1;
            }
        }
    }

    pub(super) fn hdlc_feed(
        &mut self,
        acc: &mut Vec<u8>,
        open: &mut bool,
        p: &[u8],
        kind: HdlcKind,
        channel: usize,
    ) {
        for &b in p {
            if b == 0x7E {
                if *open {
                    match kind {
                        HdlcKind::Ccc => self.ccc_frame(acc, channel),
                        _ => self.aas_frame(acc),
                    }
                }
                acc.clear();
                *open = true;
            } else if *open {
                if acc.len() >= 8212 {
                    *open = false;
                    acc.clear();
                    continue;
                }
                acc.push(b);
            }
        }
    }

    pub(super) fn aas_frame(&mut self, f: &mut Vec<u8>) {
        let n = unescape(f);
        if n == 0 {
            return; // padding
        }
        if n < 7 || fcs16(&f[..n]) != FCS_GOOD {
            self.aas_bad += 1; // stations abandon frames now and then
            return;
        }
        self.aas_ok += 1;
        if f[0] != 0x21 {
            return;
        }
        let port = f[1] as i32 | (f[2] as i32) << 8;
        self.aas_packet(port, &f[5..n - 2]);
    }

    pub(super) fn ccc_frame(&mut self, f: &mut Vec<u8>, channel: usize) {
        let n = unescape(f);
        let ready = self.fixed[chan(channel)].ready;
        if n == 0 || ready || fcs16(&f[..n]) != FCS_GOOD {
            return;
        }
        let mut msgs = Vec::new();
        let fx = &mut self.fixed[chan(channel)];
        for i in 0..4 {
            fx.sub[i].length = 0;
            if 5 + i * 4 <= n {
                let mode = f[1 + i * 4] as usize | (f[2 + i * 4] as usize) << 8;
                let len = f[3 + i * 4] as usize | (f[4 + i * 4] as usize) << 8;
                if mode == 0 {
                    fx.sub[i] = Sub {
                        length: len,
                        ..Default::default()
                    };
                } else {
                    msgs.push(format!(
                        "HD Radio: fixed data subchannel mode {mode} is not supported"
                    ));
                }
            }
        }
        fx.ready = true;
        for m in msgs {
            self.say(m);
        }
    }

    /// nrsc5 process_fixed_data(): from the end of the frame backwards, the sync byte, the CCC bytes and the subchannels. Returns where
    /// the audio region ends.
    pub(super) fn fixed_data(&mut self, buf: &[u8], channel: usize) -> usize {
        let c = chan(channel);
        if buf.is_empty() {
            return 0;
        }
        let mut p = buf.len() as isize - 1;
        let width_of = |b: u8| -> usize {
            if b == 0 {
                1
            } else if (b >> 4) == (b & 0xF) {
                (b & 0xF) as usize * 2
            } else {
                0
            }
        };
        {
            let f = &mut self.fixed[c];
            if f.sync_count < 2 {
                let w = width_of(buf[p as usize]);
                if w > 0 && f.sync_width == w {
                    f.sync_count += 1;
                } else {
                    f.sync_count = 0;
                }
                f.sync_width = w;
                if f.sync_count < 2 {
                    return p as usize;
                }
            }
        }
        let sw = self.fixed[c].sync_width;
        p -= sw as isize;
        if p < 0 {
            return 0;
        }
        let mut ccc = std::mem::take(&mut self.fixed[c].ccc);
        let mut open = self.fixed[c].ccc_open;
        self.hdlc_feed(
            &mut ccc,
            &mut open,
            &buf[p as usize..p as usize + sw],
            HdlcKind::Ccc,
            c,
        );
        self.fixed[c].ccc = ccc;
        self.fixed[c].ccc_open = open;
        if !self.fixed[c].ready {
            return p as usize;
        }
        const BBM: [u8; 4] = [0x7D, 0x3A, 0xE2, 0x42];
        for i in (0..4).rev() {
            let len = self.fixed[c].sub[i].length;
            if len == 0 {
                continue;
            }
            p -= len as isize;
            if p < 0 {
                return 0;
            }
            for j in 0..len {
                let byte = buf[p as usize + j];
                let s = &mut self.fixed[c].sub[i];
                s.blocks.push(byte);
                if s.blocks.len() == 4 && s.blocks[..] != BBM {
                    s.blocks.remove(0); // not aligned yet: skip a byte
                }
                if s.blocks.len() == 255 + 4 {
                    let blk = std::mem::take(&mut s.blocks);
                    let mut acc = std::mem::take(&mut s.acc);
                    let mut open = s.open;
                    self.hdlc_feed(&mut acc, &mut open, &blk[4..], HdlcKind::Sub, c);
                    let s = &mut self.fixed[c].sub[i];
                    s.acc = acc;
                    s.open = open;
                }
            }
        }
        p as usize
    }

    // ------------------------------------------------------------ AAS packets (nrsc5 output.c)

    pub(super) fn aas_packet(&mut self, port: i32, p: &[u8]) {
        let pc = self.port_count.entry(port).or_insert((0, 0));
        pc.0 += 1;
        pc.1 += p.len() as u64;
        if port == 0x5100 || (0x5201..=0x5207).contains(&port) {
            self.id3(port & 7, p);
        } else if port == 0x20 {
            self.sig(p);
        } else if (0x401..=0x50FF).contains(&port) {
            self.last_data = self.now;
            let is_lot = self
                .sig_services
                .iter()
                .flat_map(|s| s.comps.iter())
                .any(|c| !c.audio && c.port == port && c.ctype == 3);
            if is_lot {
                self.lot(port, p);
            }
        }
    }
}

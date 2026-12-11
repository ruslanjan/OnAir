// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Header, frame and end decoding, calls and data.

use super::*;

impl DpmrRx {
    pub(super) fn decode_header(&mut self, e: f64) {
        let mut info = [0u8; 80];
        let mut got: Option<(Header, f32)> = None;
        for flip in 0..2 {
            if flip == 1 {
                self.g = -self.g;
                self.packet_hdr = !self.packet_hdr;
            }
            for part in 0..2 {
                let (f, snr) = self.block_at(e + (1 + 72 * part) as f64 * SPS, 60, 10, &mut info);
                if f.is_some()
                    && let Some(h) = header_parse(&info)
                {
                    got = Some((h, snr));
                    break;
                }
            }
            if got.is_none() {
                // HI1 repeats HI0: both copies' soft values added
                let (mut s0, snr) = self.soft(e + SPS, 60);
                let (s1, _) = self.soft(e + 73.0 * SPS, 60);
                for (a, b) in s0.iter_mut().zip(&s1) {
                    *a += b;
                }
                if block_decode_soft(&s0, 10, &mut info).is_some()
                    && let Some(h) = header_parse(&info)
                {
                    got = Some((h, snr));
                }
            }
            if got.is_some() {
                break;
            }
        }
        if got.is_none() {
            self.g = -self.g;
            self.packet_hdr = !self.packet_hdr;
        }
        if let Some(cc) = self.cc_at(e + 61.0 * SPS) {
            self.cc = cc;
        }
        let Some((h, snr)) = got else { return };
        self.good(snr);
        if h.typ == HDR_STATUS {
            let d = Decode::new(
                ID,
                format!(
                    "dPMR status {} from {} to {} (CC {})",
                    h.extra,
                    id_text(h.own.into()),
                    id_text(h.called.into()),
                    self.cc
                ),
            )
            .field("type", "status")
            .field("src", h.own)
            .field("dst", h.called)
            .field("status", h.extra)
            .field("cc", self.cc);
            self.emit(d);
            return;
        }
        if h.typ != HDR_COMM {
            let d = Decode::new(
                ID,
                format!(
                    "dPMR {} header {} -> {}",
                    hdr_type_name(h.typ),
                    id_text(h.own.into()),
                    id_text(h.called.into())
                ),
            )
            .field("type", hdr_type_name(h.typ))
            .field("src", h.own)
            .field("dst", h.called);
            self.emit(d);
            return;
        }
        if matches!(h.comm_mode, DATA1 | DATA2 | PACKET) {
            self.end_data();
            self.data = Some(Data {
                src: h.own,
                dst: h.called,
                packet: self.packet_hdr || h.comm_mode == PACKET,
                blocks: h.extra,
                text: String::new(),
            });
            return;
        }
        if let Some(c) = &self.call
            && c.src == i64::from(h.own)
            && c.dst == i64::from(h.called)
        {
            return;
        }
        self.start_call(
            h.own.into(),
            h.called.into(),
            h.call_type,
            h.comm_mode,
            h.emergency,
            false,
        );
    }

    pub(super) fn decode_frame(&mut self, s: f64) -> (bool, Option<i32>) {
        // the decision-directed level over the frame's own symbols
        {
            let v: Vec<f32> = (0..FRAME_SYM).map(|k| self.sym(s, k)).collect();
            let lv: Vec<f32> = v
                .iter()
                .map(|&y| hard4((y - self.d) / self.g) as f32)
                .collect();
            let c = fit_levels(&v, &lv);
            let r = c.a / self.g;
            if r > 0.5 && r < 2.0 {
                self.g = c.a;
                self.d = c.b;
            }
        }
        if (self.frame_idx % 2 == 1 || self.from_search)
            && let Some(cc) = self.cc_at(s)
            && self.frame_idx % 2 == 1
        {
            self.cc = cc;
        }
        let mut info = [0u8; 192];
        let (f, snr) = self.block_at(s + 12.0 * SPS, 36, 6, &mut info);
        let cch = if f.is_some() { cch_parse(&info) } else { None };
        let ok = cch.is_some();
        if let Some(c) = &cch {
            self.good(snr);
            if self.from_search {
                self.frame_idx = c.frame;
            }
        }
        if self.from_search && !ok {
            return (false, None);
        }
        let mode = cch
            .map(|c| c.comm_mode)
            .or(self
                .data
                .as_ref()
                .map(|d| if d.packet { PACKET } else { DATA2 }))
            .or(self.call.as_ref().map(|c| c.comm_mode));
        match mode {
            Some(DATA1 | DATA2 | PACKET) => {
                let (fx, _) = self.block_at(s + 48.0 * SPS, 144, 24, &mut info);
                if fx.is_some()
                    && let Some((blk, txt)) = data_parse(&info)
                    && let Some(d) = &mut self.data
                {
                    let at = blk.max(0) as usize * 21;
                    if at >= d.text.len() {
                        while d.text.len() < at {
                            d.text.push('?');
                        }
                        d.text += &txt;
                    }
                }
            }
            Some(_) => {
                if let Some(c) = &cch
                    && self.call.is_none()
                    && self.from_search
                {
                    self.start_call(-1, -1, c.call_type, c.comm_mode, c.emergency, true);
                }
                if let Some(c) = &cch
                    && self.call.is_some()
                {
                    self.id_halves[(c.frame & 3) as usize] = c.id_part;
                    let hv = self.id_halves;
                    let cc = self.cc;
                    if let Some(call) = &mut self.call {
                        if hv[0] >= 0 && hv[1] >= 0 {
                            call.dst = (i64::from(hv[0]) << 12) | i64::from(hv[1]);
                        }
                        if hv[2] >= 0 && hv[3] >= 0 {
                            call.src = (i64::from(hv[2]) << 12) | i64::from(hv[3]);
                        }
                        if call.cc < 0 {
                            call.cc = cc;
                        }
                    }
                }
                if let Some(call) = &mut self.call
                    && (ok || !self.fly)
                {
                    call.voice += 4;
                    self.tch_voice(s);
                }
            }
            None => {}
        }
        (ok, cch.map(|c| c.frame))
    }

    /// The four AMBE+2 frames of the TCH of the frame at `s`: 144 symbols, hard bits (the first bit of a dibit is 1 below
    /// zero, the second 1 on an outer level), 72 bits per frame. The voice is not scrambled (as DSDcc; the Golay code of
    /// the AMBE+2 frames checks out on an off-air recording only so).
    pub(super) fn tch_voice(&mut self, s: f64) {
        let mut air = [0u8; 288];
        for k in 0..144 {
            let l = hard4(self.x(s + 48.0 * SPS, k));
            air[2 * k] = u8::from(l < 0);
            air[2 * k + 1] = u8::from(l.abs() == 3);
        }
        for vf in 0..4 {
            let mut vb = [0u8; 72];
            vb.copy_from_slice(&air[72 * vf..72 * vf + 72]);
            if !self.voice.frame(&ambe72_plugin_frame(&vb)) {
                return;
            }
        }
    }

    /// AMBE+2 frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.frames()
    }

    pub(super) fn decode_end(&mut self, first: f64) {
        let mut info = [0u8; 48];
        let (f, snr) = self.block_at(first, 36, 6, &mut info);
        let own = if f.is_some() { end_parse(&info) } else { None };
        if own.is_some() {
            self.good(snr);
        }
        if self.data.is_some() {
            self.end_data();
        } else if self.call.is_some() {
            if let (Some(c), Some(o)) = (&mut self.call, own)
                && c.src < 0
            {
                c.src = o.into();
            }
            self.end_call(true);
        }
    }

    pub(super) fn start_call(
        &mut self,
        src: i64,
        dst: i64,
        ct: i32,
        cm: i32,
        emer: bool,
        late: bool,
    ) {
        self.end_call(false);
        self.id_halves = [-1; 4];
        self.call = Some(Call {
            src,
            dst,
            call_type: ct,
            comm_mode: cm,
            emergency: emer,
            cc: self.cc,
            start_s: self.now(),
            voice: 0,
            late,
        });
    }
    pub(super) fn end_call(&mut self, seen: bool) {
        self.voice.end_call();
        if let Some(c) = self.call.take() {
            let dur = self.now() - c.start_s;
            let d = Decode::new(
                ID,
                format!(
                    "dPMR call {} -> {} ({}, CC {}){}, {:.1} s, {} voice frames{}",
                    id_text(c.src),
                    id_text(c.dst),
                    call_type_name(c.call_type),
                    c.cc,
                    if c.emergency { ", EMERGENCY" } else { "" },
                    dur,
                    c.voice,
                    if seen { "" } else { ", signal lost" }
                ),
            )
            .field("type", "call")
            .field("src", c.src)
            .field("dst", c.dst)
            .field("call_type", call_type_name(c.call_type))
            .field("comm_mode", comm_mode_name(c.comm_mode))
            .field("cc", c.cc)
            .field("emergency", c.emergency)
            .field("duration_s", format!("{dur:.2}"))
            .field("voice_frames", c.voice)
            .field("late_entry", c.late)
            .field("end_seen", seen);
            self.emit(d);
        }
    }
    pub(super) fn end_data(&mut self) {
        if let Some(sd) = self.data.take() {
            let d = Decode::new(
                ID,
                format!(
                    "dPMR {} {} -> {}: {}",
                    if sd.packet {
                        "packet data"
                    } else {
                        "short message"
                    },
                    id_text(sd.src.into()),
                    id_text(sd.dst.into()),
                    sd.text
                ),
            )
            .field("type", if sd.packet { "packet" } else { "message" })
            .field("src", sd.src)
            .field("dst", sd.dst)
            .field("text", sd.text)
            .field("blocks", sd.blocks)
            .field("cc", self.cc);
            self.emit(d);
        }
    }
    pub(super) fn lost(&mut self) {
        self.end_call(false);
        self.end_data();
    }
}

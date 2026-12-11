// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DrmReceiver {
    pub fn new() -> Self {
        DrmReceiver {
            ofdm: ofdm::Ofdm::new(),
            frames: Vec::new(),
            pending: Vec::with_capacity(CHUNK),
            text: msg::TextDecoder::new(),
            selected: -1,
            audio_key: None,
            audio_ok: 0,
            audio_bad: 0,
            super_ok: 0,
            super_bad: 0,
            xhe: XheParser::default(),
            pend_e: None,
            recent: VecDeque::new(),
            data: Default::default(),
            service_key: String::new(),
            slides: 0,
            decodes: 0,
            level_db: -120.0,
            status_text: String::new(),
        }
    }

    /// The audio frames of the last super frames (oldest first), for tests and tools.
    pub fn recent_audio_frames(&self) -> impl Iterator<Item = &AudioFrame> {
        self.recent.iter()
    }

    /// The text message of the audio service.
    pub fn text_message(&self) -> &str {
        self.text.text()
    }

    /// Audio frames received well and badly.
    pub fn audio_counts(&self) -> (u64, u64) {
        (self.audio_ok, self.audio_bad)
    }

    /// The back end (FAC, SDC, counters).
    pub fn backend(&self) -> &backend::Backend {
        &self.ofdm.be
    }

    pub(super) fn mode_e(&self) -> bool {
        self.ofdm.be.mode() == Some(MODE_E)
    }

    pub(super) fn on_logical(&mut self, f: LogicalFrame, out: &mut RxOutput) {
        let sd = *self.ofdm.be.sdc();
        // data services
        for i in 0..4 {
            let a = &sd.app[i];
            if a.present == 0 {
                self.data[i] = None;
                continue;
            }
            let key = (
                a.stream_id,
                a.packet_id,
                a.packet_len,
                a.domain,
                (a.n_app << 16) | ((a.app_data[0] as u32) << 8) | a.app_data[1] as u32,
            );
            if self.data[i].as_ref().is_none_or(|d| d.key != key) {
                let mut demux = PacketDemux::default();
                demux.configure(a.packet_len.max(0) as usize, a.packet_id);
                self.data[i] = Some(DataService {
                    key,
                    demux,
                    mot: MotDecoder::default(),
                    last_slide: 0,
                    tpeg_frames: 0,
                });
            }
            if a.packet == 0
                || a.data_unit == 0
                || a.stream_id as usize != f.stream
                || a.packet_len <= 0
            {
                continue;
            }
            let app = if a.n_app >= 2 {
                (((a.app_data[0] & 7) as i32) << 8) | a.app_data[1] as i32
            } else {
                -1
            };
            let Some(ds) = &mut self.data[i] else {
                continue;
            };
            let mut units = Vec::new();
            ds.demux.feed(&f.data, &mut units);
            for u in units {
                if a.domain == 0 && app == 0x004 {
                    if let Some((off, len)) = rusty_air_sdr_drm::data::group_payload(&u) {
                        let p = &u[off..off + len];
                        let mut k = 0;
                        while k + 3 <= p.len() {
                            let fl = ((p[k + 1] as usize) << 8) | p[k + 2] as usize;
                            if p[k] == 0xFF && fl > 0 && k + 3 + fl <= p.len() {
                                ds.tpeg_frames += 1;
                                k += 3 + fl;
                            } else {
                                k += 1;
                            }
                        }
                    }
                    continue;
                }
                if a.domain != 0 || !(app == 0x002 || app == 0x003 || app == 0x007) {
                    continue;
                }
                let mut objs = Vec::new();
                ds.mot.data_group(&u, &mut objs);
                for o in objs {
                    let what = String::from_utf8_lossy(rusty_air_sdr_dab::mot::content_type_name(
                        o.content_type,
                        o.subtype,
                    ))
                    .into_owned();
                    if o.content_type == 2 && app == 0x002 {
                        let h = fnv(&o.body) ^ o.slide_id as u64;
                        if h == ds.last_slide {
                            continue;
                        }
                        let Some((w, hgt, rgba)) = data::decode_image(&o.body) else {
                            continue;
                        };
                        ds.last_slide = h;
                        self.slides += 1;
                        self.decodes += 1;
                        let title = if o.caption.is_empty() {
                            o.name.clone()
                        } else {
                            o.caption.clone()
                        };
                        out.images.push(ImageOut {
                            key: format!("slide{}", i),
                            title: title.clone(),
                            width: w,
                            height: hgt,
                            rgba,
                            partial: false,
                        });
                        out.decodes.push(
                            Decode::new(
                                ID,
                                format!(
                                    "slide show: {} ({}x{}, {} bytes)",
                                    o.name,
                                    w,
                                    hgt,
                                    o.body.len()
                                ),
                            )
                            .field("type", "slide")
                            .field("name", &o.name)
                            .field("caption", &o.caption)
                            .field("content", &what)
                            .field("width", w)
                            .field("height", hgt),
                        );
                    } else {
                        self.decodes += 1;
                        let mut d = Decode::new(
                            ID,
                            format!("data object: {} ({}, {} bytes)", o.name, what, o.body.len()),
                        )
                        .field("type", "object")
                        .field("name", &o.name)
                        .field("content", &what);
                        if rusty_air_sdr_drm::data::looks_text(&o.body) {
                            let mut buf =
                                vec![0u8; 2 * o.body.len().min(rusty_air_sdr_drm::data::TEXT_BYTES)];
                            let n = rusty_air_sdr_drm::data::display_text(&o.body, &mut buf);
                            d = d.field("text", String::from_utf8_lossy(&buf[..n]));
                        }
                        out.decodes.push(d);
                    }
                }
            }
        }
        // the audio service
        let sel = self.selected;
        let au = if (0..4).contains(&sel) && sd.audio[sel as usize].present != 0 {
            Some(sd.audio[sel as usize])
        } else {
            sd.audio.iter().find(|a| a.present != 0).copied()
        };
        let Some(au) = au else { return };
        if au.stream_id as usize != f.stream {
            return;
        }
        let len = f.data.len();
        let mut audio_len = len;
        if au.text != 0 && len > 4 {
            audio_len = len - 4;
            if self.text.feed(&f.data[len - 4..]) && !self.text.text().is_empty() {
                let t = self.text.text().to_owned();
                self.decodes += 1;
                out.text.push(TextOut {
                    channel: "text".into(),
                    text: format!("{t}\n"),
                });
                out.decodes.push(
                    Decode::new(ID, format!("text: {t}"))
                        .field("type", "text")
                        .field("text", &t),
                );
            }
        }
        let key = (au.short_id, au.coding, au.rate_code, au.stream_id);
        if self.audio_key != Some(key) || f.after_gap {
            self.audio_key = Some(key);
            self.xhe.reset();
            self.pend_e = None;
        }
        let e = self.mode_e();
        let (sf, len_a) = if e {
            if f.position.is_multiple_of(2) {
                self.pend_e = Some((f.index, f.data[..audio_len].to_vec(), f.len_a));
                return;
            }
            match self.pend_e.take() {
                Some((idx, mut first, la)) if idx + 1 == f.index => {
                    first.extend_from_slice(&f.data[..audio_len]);
                    (first, 2 * la)
                }
                _ => return,
            }
        } else {
            (f.data[..audio_len].to_vec(), f.len_a)
        };
        let frames = if au.coding == 3 {
            self.xhe.parse(&sf)
        } else if au.coding == 0 {
            let rate = [0, 12000, 0, 24000, 0, 48000, 0, 0][(au.rate_code & 7) as usize];
            audio::aac_frames(&sf, len_a, e, rate)
        } else {
            return;
        };
        match frames {
            Some(fr) => {
                self.super_ok += 1;
                for a in fr {
                    if a.crc_ok == Some(false) {
                        self.audio_bad += 1;
                    } else {
                        self.audio_ok += 1;
                    }
                    if self.recent.len() >= KEEP_FRAMES {
                        self.recent.pop_front();
                    }
                    self.recent.push_back(a);
                }
            }
            None => {
                self.super_bad += 1;
                self.audio_bad += rusty_air_sdr_drm::aac::num_frames(e, 24000).max(1) as u64;
            }
        }
    }
}

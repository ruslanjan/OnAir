// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One run of the generator: the checks before the thread starts, and the loop of the thread.
use super::{AudioSource, GenConfig, Shared, Source, lock};
use crate::media::{list_pictures, load_picture};
use crate::mp2tone::{FRAME_SEC, Mp2Tone};
use crate::mpeg2::{Encoder, EncoderConfig};
use crate::mux::{Mux, MuxConfig};
use crate::output::{Output, Sink};
use crate::overlay::Layout;
use crate::overlay_draw::OverlayRenderer;
use crate::params::{
    FrameTypes, audio_track_count, effective_audio_kbps, estimate, min_video_kbps,
    mpeg2_frame_rate, pids,
};
use crate::picture::{Yuv, blend_rgba, draw_test_card, fit_rgba, to_rgba};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

/// The preview is at most this wide.
const PREVIEW_WIDTH: usize = 480;

pub(crate) struct Job {
    c: GenConfig,
    sink: Sink,
    pictures: Vec<String>,
    still: Yuv,
    fps: f64,
    enc: EncoderConfig,
    mux: MuxConfig,
}

/// A picture file fitted into the output size.
fn load_still(path: &str, c: &GenConfig) -> Result<Yuv, String> {
    let (w, h, rgba) = load_picture(path)?;
    let mut out = Yuv::new(c.enc.width as usize, c.enc.height as usize);
    fit_rgba(&rgba, w, h, &mut out, c.fit);
    Ok(out)
}

impl Job {
    /// Everything that can fail is done here, before the thread starts, so that the window can show the reason.
    pub fn prepare(c: &GenConfig) -> Result<Job, String> {
        let s = &c.enc;
        if s.width % 2 != 0 || s.height % 2 != 0 {
            return Err("Width and height must be even for 4:2:0.".into());
        }
        if s.width < 16 || s.height < 16 || s.width > 1920 || s.height > 1152 {
            return Err("The picture size must be from 16x16 to 1920x1152.".into());
        }
        let (code, n, d, fps) = mpeg2_frame_rate(s.fps);
        let bud = estimate(s);
        // a mux rate below what the streams need: the video gives way
        let mut video_kbps = bud.video;
        if (bud.mux as f64) < bud.total {
            video_kbps -= bud.total - bud.mux as f64;
            if video_kbps < min_video_kbps(s) as f64 {
                return Err(
                    "The mux rate is too low for this picture size, the sound and the tables."
                        .into(),
                );
            }
        }
        let (pmt_pid, video_pid, audio_pid) = pids(s);
        let tracks = audio_track_count(s) as u16;
        let audio_pids: Vec<u16> = (0..tracks).map(|k| audio_pid + k).collect();
        let mut used = vec![0, 0x11, 0x1FFF, pmt_pid, video_pid];
        used.extend_from_slice(&audio_pids);
        let count = used.len();
        used.sort_unstable();
        used.dedup();
        if used.len() != count {
            return Err(
                "The PIDs must be different from each other and from 0x0000, 0x0011 and 0x1FFF."
                    .into(),
            );
        }
        let mut pictures = Vec::new();
        let mut still = Yuv::new(s.width as usize, s.height as usize);
        if c.source == Source::Picture {
            pictures = list_pictures(&c.path);
            if pictures.is_empty() {
                return Err(
                    "Choose a picture file (PNG, JPEG or BMP) or a folder of pictures.".into(),
                );
            }
            still = load_still(&pictures[0], c)?;
        }
        let sink = if c.preview_only {
            Sink::null()
        } else {
            match c.output {
                Output::File => Sink::file(&c.ts_path)?,
                Output::Udp | Output::Rtp => {
                    Sink::network(c.output == Output::Rtp, &c.host, c.port, c.ttl)?
                }
            }
        };
        Ok(Job {
            sink,
            pictures,
            still,
            fps,
            enc: EncoderConfig {
                width: s.width as usize,
                height: s.height as usize,
                rate_code: (code, n, d),
                fps,
                bitrate: video_kbps * 1000.0,
                gop_frames: ((s.gop_seconds * fps).round() as u32).max(1),
                intra_only: s.frames == FrameTypes::IOnly,
            },
            mux: MuxConfig {
                mux_bps: bud.mux as f64 * 1000.0,
                service_id: s.service_id as u16,
                pmt_pid,
                video_pid,
                audio_pids,
                service_name: s.service_name.clone(),
                provider: s.provider.clone(),
            },
            c: c.clone(),
        })
    }

    pub fn run(mut self, shared: &Shared) {
        let c = self.c.clone();
        let (w, h) = (self.enc.width, self.enc.height);
        let fps = self.fps;
        let live = c.preview_only || c.output != Output::File;
        let total_frames = if live {
            u64::MAX
        } else {
            ((c.seconds.max(0.1) * fps).round() as u64).max(1)
        };
        let tracks = self.mux.audio_pids.len();
        let mut encoder = Encoder::new(self.enc.clone());
        let mut mux = Mux::new(self.mux.clone());
        let tone = if c.audio == AudioSource::Tone {
            c.tone_hz
        } else {
            0.0
        };
        let mut sound = Mp2Tone::new(
            tone,
            0.1,
            c.enc.channels as u32,
            effective_audio_kbps(&c.enc) as u32,
        );
        let (mut audio_t, mut pes_t, mut pes) = (0.0f64, 0.0f64, Vec::<u8>::new());
        let mut renderer = OverlayRenderer::new();
        if let Some(f) = &c.font {
            renderer.set_font(f);
        }
        let mut layout = Layout::default();
        let mut layout_serial = u64::MAX;
        let mut ovl: Vec<u8> = Vec::new();
        let mut ovl_rows = (0usize, 0usize); // the rows of the overlay that are not empty
        let mut frame = Yuv::new(w, h);
        let (mut slide, mut slide_t) = (0usize, 0.0f64);
        let mut out = Vec::with_capacity(1 << 16);
        let t0 = Instant::now();
        let mut last_preview = t0 - Duration::from_secs(1);
        let (mut late, mut repeated) = (0u32, 0u32);
        let mut n = 0u64;
        while n < total_frames && !shared.stop.load(Ordering::SeqCst) {
            let t = n as f64 / fps;
            if live {
                let due = t0 + Duration::from_secs_f64(t);
                let now = Instant::now();
                if now > due + Duration::from_millis(200) {
                    late += 1;
                } else if due > now {
                    std::thread::sleep(due - now);
                }
            }
            // the picture
            match c.source {
                Source::Generator => draw_test_card(&mut frame, n as u32, fps, c.pattern),
                Source::Picture => {
                    if self.pictures.len() > 1 && t >= slide_t + c.slide_seconds.max(0.5) {
                        slide_t = t;
                        let mut done = false;
                        for _ in 0..self.pictures.len() {
                            slide += 1;
                            if slide >= self.pictures.len() {
                                if !c.repeat {
                                    done = true;
                                    break;
                                }
                                slide = 0;
                            }
                            if let Ok(p) = load_still(&self.pictures[slide], &c) {
                                self.still = p;
                                break;
                            }
                        }
                        if done {
                            break; // the last picture of the folder has had its time
                        }
                    }
                    frame.clone_from(&self.still);
                }
            }
            // the overlay: drawn again when it changed, and for every picture when text rolls through it
            let changed = {
                let o = lock(&shared.overlay);
                if o.1 != layout_serial {
                    layout = o.0.clone();
                    layout_serial = o.1;
                    true
                } else {
                    false
                }
            };
            if !layout.blocks.is_empty() && (changed || !layout.is_static()) {
                renderer.render(&layout, &c.enc, t, w, h, &mut ovl);
                let used = |row: &[u8]| row.chunks_exact(4).any(|p| p[3] != 0);
                let first = ovl.chunks_exact(w * 4).position(used).unwrap_or(h);
                let last = ovl
                    .chunks_exact(w * 4)
                    .rposition(used)
                    .map_or(first, |r| r + 1);
                ovl_rows = (first & !1, last.max(first));
            } else if changed {
                ovl_rows = (0, 0);
            }
            if ovl_rows.1 > ovl_rows.0 {
                let (a, b) = ovl_rows;
                blend_rgba(&ovl[a * w * 4..b * w * 4], w, b - a, &mut frame, 0, a);
            }
            let t_next = (n + 1) as f64 / fps;
            let mut level = 0;
            if !c.preview_only {
                let coded = encoder.encode(&frame);
                level = coded.level;
                repeated += coded.repeated as u32;
                mux.push_video(&coded.data, t);
                // the sound up to the end of this picture, the same on every track, in PES packets of about 2930 bytes
                while tracks > 0 && audio_t < t_next {
                    if pes.is_empty() {
                        pes_t = audio_t;
                    }
                    pes.extend_from_slice(&sound.frame());
                    audio_t += FRAME_SEC;
                    if pes.len() + sound.frame_bytes() > 2930 || audio_t - pes_t >= 0.4 {
                        for k in 0..tracks {
                            mux.push_audio(k, &pes, pes_t);
                        }
                        pes.clear();
                    }
                }
                out.clear();
                let at = mux.time();
                mux.run_until(t_next, &mut out);
                self.sink.write(&out, at);
            }
            n += 1;
            let now = Instant::now();
            if now.duration_since(last_preview) >= Duration::from_millis(100) || n == total_frames {
                last_preview = now;
                let (pw, ph, rgba) = to_rgba(&frame, PREVIEW_WIDTH);
                let mut p = lock(&shared.preview);
                *p = super::Preview {
                    serial: p.serial + 1,
                    w: pw,
                    h: ph,
                    rgba,
                };
            }
            {
                let mut s = lock(&shared.stats);
                s.seconds = t_next;
                s.frames = n;
                s.bytes = self.sink.bytes;
                s.kbps = self.sink.bytes as f64 * 8.0 / t_next / 1000.0;
                s.progress = if live {
                    0.0
                } else {
                    n as f64 / total_frames as f64
                };
                s.late_frames = late;
                s.repeated_frames = repeated;
                s.level = level;
            }
            if let Some(e) = &self.sink.failed {
                lock(&shared.stats).error = e.clone();
                break;
            }
        }
        if !c.preview_only {
            // what still waits: the rest of the sound and of the last pictures
            if !pes.is_empty() {
                for k in 0..tracks {
                    mux.push_audio(k, &pes, pes_t);
                }
            }
            out.clear();
            let at = mux.time();
            mux.flush(3.0, &mut out);
            self.sink.write(&out, at);
            self.sink.finish();
            let mut s = lock(&shared.stats);
            s.bytes = self.sink.bytes;
            if let Some(e) = &self.sink.failed
                && s.error.is_empty()
            {
                s.error = e.clone();
            }
        }
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The player of one service: sound (MPEG audio and AAC through `symphonia`), pictures (H.264 with the `video`
//! feature), closed captions from the video user data, teletext and DVB subtitles. It replaces the FFmpeg player of
//! the C++ app (`core/src/tv/player.cpp`): sound and pictures come out as they are decoded, the presentation clock
//! (the newest audio PTS, else the video PTS) times the subtitles.

use crate::audio::{AudioCodec, AudioDecoder, OUT_RATE};
use crate::captions::{CaptionDecoder, cc_from_avc, cc_from_mpeg2};
use crate::demux::{StreamKind, SubEntry, TsService, TsSnapshot};
use crate::dvbsub::DvbSubDecoder;
use crate::teletext::TeletextDecoder;
use crate::ts::{PesAssembler, TS_PACKET, parse_pes_header, pid_of};
use crate::video::{VideoCodec, VideoDecoder};
use rusty_air_sdr_core::{AudioBlock, ImageOut, TextOut};

/// Which subtitles to show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SubtitleChoice {
    Off,
    /// The first real subtitle track (DVB before teletext).
    Auto,
    /// The n-th subtitle track of the service (0 based), see [`subtitle_tracks`].
    Track(usize),
}

/// What the player plays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlayerSelection {
    /// None: the first service with sound or pictures that is not scrambled.
    pub service: Option<u16>,
    /// Audio track (0 based) of the service.
    pub audio: usize,
    pub subtitles: SubtitleChoice,
    /// Teletext page shown as text (100..899).
    pub teletext_page: u16,
    /// Decode pictures.
    pub video: bool,
}

impl Default for PlayerSelection {
    fn default() -> Self {
        PlayerSelection {
            service: None,
            audio: 0,
            subtitles: SubtitleChoice::Auto,
            teletext_page: 100,
            video: true,
        }
    }
}

/// The subtitle tracks of a service: (stream PID, entry).
pub fn subtitle_tracks(sv: &TsService) -> Vec<(u16, SubEntry)> {
    let mut v: Vec<(u16, SubEntry)> = sv
        .streams
        .iter()
        .filter(|s| matches!(s.kind, StreamKind::Subtitles | StreamKind::Teletext))
        .flat_map(|s| {
            s.subs
                .iter()
                .filter(|e| e.is_subtitle())
                .map(move |e| (s.pid, e.clone()))
        })
        .collect();
    v.sort_by_key(|(_, e)| e.teletext);
    v
}

/// Pick the service to play.
pub fn pick_service(snap: &TsSnapshot, want: Option<u16>) -> Option<&TsService> {
    match want {
        Some(id) => snap.services.iter().find(|s| s.id == id),
        None => snap
            .services
            .iter()
            .find(|s| s.have_pmt && s.has_av() && !s.scrambled)
            .or_else(|| snap.services.iter().find(|s| s.have_pmt && s.has_av())),
    }
}

/// What the player is set up for (to see whether a new service list changes anything).
#[derive(Clone, Debug, Default, PartialEq)]
struct Plan {
    sid: Option<u16>,
    name: String,
    audio: Option<(u16, String)>,
    video: Option<(u16, String)>,
    teletext: Option<u16>,
    sub: Option<(u16, SubEntry)>,
}

/// The player.
pub struct Player {
    sel: PlayerSelection,
    plan: Plan,
    audio_pes: Option<PesAssembler>,
    audio: Option<AudioDecoder>,
    video_pes: Option<PesAssembler>,
    video: Option<VideoDecoder>,
    video_codec: VideoCodec,
    captions: CaptionDecoder,
    teletext: Option<TeletextDecoder>,
    dvbsub: Option<DvbSubDecoder>,
    clock: Option<f64>,
    pending_image: Option<ImageOut>,
    last_caption: String,
    last_ttx_sub: String,
    last_ttx_page: String,
    last_sub_seq: u64,
    pending_pes: Vec<(bool, Vec<u8>)>,
}

impl Default for Player {
    fn default() -> Self {
        Self::new()
    }
}

impl Player {
    pub fn new() -> Self {
        Player {
            sel: PlayerSelection::default(),
            plan: Plan::default(),
            audio_pes: None,
            audio: None,
            video_pes: None,
            video: None,
            video_codec: VideoCodec::Other,
            captions: CaptionDecoder::new(),
            teletext: None,
            dvbsub: None,
            clock: None,
            pending_image: None,
            last_caption: String::new(),
            last_ttx_sub: String::new(),
            last_ttx_page: String::new(),
            last_sub_seq: 0,
            pending_pes: Vec::new(),
        }
    }

    pub fn selection(&self) -> PlayerSelection {
        self.sel
    }

    /// Change what is played; takes effect at the next [`Player::configure`].
    pub fn select(&mut self, sel: PlayerSelection) {
        if sel != self.sel {
            self.sel = sel;
            self.plan = Plan {
                sid: Some(u16::MAX),
                ..Default::default()
            }; // force a rebuild
        }
    }

    /// The service being played.
    pub fn service(&self) -> Option<u16> {
        self.plan.sid
    }

    /// Set up the decoders for the service list.
    pub fn configure(&mut self, snap: &TsSnapshot) {
        let mut plan = Plan::default();
        if let Some(sv) = pick_service(snap, self.sel.service) {
            plan.sid = Some(sv.id);
            plan.name = sv.display_name();
            let audios: Vec<_> = sv
                .streams
                .iter()
                .filter(|s| s.kind == StreamKind::Audio)
                .collect();
            if let Some(a) = audios.get(self.sel.audio).or(audios.first()) {
                plan.audio = Some((a.pid, a.codec.clone()));
            }
            if let Some(v) = sv.streams.iter().find(|s| s.kind == StreamKind::Video) {
                plan.video = Some((v.pid, v.codec.clone()));
            }
            plan.teletext = sv
                .streams
                .iter()
                .find(|s| s.kind == StreamKind::Teletext)
                .map(|s| s.pid);
            let tracks = subtitle_tracks(sv);
            plan.sub = match self.sel.subtitles {
                SubtitleChoice::Off => None,
                SubtitleChoice::Auto => tracks.first().cloned(),
                SubtitleChoice::Track(n) => tracks.get(n).cloned(),
            };
        }
        if plan == self.plan {
            return;
        }
        if plan.audio != self.plan.audio {
            self.audio_pes = plan
                .audio
                .as_ref()
                .map(|(pid, _)| PesAssembler::new(*pid, 256 * 1024));
            self.audio = plan
                .audio
                .as_ref()
                .map(|(_, c)| AudioDecoder::new(AudioCodec::from_codec_name(c)));
        }
        if plan.video != self.plan.video {
            self.video_codec = plan
                .video
                .as_ref()
                .map_or(VideoCodec::Other, |(_, c)| VideoCodec::from_codec_name(c));
            self.video_pes = plan
                .video
                .as_ref()
                .map(|(pid, _)| PesAssembler::new(*pid, 4 << 20));
            self.video = plan
                .video
                .as_ref()
                .map(|_| VideoDecoder::new(self.video_codec));
            self.captions.reset();
            self.last_caption.clear();
        }
        if plan.teletext != self.plan.teletext {
            self.teletext = plan.teletext.map(TeletextDecoder::new);
            self.last_ttx_page.clear();
            self.last_ttx_sub.clear();
        }
        if plan.sub != self.plan.sub {
            self.dvbsub = match &plan.sub {
                Some((pid, e)) if !e.teletext => Some(DvbSubDecoder::new(*pid, e.page, e.anc_page)),
                _ => None,
            };
            self.last_sub_seq = 0;
        }
        if plan.sid != self.plan.sid {
            self.clock = None;
        }
        self.plan = plan;
    }

    /// Data was lost before the next packet.
    pub fn loss(&mut self) {
        for p in [&mut self.audio_pes, &mut self.video_pes]
            .into_iter()
            .flatten()
        {
            p.loss();
        }
        if let Some(a) = &mut self.audio {
            a.loss();
        }
        if let Some(t) = &mut self.teletext {
            t.loss();
        }
        if let Some(d) = &mut self.dvbsub {
            d.loss();
        }
    }

    /// One packet of the multiplex.
    pub fn push(&mut self, p: &[u8; TS_PACKET]) {
        let pid = pid_of(p);
        let mut done = std::mem::take(&mut self.pending_pes);
        if let Some(a) = self.audio_pes.as_mut().filter(|a| a.pid() == pid) {
            a.push(p, |pes| done.push((true, pes.to_vec())));
        }
        if let Some(v) = self.video_pes.as_mut().filter(|v| v.pid() == pid) {
            v.push(p, |pes| done.push((false, pes.to_vec())));
        }
        for (is_audio, pes) in done.drain(..) {
            self.pes(is_audio, &pes);
        }
        self.pending_pes = done;
        if let Some(t) = self.teletext.as_mut().filter(|t| t.pid() == pid) {
            t.push(p);
        }
        if let Some(d) = self.dvbsub.as_mut().filter(|d| d.pid() == pid) {
            d.push(p);
        }
    }

    fn pes(&mut self, is_audio: bool, pes: &[u8]) {
        let Some(h) = parse_pes_header(pes) else {
            return;
        };
        let es = &pes[h.payload.min(pes.len())..];
        if is_audio {
            if let Some(a) = &mut self.audio {
                a.push(es, h.pts);
                if a.pts.is_some() {
                    self.clock = a.pts;
                }
            }
            return;
        }
        let t = h.pts.or(self.clock).unwrap_or(0.0);
        let cc = match self.video_codec {
            VideoCodec::H264 => cc_from_avc(es, false),
            VideoCodec::Hevc => cc_from_avc(es, true),
            VideoCodec::Mpeg2 => cc_from_mpeg2(es),
            VideoCodec::Other => Vec::new(),
        };
        if !cc.is_empty() {
            self.captions.feed(&cc, t);
        }
        if self.audio.as_ref().is_none_or(|a| a.frames == 0) {
            self.clock = h.pts.or(self.clock);
        }
        if self.sel.video
            && let Some(v) = &mut self.video
            && let Some(img) = v.push(es, h.pts, &self.plan.name)
        {
            self.pending_image = Some(img);
        }
    }

    /// The presentation clock (seconds of PTS).
    pub fn clock(&self) -> Option<f64> {
        self.clock
    }

    /// One line about what plays.
    pub fn describe(&self) -> String {
        let Some(sid) = self.plan.sid else {
            return "no service to play".into();
        };
        let mut s = format!("{} ({sid})", self.plan.name);
        if let Some((_, c)) = &self.plan.audio {
            match &self.audio {
                Some(a) if a.codec() == AudioCodec::Unsupported => {
                    s += &format!(", {c} sound: no decoder")
                }
                Some(a) if a.frames > 0 => s += &format!(", {c} {} Hz", a.stream_rate),
                _ => s += &format!(", {c}"),
            }
        }
        if let Some((_, c)) = &self.plan.video {
            if crate::video::can_decode(self.video_codec) {
                if let Some(v) = self.video.as_ref().filter(|v| v.frames > 0) {
                    s += &format!(", {c} {}x{}", v.width, v.height);
                } else {
                    s += &format!(", {c}");
                }
            } else {
                s += &format!(", {c} pictures not decoded");
            }
        }
        s
    }

    /// Audio and video statistics: (audio frames, audio errors, pictures).
    pub fn counters(&self) -> (u64, u64, u64) {
        (
            self.audio.as_ref().map_or(0, |a| a.frames),
            self.audio.as_ref().map_or(0, |a| a.errors),
            self.video.as_ref().map_or(0, |v| v.frames),
        )
    }

    /// Hand out what was decoded since the last call.
    pub fn output(
        &mut self,
        audio: &mut Option<AudioBlock>,
        images: &mut Vec<ImageOut>,
        text: &mut Vec<TextOut>,
    ) {
        if let Some(a) = &mut self.audio
            && a.pending() > 0
        {
            let ch = a.channels().max(1);
            let s = a.take();
            match audio {
                Some(b) if b.channels == ch && b.rate == OUT_RATE => {
                    b.samples.extend_from_slice(&s)
                }
                _ => {
                    *audio = Some(AudioBlock {
                        rate: OUT_RATE,
                        channels: ch,
                        samples: s,
                    })
                }
            }
        }
        if let Some(img) = self.pending_image.take() {
            images.push(img);
        }
        let clock = self.clock.unwrap_or(0.0);
        // closed captions
        if self.captions.any() {
            let c = self.captions.at(clock);
            if c != self.last_caption {
                if !c.is_empty() {
                    text.push(TextOut {
                        channel: "captions".into(),
                        text: format!("{c}\n"),
                    });
                }
                self.last_caption = c;
            }
        }
        // DVB subtitles as a picture
        if let Some(d) = &mut self.dvbsub {
            let shown = d.display_at(clock);
            let seq = shown.as_ref().map_or(0, |s| s.seq);
            if seq != self.last_sub_seq {
                self.last_sub_seq = seq;
                let img = match shown {
                    Some(s) => {
                        let (w, h) = (
                            s.disp_w.clamp(1, 4096) as usize,
                            s.disp_h.clamp(1, 4096) as usize,
                        );
                        let (w, h, rgba) = crate::video::scale(w, h, &s.composite());
                        ImageOut {
                            key: "subtitles".into(),
                            title: "Subtitles".into(),
                            width: w,
                            height: h,
                            rgba,
                            partial: false,
                        }
                    }
                    None => ImageOut {
                        key: "subtitles".into(),
                        title: "Subtitles".into(),
                        width: 1,
                        height: 1,
                        rgba: vec![0; 4],
                        partial: false,
                    },
                };
                images.push(img);
            }
        }
        // teletext: the subtitle page and the page asked for
        if let Some(t) = &self.teletext {
            if let Some((_, e)) = self.plan.sub.as_ref().filter(|(_, e)| e.teletext)
                && let Some(p) = t.page(e.page, None).filter(|p| p.complete)
            {
                let s = p.subtitle_text();
                if s != self.last_ttx_sub {
                    if !s.is_empty() {
                        text.push(TextOut {
                            channel: "subtitles".into(),
                            text: format!("{s}\n"),
                        });
                    }
                    self.last_ttx_sub = s;
                }
            }
            if let Some(p) = t.page(self.sel.teletext_page, None).filter(|p| p.complete) {
                let full = p.text();
                let body: String = full.lines().skip(1).collect::<Vec<_>>().join("\n");
                if body != self.last_ttx_page {
                    self.last_ttx_page = body;
                    text.push(TextOut {
                        channel: "teletext".into(),
                        text: format!("--- page {} ---\n{full}\n", p.number),
                    });
                }
            }
        }
    }

    /// The teletext decoder of the service (pages for a viewer).
    pub fn teletext(&self) -> Option<&TeletextDecoder> {
        self.teletext.as_ref()
    }

    /// The caption decoder (cues for an export).
    pub fn captions(&self) -> &CaptionDecoder {
        &self.captions
    }
}

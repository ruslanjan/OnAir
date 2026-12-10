// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The encoding settings of the digital video generator, the bitrate estimate they give, and the checks on them.
//! The formulas are those of `core/src/tv/videogen_params.cpp` of the C++ app. This port has one video encoder
//! (MPEG-2, I/P or I-only) and one sound encoder (MPEG-1 Layer II, 48 kHz), so the encoder lists are not here.

/// What the transport stream carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TsContent {
    VideoOnly,
    VideoAudio,
    /// Video and 2 to 4 audio tracks; every track carries the same sound on its own PID.
    VideoMultiAudio,
}

/// Picture types. `Ip`: an I-picture each GOP, and between them only the changed parts of the picture are sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameTypes {
    Ip,
    IOnly,
}

/// The name of the video encoder (written to the settings file, as the C++ app does).
pub const VIDEO_ENCODER: &str = "mpeg2video";
/// The name of the sound encoder.
pub const AUDIO_ENCODER: &str = "mp2";
/// The frame rates MPEG-2 can signal exactly and that the window offers.
pub const FRAME_RATES: [f64; 16] = [
    1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 12.5, 15.0, 20.0, 24.0, 25.0, 30.0, 50.0,
];
/// The bitrates of a Layer II track (kbit/s). Mono: up to 192; stereo: from 128.
pub const AUDIO_KBPS: [i32; 6] = [64, 96, 128, 192, 256, 384];
/// The lowest MPEG-2 video bitrate the generator allows, bit/s per macroblock.
pub const MPEG2_MIN_BITS_PER_MB: i64 = 160;

#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub content: TsContent,
    // video
    /// The video bitrate follows [`suggest_video_kbps`].
    pub auto_bitrate: bool,
    pub video_kbps: i32,
    pub fps: f64,
    pub width: i32,
    pub height: i32,
    pub gop_seconds: f64,
    pub frames: FrameTypes,
    // audio
    /// `VideoMultiAudio` only (2..4).
    pub audio_tracks: i32,
    pub audio_kbps: i32,
    pub channels: i32,
    // transport stream
    /// Mux rate = the suggested total; otherwise `mux_kbps`.
    pub auto_mux: bool,
    pub mux_kbps: i32,
    pub service_id: i32,
    pub auto_pids: bool,
    pub pmt_pid: i32,
    pub video_pid: i32,
    /// Audio track n is on `audio_pid + n`.
    pub audio_pid: i32,
    pub service_name: String,
    pub provider: String,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            content: TsContent::VideoAudio,
            auto_bitrate: true,
            video_kbps: 1000,
            fps: 15.0,
            width: 720,
            height: 576,
            gop_seconds: 2.0,
            frames: FrameTypes::Ip,
            audio_tracks: 2,
            audio_kbps: 96,
            channels: 1,
            auto_mux: true,
            mux_kbps: 1300,
            service_id: 1,
            auto_pids: true,
            pmt_pid: 0x1000,
            video_pid: 0x100,
            audio_pid: 0x101,
            service_name: "RustyAirSDR video".into(),
            provider: "RustyAirSDR".into(),
        }
    }
}

/// The PIDs in use: (PMT, video, first audio).
pub fn pids(s: &Settings) -> (u16, u16, u16) {
    if s.auto_pids {
        (0x1000, 0x100, 0x101)
    } else {
        (s.pmt_pid as u16, s.video_pid as u16, s.audio_pid as u16)
    }
}

/// 0 for video only.
pub fn audio_track_count(s: &Settings) -> i32 {
    match s.content {
        TsContent::VideoOnly => 0,
        TsContent::VideoAudio => 1,
        TsContent::VideoMultiAudio => s.audio_tracks.clamp(2, 4),
    }
}

/// The Layer II bitrate in use: the nearest allowed one for the channel count.
pub fn effective_audio_kbps(s: &Settings) -> i32 {
    let (lo, hi) = if s.channels >= 2 {
        (128, 384)
    } else {
        (64, 192)
    };
    let want = s.audio_kbps.clamp(lo, hi);
    *AUDIO_KBPS
        .iter()
        .min_by_key(|k| (**k - want).abs())
        .unwrap_or(&128)
}

/// Bits per pixel for a watchable MPEG-2 picture: a rule of thumb, not a measurement.
pub fn bits_per_pixel(f: FrameTypes) -> f64 {
    match f {
        FrameTypes::Ip => 0.32 * 1.15,
        FrameTypes::IOnly => 0.32 * 2.5,
    }
}

pub fn macroblocks(width: i32, height: i32) -> i32 {
    ((width.max(1) + 15) / 16) * ((height.max(1) + 15) / 16)
}

/// The lowest video bitrate in kbit/s (rounded up to 10).
pub fn min_video_kbps(s: &Settings) -> i32 {
    let bits = macroblocks(s.width, s.height) as i64 * MPEG2_MIN_BITS_PER_MB;
    (((bits + 9999) / 10000 * 10) as i32).max(10)
}

/// The video bitrate the picture settings need, in kbit/s (rounded to 10).
pub fn suggest_video_kbps(s: &Settings) -> i32 {
    let kb = bits_per_pixel(s.frames) * s.width as f64 * s.height as f64 * s.fps.max(0.1) / 1000.0;
    50.max((kb / 10.0).round() as i32 * 10)
        .max(min_video_kbps(s))
}

/// The suggestion or the user's own value, never below [`min_video_kbps`].
pub fn effective_video_kbps(s: &Settings) -> i32 {
    min_video_kbps(s).max(if s.auto_bitrate {
        suggest_video_kbps(s)
    } else {
        s.video_kbps
    })
}

/// The transport stream budget in kbit/s: what each part adds and the mux rate it needs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Budget {
    pub video: f64,
    /// All audio tracks.
    pub audio: f64,
    /// PES headers, TS headers, adaptation fields and PCR.
    pub pes_ts: f64,
    /// PAT, PMT and SDT repeated.
    pub psi_si: f64,
    /// video + audio + pes_ts + psi_si.
    pub total: f64,
    /// The total plus 3 % for null packets, rounded up to 10 kbit/s.
    pub suggested_mux: i32,
    /// The mux rate used: `suggested_mux` or the user's.
    pub mux: i32,
}

pub fn estimate(s: &Settings) -> Budget {
    let fps = s.fps.max(0.1);
    let video = effective_video_kbps(s) as f64;
    let tracks = audio_track_count(s) as f64;
    let akbps = effective_audio_kbps(s) as f64;
    let audio = tracks * akbps;
    // A TS packet carries 184 bytes of payload behind its 4 byte header. Each picture is one PES (19 header bytes
    // with PTS and DTS) and its last packet is half empty on average. An audio PES is about 2930 bytes, at least
    // every 0.5 s. The PCR (every 40 ms) takes 8 bytes of adaptation field.
    let ts = |kbit: f64| kbit * 4.0 / 184.0;
    let v_pes = fps * (19.0 + 92.0) * 8.0 / 1000.0;
    let a_pes = if tracks > 0.0 {
        let pes_per_sec = (akbps * 1000.0 / 8.0 / 2930.0).max(2.0);
        tracks * pes_per_sec * (14.0 + 92.0) * 8.0 / 1000.0
    } else {
        0.0
    };
    let pcr = 25.0 * 8.0 * 8.0 / 1000.0;
    let pes_ts = ts(video) + ts(audio) + v_pes + a_pes + pcr;
    // PAT and PMT 10 times a second, SDT twice
    let psi_si = (10.0 + 10.0 + 2.0) * 188.0 * 8.0 / 1000.0;
    let total = video + audio + pes_ts + psi_si;
    let suggested_mux = (total * 1.03 / 10.0).ceil() as i32 * 10;
    let mux = if s.auto_mux {
        suggested_mux
    } else {
        s.mux_kbps.max(100)
    };
    Budget {
        video,
        audio,
        pes_ts,
        psi_si,
        total,
        suggested_mux,
        mux,
    }
}

/// Plain warnings for settings that will not work as asked (empty when fine).
pub fn check_settings(s: &Settings, b: &Budget) -> Vec<&'static str> {
    let mut w = Vec::new();
    if (b.mux as f64) < b.total {
        w.push("The mux rate is below what the streams need: the video bitrate is lowered to fit.");
    }
    if s.width % 2 != 0 || s.height % 2 != 0 {
        w.push("Width and height must be even for 4:2:0.");
    }
    if s.width > 1920 || s.height > 1152 {
        w.push("MPEG-2 Main Profile at High Level stops at 1920x1152.");
    }
    if !s.auto_bitrate && s.video_kbps < min_video_kbps(s) {
        w.push("The video bitrate is below the MPEG-2 minimum for this picture size: the minimum is used.");
    }
    if (mpeg2_frame_rate(s.fps).3 - s.fps).abs() > 1e-3 {
        w.push("MPEG-2 cannot signal this frame rate: the nearest one is used.");
    }
    w
}

/// The MPEG-2 frame rate nearest to `fps`: (frame_rate_code, extension n, extension d, the rate in frames per
/// second). The rate is code value x (n + 1) / (d + 1) (ISO/IEC 13818-2 clause 6.3.3).
pub fn mpeg2_frame_rate(fps: f64) -> (u8, u8, u8, f64) {
    const CODES: [(u8, f64); 5] = [(2, 24.0), (3, 25.0), (5, 30.0), (6, 50.0), (8, 60.0)];
    let mut best = (3u8, 0u8, 0u8, 25.0f64);
    let mut err = f64::MAX;
    for (code, v) in CODES {
        for n in 0..4u8 {
            for d in 0..32u8 {
                let r = v * (n as f64 + 1.0) / (d as f64 + 1.0);
                let e = (r - fps).abs();
                // the nearest rate; between equal ones the simplest fraction
                let simpler = (e - err).abs() <= 1e-9
                    && (n as u32 + d as u32) < (best.1 as u32 + best.2 as u32);
                if e < err - 1e-9 || simpler {
                    err = err.min(e);
                    best = (code, n, d, r);
                }
            }
        }
    }
    best
}

/// The parameters an overlay block can show (the rows of the encoding table). The numbers are those of the C++
/// app, so a saved overlay keeps its meaning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Param {
    VideoCodec,
    VideoBitrate,
    Resolution,
    FrameRate,
    Gop,
    FrameTypes,
    Profile,
    RateControl,
    PixelFormat,
    Preset,
    Latency,
    AudioCodec,
    AudioBitrate,
    SampleRate,
    Channels,
    TsContent,
    MuxRate,
    TotalRate,
    Service,
}

/// All parameters in the order of their numbers.
pub const PARAMS: [Param; 19] = [
    Param::VideoCodec,
    Param::VideoBitrate,
    Param::Resolution,
    Param::FrameRate,
    Param::Gop,
    Param::FrameTypes,
    Param::Profile,
    Param::RateControl,
    Param::PixelFormat,
    Param::Preset,
    Param::Latency,
    Param::AudioCodec,
    Param::AudioBitrate,
    Param::SampleRate,
    Param::Channels,
    Param::TsContent,
    Param::MuxRate,
    Param::TotalRate,
    Param::Service,
];

pub fn param_label(p: Param) -> &'static str {
    match p {
        Param::VideoCodec => "Video codec",
        Param::VideoBitrate => "Video bitrate",
        Param::Resolution => "Resolution",
        Param::FrameRate => "Frame rate",
        Param::Gop => "GOP",
        Param::FrameTypes => "Frame types",
        Param::Profile => "Profile",
        Param::RateControl => "Rate control",
        Param::PixelFormat => "Pixel format",
        Param::Preset => "Encoder preset",
        Param::Latency => "Latency tuning",
        Param::AudioCodec => "Audio codec",
        Param::AudioBitrate => "Audio bitrate",
        Param::SampleRate => "Sample rate",
        Param::Channels => "Audio channels",
        Param::TsContent => "TS content",
        Param::MuxRate => "TS mux rate",
        Param::TotalRate => "Total TS rate",
        Param::Service => "Service",
    }
}

/// "1000 kbit/s", "12.50 Mbit/s".
pub fn kbps_text(v: f64) -> String {
    if v >= 10000.0 {
        format!("{:.2} Mbit/s", v / 1000.0)
    } else {
        format!("{v:.0} kbit/s")
    }
}

/// "15 fps", "12.5 fps".
pub fn fps_text(f: f64) -> String {
    if (f - f.round()).abs() < 1e-6 {
        format!("{f:.0} fps")
    } else {
        format!("{f:.1} fps")
    }
}

/// "720x576", "15 fps", "1000 kbit/s" ...
pub fn param_value(p: Param, s: &Settings) -> String {
    let bu = estimate(s);
    let tracks = audio_track_count(s);
    match p {
        Param::VideoCodec => format!("MPEG-2 ({VIDEO_ENCODER})"),
        Param::VideoBitrate => kbps_text(bu.video),
        Param::Resolution => format!("{}x{}", s.width, s.height),
        Param::FrameRate => fps_text(s.fps),
        Param::Gop => match s.frames {
            FrameTypes::IOnly => "all-intra".into(),
            FrameTypes::Ip => {
                format!(
                    "{:.1} s ({} frames)",
                    s.gop_seconds,
                    ((s.gop_seconds * s.fps).round() as i32).max(1)
                )
            }
        },
        Param::FrameTypes => if s.frames == FrameTypes::Ip {
            "I/P"
        } else {
            "I-only"
        }
        .into(),
        Param::Profile | Param::Preset => "-".into(),
        Param::RateControl => "CBR".into(),
        Param::PixelFormat => "yuv420p 8-bit".into(),
        Param::Latency => "default".into(),
        Param::AudioCodec => if tracks > 0 {
            "MPEG-1 Layer II"
        } else {
            "no audio"
        }
        .into(),
        Param::AudioBitrate => {
            if tracks > 0 {
                kbps_text(effective_audio_kbps(s) as f64)
            } else {
                "-".into()
            }
        }
        Param::SampleRate => "48.0 kHz".into(),
        Param::Channels => if s.channels >= 2 { "stereo" } else { "mono" }.into(),
        Param::TsContent => {
            if tracks == 0 {
                "video only".into()
            } else {
                format!("video + {tracks} audio")
            }
        }
        Param::MuxRate => kbps_text(bu.mux as f64),
        Param::TotalRate => kbps_text(bu.total),
        Param::Service => format!("{} ({})", s.service_name, s.service_id),
    }
}

/// The settings as "key=value" lines (the keys of the C++ app's `videogen.txt`).
pub fn save_settings(s: &Settings) -> String {
    let frames = if s.frames == FrameTypes::IOnly { 2 } else { 1 };
    format!(
        "content={}\nvenc={VIDEO_ENCODER}\nautobr={}\nvkbps={}\nfps={}\nw={}\nh={}\ngop={}\nframes={frames}\n\
         aenc={AUDIO_ENCODER}\natracks={}\nakbps={}\narate=48000\nach={}\nautomux={}\nmux={}\nsid={}\nautopid={}\n\
         pmtpid={}\nvpid={}\napid={}\nsname={}\nsprov={}\n",
        s.content as i32,
        s.auto_bitrate as i32,
        s.video_kbps,
        s.fps,
        s.width,
        s.height,
        s.gop_seconds,
        s.audio_tracks,
        s.audio_kbps,
        s.channels,
        s.auto_mux as i32,
        s.mux_kbps,
        s.service_id,
        s.auto_pids as i32,
        s.pmt_pid,
        s.video_pid,
        s.audio_pid,
        s.service_name,
        s.provider
    )
}

/// The opposite of [`save_settings`]: unknown keys are skipped, missing ones keep their value.
pub fn load_settings(text: &str, s: &mut Settings) {
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let i: i32 = v.trim().parse().unwrap_or(0);
        let d: f64 = v.trim().parse().unwrap_or(0.0);
        match k {
            "content" => {
                s.content = [
                    TsContent::VideoOnly,
                    TsContent::VideoAudio,
                    TsContent::VideoMultiAudio,
                ][i.clamp(0, 2) as usize]
            }
            "autobr" => s.auto_bitrate = i != 0,
            "vkbps" => s.video_kbps = i.clamp(10, 100000),
            "fps" => s.fps = d.clamp(1.0, 60.0),
            "w" => s.width = i.clamp(16, 1920) & !1,
            "h" => s.height = i.clamp(16, 1152) & !1,
            "gop" => s.gop_seconds = d.clamp(0.1, 10.0),
            // 0 (I/P/B of the C++ app) reads as I/P: this encoder makes no B-pictures
            "frames" => {
                s.frames = if i == 2 {
                    FrameTypes::IOnly
                } else {
                    FrameTypes::Ip
                }
            }
            "atracks" => s.audio_tracks = i.clamp(2, 4),
            "akbps" => s.audio_kbps = i.clamp(16, 640),
            "ach" => s.channels = i.clamp(1, 2),
            "automux" => s.auto_mux = i != 0,
            "mux" => s.mux_kbps = i.clamp(100, 200000),
            "sid" => s.service_id = i.clamp(1, 65535),
            "autopid" => s.auto_pids = i != 0,
            "pmtpid" => s.pmt_pid = i.clamp(0x20, 0x1FFE),
            "vpid" => s.video_pid = i.clamp(0x20, 0x1FFE),
            "apid" => s.audio_pid = i.clamp(0x20, 0x1FFA),
            "sname" => s.service_name = v.to_string(),
            "sprov" => s.provider = v.to_string(),
            _ => {}
        }
    }
}

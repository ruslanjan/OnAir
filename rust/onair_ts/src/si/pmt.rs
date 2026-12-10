// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Program Map Table: the elementary streams of a programme with their kind, codec, language and subtitle pages.

use crate::{rd, rd16};

/// Stream kind codes of `PmtStream::kind`.
pub const KIND_DATA: u8 = 0;
/// Video.
pub const KIND_VIDEO: u8 = 1;
/// Audio.
pub const KIND_AUDIO: u8 = 2;
/// DVB subtitles.
pub const KIND_SUBTITLES: u8 = 3;
/// Teletext.
pub const KIND_TELETEXT: u8 = 4;

/// One elementary stream of a PMT.
#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct PmtStream {
    /// stream_type.
    pub stream_type: i32,
    /// elementary_PID.
    pub pid: i32,
    /// `KIND_*`.
    pub kind: u8,
    /// Number of valid bytes of `codec`.
    pub codec_len: u8,
    /// 3 language bytes are valid.
    pub has_lang: u8,
    /// ISO 639 language code (raw bytes).
    pub lang: [u8; 3],
    /// Codec name, ASCII ("H.264", "type 0x06"...).
    pub codec: [u8; 24],
    /// Index of its first entry in the sub array.
    pub sub_first: u32,
    /// Number of sub entries.
    pub sub_count: u32,
}

/// One language / page entry of a subtitling (0x59) or teletext (0x56) descriptor.
#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct PmtSub {
    /// 1 for teletext, 0 for DVB subtitles.
    pub teletext: u8,
    /// Language code.
    pub lang: [u8; 3],
    /// subtitling_type, or the teletext_type (descriptor byte >> 3).
    pub typ: i32,
    /// composition_page_id, or the teletext page 100..899.
    pub page: i32,
    /// ancillary_page_id (DVB only).
    pub anc_page: i32,
}

/// Header fields of a parsed PMT.
#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct PmtInfo {
    /// program_number.
    pub prog: i32,
    /// PCR_PID.
    pub pcr_pid: i32,
    /// A CA descriptor (0x09) was seen at program or stream level.
    pub ca: u8,
    /// Streams written.
    pub n_streams: u32,
    /// Subs written.
    pub n_subs: u32,
}

/// Codec name and kind of a stream_type (ISO/IEC 13818-1 table 2-34 plus the Chinese AVS family, GB/T 17975.1).
fn stream_kind(st: i32) -> (&'static [u8], u8) {
    match st {
        0x01 => (b"MPEG-1 video", KIND_VIDEO),
        0x02 => (b"MPEG-2", KIND_VIDEO),
        0x03 => (b"MPEG-1 audio", KIND_AUDIO),
        0x04 => (b"MPEG audio", KIND_AUDIO),
        0x0F => (b"AAC", KIND_AUDIO),
        0x11 => (b"HE-AAC", KIND_AUDIO),
        0x1B => (b"H.264", KIND_VIDEO),
        0x24 => (b"HEVC", KIND_VIDEO),
        0x81 => (b"AC-3", KIND_AUDIO),
        0x87 => (b"E-AC-3", KIND_AUDIO),
        // DRA sound (GB/T 22726) in Chinese streams; the registration descriptor "DRA1" (below) names it too. Stream type from memory of GY/T 220.1, unchecked.
        0x14 => (b"DRA", KIND_AUDIO),
        0x42 => (b"AVS", KIND_VIDEO),
        0xD2 => (b"AVS2", KIND_VIDEO),
        0xD4 => (b"AVS3", KIND_VIDEO),
        _ => (b"", KIND_DATA),
    }
}

/// Set the codec name of a stream.
fn set_codec(st: &mut PmtStream, name: &[u8]) {
    st.codec = [0; 24];
    st.codec[..name.len()].copy_from_slice(name);
    st.codec_len = name.len() as u8;
}

/// "type 0x%02X" for a stream type with no known codec.
fn type_name(st: &mut PmtStream) {
    const H: &[u8; 16] = b"0123456789ABCDEF";
    let t = st.stream_type as u8;
    set_codec(st, &[b't', b'y', b'p', b'e', b' ', b'0', b'x', H[(t >> 4) as usize], H[(t & 15) as usize]]);
}

/// Parse a PMT section (`s.len() >= 12`): streams with their codec, kind, language and the subtitling / teletext page lists. Streams past the array
/// capacity are dropped; `n_subs` counts every sub entry (overlapping descriptors of corrupt sections can exceed the section length / 5), only the first
/// `subs.len()` are stored: call again with a bigger array when `n_subs > subs.len()`.
pub fn parse_pmt(s: &[u8], streams: &mut [PmtStream], subs: &mut [PmtSub]) -> Option<PmtInfo> {
    let len = s.len();
    if len < 12 {
        return None;
    }
    let mut info = PmtInfo { prog: rd16(s, 3), pcr_pid: ((rd(s, 8) & 0x1F) << 8) | rd(s, 9), ..Default::default() };
    let pil = (((rd(s, 10) & 0x0F) << 8) | rd(s, 11)) as usize;
    let mut ca = false;
    let mut i = 12;
    while i + 2 <= 12 + pil && i + 2 <= len {
        let tag = rd(s, i);
        let l = rd(s, i + 1) as usize;
        if tag == 0x09 {
            ca = true;
        }
        i += 2 + l;
    }
    let mut i = 12 + pil;
    let (mut ns, mut nb) = (0usize, 0usize);
    while i + 5 <= len.saturating_sub(4) {
        let mut st = PmtStream {
            stream_type: rd(s, i),
            pid: ((rd(s, i + 1) & 0x1F) << 8) | rd(s, i + 2),
            sub_first: nb as u32,
            ..Default::default()
        };
        let esl = (((rd(s, i + 3) & 0x0F) << 8) | rd(s, i + 4)) as usize;
        let (name, kind) = stream_kind(st.stream_type);
        set_codec(&mut st, name);
        st.kind = kind;
        let mut j = i + 5;
        while j + 2 <= i + 5 + esl && j + 2 <= len {
            let tag = rd(s, j);
            let l = rd(s, j + 1) as usize;
            if j + 2 + l > len {
                break;
            }
            let d = &s[j + 2..j + 2 + l];
            let lang3 = |st: &mut PmtStream| {
                if l >= 3 {
                    st.lang.copy_from_slice(&d[..3]);
                    st.has_lang = 1;
                }
            };
            match tag {
                0x09 => ca = true,
                0x05 => {
                    if l >= 4 && &d[..4] == b"DRA1" {
                        set_codec(&mut st, b"DRA");
                        st.kind = KIND_AUDIO;
                    }
                }
                0x0A => lang3(&mut st),
                0x6A => {
                    set_codec(&mut st, b"AC-3");
                    st.kind = KIND_AUDIO;
                }
                0x7A => {
                    set_codec(&mut st, b"E-AC-3");
                    st.kind = KIND_AUDIO;
                }
                0x7B => {
                    set_codec(&mut st, b"DTS");
                    st.kind = KIND_AUDIO;
                }
                0x7C => {
                    set_codec(&mut st, b"AAC");
                    st.kind = KIND_AUDIO;
                }
                // extension descriptor: AC-4 (descriptor_tag_extension 0x15, EN 300 468 annex D.7)
                0x7F if l >= 1 && d[0] == 0x15 => {
                    set_codec(&mut st, b"AC-4");
                    st.kind = KIND_AUDIO;
                }
                0x59 => {
                    set_codec(&mut st, b"DVB subtitles");
                    st.kind = KIND_SUBTITLES;
                    lang3(&mut st);
                    let mut k = 0;
                    while k + 8 <= l {
                        if nb < subs.len() {
                            subs[nb] = PmtSub {
                                teletext: 0,
                                lang: [d[k], d[k + 1], d[k + 2]],
                                typ: d[k + 3] as i32,
                                page: rd16(d, k + 4),
                                anc_page: rd16(d, k + 6),
                            };
                        }
                        nb += 1;
                        k += 8;
                    }
                }
                0x56 => {
                    set_codec(&mut st, b"Teletext");
                    st.kind = KIND_TELETEXT;
                    lang3(&mut st);
                    let mut k = 0;
                    while k + 5 <= l {
                        let mag = if d[k + 3] & 7 != 0 { (d[k + 3] & 7) as i32 } else { 8 };
                        let b = d[k + 4] as i32;
                        k += 5;
                        if (b >> 4) > 9 || (b & 15) > 9 {
                            continue;
                        }
                        if nb < subs.len() {
                            subs[nb] = PmtSub {
                                teletext: 1,
                                lang: [d[k - 5], d[k - 4], d[k - 3]],
                                typ: (d[k - 2] >> 3) as i32,
                                page: mag * 100 + (b >> 4) * 10 + (b & 15),
                                anc_page: 0,
                            };
                        }
                        nb += 1;
                    }
                }
                0x46 => {
                    set_codec(&mut st, b"VBI teletext");
                    st.kind = KIND_TELETEXT;
                }
                _ => {}
            }
            j += 2 + l;
        }
        if st.codec_len == 0 {
            type_name(&mut st);
        }
        st.sub_count = (nb as u32) - st.sub_first;
        if ns < streams.len() {
            streams[ns] = st;
            ns += 1;
        }
        i += 5 + esl;
    }
    info.ca = ca as u8;
    info.n_streams = ns as u32;
    info.n_subs = nb as u32;
    Some(info)
}

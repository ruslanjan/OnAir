// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shortwave decoder routing (port of core/src/shortwave/shortwave_route.cpp; pure logic). The table of one-click
//! decoders and the set that is switched on. Each decoder takes the capture and a dial offset: where its dial sits
//! relative to 0 Hz of the input; it listens to the upper sideband above that dial. The listened channel is the
//! signal, so the decoder's dial goes `pitch` below it; a lower sideband decoder gets the mirrored (conjugate)
//! capture. With `ch` the channel's offset from the input's 0 Hz:
//!
//! ```text
//!     USB:  dial offset =  ch - pitch
//!     LSB:  dial offset = -ch - pitch      (the input is mirrored: the channel is at -ch)
//! ```

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Dec {
    Rtty = 0,
    Cw,
    Psk,
    Ft8,
    Ft4,
    Wspr,
    Js8,
    Sstv,
    Olivia,
    Contestia,
    Mfsk,
    Thor,
    DominoEx,
    Hell,
    HamDrm,
    FreeDv,
    Ale,
    Ardop,
    Pactor,
    Mt63,
    Fsq,
    Ifkp,
    Navtex,
    Wefax,
    TimeSig,
    HfId,
}

pub const DEC_COUNT: usize = 26;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Out {
    Text,
    Lines,
    Picture,
    Status,
}

#[derive(Debug, Clone, Copy)]
pub struct DecoderInfo {
    pub id: Dec,
    pub key: &'static str,
    pub name: &'static str,
    pub group: &'static str,
    pub blurb: &'static str,
    pub out: Out,
    /// +1 upper, -1 lower.
    pub sideband: i32,
    /// Where the clicked signal sits in the decoder's audio.
    pub pitch_hz: f64,
    pub needs: Option<&'static str>,
    /// The identifier's mode id / sub-mode id this decoder answers to ("" none).
    pub sig_id: &'static str,
    pub def_mhz: f64,
    /// The Rust receiver that runs it (a mode id of this workspace), None when it is not wired here.
    pub rust_id: Option<&'static str>,
}

#[allow(clippy::too_many_arguments)]
const fn row(
    id: Dec,
    key: &'static str,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    out: Out,
    pitch_hz: f64,
    needs: Option<&'static str>,
    def_mhz: f64,
    rust_id: Option<&'static str>,
) -> DecoderInfo {
    DecoderInfo {
        id,
        key,
        name,
        group,
        blurb,
        out,
        sideband: 1,
        pitch_hz,
        needs,
        sig_id: key,
        def_mhz,
        rust_id,
    }
}

pub const TABLE: [DecoderInfo; DEC_COUNT] = [
    row(
        Dec::Rtty,
        "rtty",
        "RTTY",
        "Text",
        "Radioteletype, ITA2 Baudot: 45.45 / 50 / 75 / 100 baud, shifts 170 to 850 Hz found by itself. Press it on a signal and the text appears below.",
        Out::Text,
        1500.0,
        None,
        10.100,
        Some("rtty"),
    ),
    row(
        Dec::Cw,
        "cw",
        "CW",
        "Text",
        "Morse code, speed found by itself (a skimmer: every carrier within 7 kHz of the channel). Decodes the signal the marker is on.",
        Out::Text,
        0.0,
        None,
        7.030,
        Some("cw"),
    ),
    row(
        Dec::Psk,
        "psk",
        "PSK31",
        "Text",
        "PSK31 / PSK63 / QPSK keyboard chat. Every signal within 200 to 3800 Hz is decoded, text per signal.",
        Out::Text,
        1500.0,
        None,
        14.070,
        Some("psk31"),
    ),
    row(
        Dec::Ft8,
        "ft8",
        "FT8",
        "Weak signal",
        "FT8 (15 s slots) on the channel; needs a clock within about a second.",
        Out::Lines,
        1500.0,
        None,
        14.074,
        Some("ft8"),
    ),
    row(
        Dec::Ft4,
        "ft4",
        "FT4",
        "Weak signal",
        "FT4 (7.5 s slots).",
        Out::Lines,
        1500.0,
        None,
        14.080,
        Some("ft4"),
    ),
    row(
        Dec::Wspr,
        "wspr",
        "WSPR",
        "Weak signal",
        "WSPR beacons (2 minute slots).",
        Out::Lines,
        1500.0,
        None,
        14.0956,
        Some("wspr"),
    ),
    row(
        Dec::Js8,
        "js8",
        "JS8",
        "Weak signal",
        "JS8Call messages and heartbeats.",
        Out::Lines,
        1500.0,
        None,
        14.078,
        Some("js8call"),
    ),
    row(
        Dec::Sstv,
        "sstv",
        "SSTV",
        "Images",
        "Slow-scan TV (Robot, Martin, Scottie, PD): the picture builds line by line, the mode is read from the start tone.",
        Out::Picture,
        1500.0,
        None,
        14.230,
        Some("sstv"),
    ),
    row(
        Dec::Olivia,
        "olivia",
        "Olivia",
        "Text",
        "Olivia MFSK keyboard mode (8 to 64 tones, 125 to 2000 Hz); finds the signal in the audio.",
        Out::Text,
        1500.0,
        None,
        14.1065,
        Some("olivia"),
    ),
    row(
        Dec::Contestia,
        "contestia",
        "Contestia",
        "Text",
        "Contestia, the contest version of Olivia.",
        Out::Text,
        1500.0,
        None,
        14.1095,
        Some("contestia"),
    ),
    row(
        Dec::Mfsk,
        "mfsk",
        "MFSK",
        "Text",
        "MFSK16 / MFSK32 keyboard chat.",
        Out::Text,
        1500.0,
        None,
        14.0785,
        Some("mfsk"),
    ),
    row(
        Dec::Thor,
        "thor",
        "THOR",
        "Text",
        "THOR incremental frequency keying.",
        Out::Text,
        1500.0,
        None,
        14.077,
        Some("thor"),
    ),
    row(
        Dec::DominoEx,
        "dominoex",
        "DominoEX",
        "Text",
        "DominoEX incremental frequency keying.",
        Out::Text,
        1500.0,
        None,
        14.0715,
        Some("dominoex"),
    ),
    row(
        Dec::Hell,
        "hell",
        "Hell",
        "Images",
        "Hellschreiber: the text is drawn as a picture of the received pixels.",
        Out::Picture,
        1500.0,
        None,
        14.063,
        Some("hellschreiber"),
    ),
    row(
        Dec::HamDrm,
        "hamdrm",
        "HamDRM",
        "Images",
        "HamDRM / EasyPal pictures and files (a DRM-style OFDM signal in 2.5 kHz).",
        Out::Picture,
        1500.0,
        None,
        14.233,
        Some("hamdrm"),
    ),
    row(
        Dec::FreeDv,
        "freedv",
        "FreeDV",
        "Other",
        "FreeDV digital voice (the speech is played). Needs the Codec2 library, which OnAir does not ship.",
        Out::Status,
        1500.0,
        Some("the Codec2 library (libcodec2)"),
        14.236,
        None,
    ),
    row(
        Dec::Ale,
        "ale",
        "ALE",
        "Data links",
        "Automatic Link Establishment (MIL-STD-188-141): calls, soundings, addresses.",
        Out::Lines,
        1500.0,
        None,
        10.0,
        None,
    ),
    row(
        Dec::Ardop,
        "ardop",
        "ARDOP",
        "Data links",
        "ARDOP frames heard (leader, connect requests, ID frames, data).",
        Out::Status,
        1500.0,
        None,
        7.103,
        Some("ardop"),
    ),
    row(
        Dec::Pactor,
        "pactor",
        "PACTOR",
        "Data links",
        "PACTOR-I (FSK 100 baud) monitor.",
        Out::Status,
        1500.0,
        None,
        14.1,
        None,
    ),
    row(
        Dec::Mt63,
        "mt63",
        "MT63",
        "Text",
        "MT63 (500 / 1000 / 2000 Hz) keyboard chat.",
        Out::Text,
        1500.0,
        None,
        7.0,
        Some("mt63"),
    ),
    row(
        Dec::Fsq,
        "fsq",
        "FSQ",
        "Text",
        "FSQCall directed chat (incremental frequency keying).",
        Out::Text,
        1500.0,
        None,
        7.105,
        Some("fsq"),
    ),
    row(
        Dec::Ifkp,
        "ifkp",
        "IFKP",
        "Text",
        "IFKP incremental frequency keying (33 tones).",
        Out::Text,
        1500.0,
        None,
        7.0,
        None,
    ),
    row(
        Dec::Navtex,
        "navtex",
        "NAVTEX",
        "Other",
        "NAVTEX / SITOR-B maritime safety broadcasts (518, 490, 4209.5 kHz).",
        Out::Lines,
        1700.0,
        None,
        4.2095,
        None,
    ),
    row(
        Dec::Wefax,
        "wefax",
        "Weather fax",
        "Images",
        "HF weather fax (60 / 90 / 120 / 240 lines per minute): the chart builds as it arrives. Tune the carrier 1.9 kHz below the dial.",
        Out::Picture,
        1900.0,
        None,
        7.8781,
        None,
    ),
    row(
        Dec::TimeSig,
        "time",
        "Time",
        "Other",
        "Time signals (WWV, WWVH, BPM, CHU): the minute code.",
        Out::Status,
        0.0,
        None,
        10.0,
        None,
    ),
    DecoderInfo {
        sig_id: "milhf",
        ..row(
            Dec::HfId,
            "hfid",
            "Identify",
            "Other",
            "Waveform identifier for military / government HF (identification only; nothing is decoded).",
            Out::Status,
            1500.0,
            None,
            0.0,
            Some("hf_waveform_id"),
        )
    },
];

pub fn info(d: Dec) -> &'static DecoderInfo {
    &TABLE[d as usize]
}

pub fn all() -> impl Iterator<Item = Dec> {
    TABLE.iter().map(|r| r.id)
}

pub fn from_key(key: &str) -> Option<Dec> {
    TABLE.iter().find(|r| r.key == key).map(|r| r.id)
}

/// The General / Auto hook: the identifier names a signal by mode id and sub-mode id.
pub fn for_signal_id(mode_id: &str, sub_id: &str) -> Option<Dec> {
    for r in &TABLE {
        if !r.sig_id.is_empty()
            && (sub_id == r.sig_id || (sub_id.is_empty() && mode_id == r.sig_id))
        {
            return Some(r.id);
        }
    }
    None
}

/// Per-decoder options, all automatic by default.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Opts {
    /// 0 the decoder's default, +1 upper, -1 lower.
    pub sideband: i32,
    /// < 0: the decoder's default.
    pub pitch_hz: f64,
}

impl Default for Opts {
    fn default() -> Self {
        Opts {
            sideband: 0,
            pitch_hz: -1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plan {
    pub id: Dec,
    pub active: bool,
    pub dial_offset_hz: f64,
    pub mirror: bool,
    pub pitch_hz: f64,
    pub opts: Opts,
}

#[derive(Debug, Clone)]
pub struct Router {
    on: [bool; DEC_COUNT],
    opts: [Opts; DEC_COUNT],
    ch: f64,
    last: Option<Dec>,
    detected: Option<Dec>,
    conf: f32,
    rev: u64,
    moves: u64,
}

impl Default for Router {
    fn default() -> Self {
        Router {
            on: [false; DEC_COUNT],
            opts: [Opts::default(); DEC_COUNT],
            ch: 0.0,
            last: None,
            detected: None,
            conf: 0.0,
            rev: 1,
            moves: 1,
        }
    }
}

impl Router {
    pub fn start(&mut self, d: Dec) -> bool {
        if self.on[d as usize] {
            return false;
        }
        self.on[d as usize] = true;
        self.last = Some(d);
        self.rev += 1;
        self.moves += 1;
        true
    }
    pub fn stop(&mut self, d: Dec) -> bool {
        if !self.on[d as usize] {
            return false;
        }
        self.on[d as usize] = false;
        self.rev += 1;
        self.moves += 1;
        if self.last == Some(d) {
            // the newest still running decoder becomes the one the listening follows (the last in table order)
            self.last = all().filter(|&x| self.on[x as usize]).last();
        }
        true
    }
    pub fn toggle(&mut self, d: Dec) -> bool {
        if self.active(d) {
            self.stop(d);
            false
        } else {
            self.start(d);
            true
        }
    }
    pub fn stop_all(&mut self) {
        let any = self.on.iter().any(|&b| b);
        self.on = [false; DEC_COUNT];
        self.last = None;
        if any {
            self.rev += 1;
            self.moves += 1;
        }
    }
    pub fn active(&self, d: Dec) -> bool {
        self.on[d as usize]
    }
    pub fn count(&self) -> usize {
        self.on.iter().filter(|&&b| b).count()
    }
    /// In table order.
    pub fn running(&self) -> Vec<Dec> {
        all().filter(|&d| self.on[d as usize]).collect()
    }
    /// The channel being listened to, as an offset from the input's 0 Hz. A retune is this call.
    pub fn set_channel(&mut self, hz: f64) {
        if hz == self.ch || !hz.is_finite() {
            return;
        }
        self.ch = hz;
        self.moves += 1;
    }
    pub fn channel(&self) -> f64 {
        self.ch
    }
    pub fn set_opts(&mut self, d: Dec, o: Opts) {
        if o == self.opts[d as usize] {
            return;
        }
        self.opts[d as usize] = o;
        self.rev += 1;
        self.moves += 1;
    }
    pub fn opts(&self, d: Dec) -> Opts {
        self.opts[d as usize]
    }
    pub fn effective_sideband(&self, d: Dec) -> i32 {
        match self.opts[d as usize].sideband {
            s if s < 0 => -1,
            s if s > 0 => 1,
            _ => info(d).sideband,
        }
    }
    pub fn effective_pitch(&self, d: Dec) -> f64 {
        let p = self.opts[d as usize].pitch_hz;
        if p >= 0.0 { p } else { info(d).pitch_hz }
    }
    pub fn plan(&self, d: Dec) -> Plan {
        let pitch = self.effective_pitch(d);
        let mirror = self.effective_sideband(d) < 0;
        Plan {
            id: d,
            active: self.on[d as usize],
            dial_offset_hz: (if mirror { -self.ch } else { self.ch }) - pitch,
            mirror,
            pitch_hz: pitch,
            opts: self.opts[d as usize],
        }
    }
    pub fn plans(&self) -> Vec<Plan> {
        self.running().into_iter().map(|d| self.plan(d)).collect()
    }
    /// The listening audio follows the newest decoder: for an upper (lower) sideband demodulator the channel goes
    /// pitch below (above) the signal, so the signal is heard at the pitch. 0 with no decoder or no sideband demod.
    pub fn audio_shift_hz(&self, usb: bool, lsb: bool) -> f64 {
        let Some(d) = self.last else { return 0.0 };
        if !usb && !lsb {
            return 0.0;
        }
        let p = self.effective_pitch(d);
        if usb { -p } else { p }
    }
    pub fn wanted_sideband(&self) -> i32 {
        self.last.map(|d| self.effective_sideband(d)).unwrap_or(0)
    }
    pub fn set_detected(&mut self, d: Option<Dec>, conf: f32) {
        self.detected = d;
        self.conf = if d.is_some() { conf } else { 0.0 };
    }
    pub fn detected(&self) -> Option<Dec> {
        self.detected
    }
    pub fn detected_confidence(&self) -> f32 {
        self.conf
    }
    pub fn revision(&self) -> u64 {
        self.rev
    }
    pub fn moves(&self) -> u64 {
        self.moves
    }
}

/// The new characters of a decoder's text since the last time (the window of kept text slides).
pub fn text_delta(prev: &str, cur: &str) -> String {
    if let Some(rest) = cur.strip_prefix(prev) {
        return rest.to_string();
    }
    if prev.is_empty() {
        return cur.to_string();
    }
    let max_k = prev.len().min(cur.len());
    let mut k = max_k;
    while k >= 8 {
        if prev.is_char_boundary(prev.len() - k)
            && cur.is_char_boundary(k)
            && prev.as_bytes()[prev.len() - k..] == cur.as_bytes()[..k]
        {
            return cur[k..].to_string();
        }
        k -= 1;
    }
    if cur == prev {
        String::new()
    } else {
        cur.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table() {
        for (i, r) in TABLE.iter().enumerate() {
            assert_eq!(r.id as usize, i);
            assert!(!r.key.is_empty() && !r.name.is_empty() && !r.blurb.is_empty());
            assert_eq!(from_key(r.key), Some(r.id));
            for s in &TABLE[i + 1..] {
                assert_ne!(r.key, s.key);
            }
        }
        assert_eq!(from_key("nope"), None);
        assert!(info(Dec::FreeDv).needs.is_some() && info(Dec::Rtty).needs.is_none());
    }

    #[test]
    fn router() {
        let mut r = Router::default();
        r.set_channel(-20000.0 + 51360.0);
        assert!(r.count() == 0 && r.plans().is_empty());
        let rev0 = r.revision();
        assert!(r.start(Dec::Rtty) && !r.start(Dec::Rtty));
        assert_ne!(r.revision(), rev0);
        let p = r.plan(Dec::Rtty);
        assert!(
            p.active && !p.mirror && p.pitch_hz == 1500.0 && p.dial_offset_hz == 31360.0 - 1500.0
        );
        assert!(r.start(Dec::Cw));
        assert_eq!(r.plan(Dec::Cw).dial_offset_hz, 31360.0);
        assert_eq!(r.running(), vec![Dec::Rtty, Dec::Cw]);
        let (rev1, mv1) = (r.revision(), r.moves());
        r.set_channel(-20000.0 + 51360.0 + 1000.0);
        assert!(r.revision() == rev1 && r.moves() != mv1);
        assert_eq!(r.plan(Dec::Rtty).dial_offset_hz, 32360.0 - 1500.0);
        assert_eq!(r.plan(Dec::Cw).dial_offset_hz, 32360.0);
        let mv2 = r.moves();
        r.set_channel(32360.0);
        assert_eq!(r.moves(), mv2);
        r.set_channel(-480_000.0);
        assert_eq!(r.plan(Dec::Rtty).dial_offset_hz, -481_500.0);
        assert!(r.stop(Dec::Rtty) && !r.stop(Dec::Rtty));
        assert!(!r.active(Dec::Rtty) && r.active(Dec::Cw) && !r.plan(Dec::Rtty).active);
        assert!(r.toggle(Dec::Rtty) && !r.toggle(Dec::Rtty));
        r.start(Dec::Rtty);
        r.stop_all();
        assert_eq!(r.count(), 0);
        let rev2 = r.revision();
        r.stop_all();
        assert_eq!(r.revision(), rev2);
        // a lower sideband decoder: mirrored capture and dial
        r.set_channel(40000.0);
        r.set_opts(
            Dec::Psk,
            Opts {
                sideband: -1,
                pitch_hz: -1.0,
            },
        );
        r.start(Dec::Psk);
        let p = r.plan(Dec::Psk);
        assert!(p.mirror && p.dial_offset_hz == -41_500.0);
        assert!(r.effective_sideband(Dec::Psk) == -1 && r.effective_sideband(Dec::Rtty) == 1);
        r.set_opts(
            Dec::Psk,
            Opts {
                sideband: 0,
                pitch_hz: 1000.0,
            },
        );
        let p = r.plan(Dec::Psk);
        assert!(!p.mirror && p.dial_offset_hz == 39_000.0);
        r.set_opts(
            Dec::Psk,
            Opts {
                sideband: -1,
                pitch_hz: -1.0,
            },
        );
        for ch in [-300000.0, -1234.5, 0.0, 777.0, 250000.0] {
            r.set_channel(ch);
            let p = r.plan(Dec::Psk);
            assert!((p.dial_offset_hz + p.pitch_hz + ch).abs() < 1e-9);
            let u = r.plan(Dec::Rtty);
            assert!((u.dial_offset_hz + u.pitch_hz - ch).abs() < 1e-9);
        }
        // the listening follows the newest decoder
        let mut a = Router::default();
        assert!(a.audio_shift_hz(true, false) == 0.0 && a.wanted_sideband() == 0);
        a.start(Dec::Rtty);
        assert!(
            a.audio_shift_hz(true, false) == -1500.0 && a.audio_shift_hz(false, true) == 1500.0
        );
        assert_eq!(a.audio_shift_hz(false, false), 0.0);
        a.start(Dec::Cw);
        assert_eq!(a.audio_shift_hz(true, false), 0.0);
        a.stop(Dec::Cw);
        assert!(a.audio_shift_hz(true, false) == -1500.0 && a.wanted_sideband() == 1);
        // the identifier hook
        assert_eq!(for_signal_id("hfdig", "rtty"), Some(Dec::Rtty));
        assert_eq!(for_signal_id("psk", ""), Some(Dec::Psk));
        assert_eq!(for_signal_id("hfdig", "ft8"), Some(Dec::Ft8));
        assert_eq!(for_signal_id("milhf", ""), Some(Dec::HfId));
        assert_eq!(for_signal_id("dmr", ""), None);
        assert_eq!(for_signal_id("", ""), None);
        a.set_detected(Some(Dec::Psk), 0.8);
        assert!(
            a.detected() == Some(Dec::Psk) && a.detected_confidence() > 0.79 && !a.active(Dec::Psk)
        );
        // every decoder can run at once with a finite plan
        let mut all_r = Router::default();
        all_r.set_channel(12345.6);
        for d in all() {
            assert!(all_r.start(d));
        }
        assert_eq!(all_r.count(), DEC_COUNT);
        assert!(
            all_r
                .plans()
                .iter()
                .all(|p| p.dial_offset_hz.is_finite() && p.active)
        );
    }

    #[test]
    fn delta() {
        assert_eq!(text_delta("", "HELLO"), "HELLO");
        assert_eq!(text_delta("HELLO", "HELLO WORLD"), " WORLD");
        assert_eq!(text_delta("HELLO WORLD", "HELLO WORLD"), "");
        assert_eq!(
            text_delta("0123456789ABCDEFGHIJ", "56789ABCDEFGHIJKLM"),
            "KLM"
        );
        assert_eq!(text_delta("abc", "xyz123"), "xyz123");
        assert_eq!(text_delta("ééééééééé", "éé€"), "éé€");
    }
}

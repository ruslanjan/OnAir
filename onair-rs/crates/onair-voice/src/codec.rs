// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The registry of voice codecs (port of the C++ `codec/codec_registry` and
//! `speech_codec`): every codec OnAir knows, whether it is open or
//! patented, and the decoders the app has registered. OnAir ships no
//! patented codec. A receiver asks [`CodecRegistry::decoder`] for a new
//! decoder (one per slot or speaker) and gets None when none is installed.
//!
//! The C++ app loads user plug-ins as shared libraries. Loading a shared
//! library needs `unsafe` code, so this port does not do it: a decoder is
//! registered as a Rust factory, for example [`ProcessCodec`], which runs a
//! user-installed program that reads coded frames on its standard input
//! and writes 16-bit PCM on its standard output.

use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::{Arc, Mutex};

/// Open, patented or not supported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodecKind {
    Open,
    Patented,
    Unsupported,
}

/// One codec of the table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CodecInfo {
    /// Plug-in id ("ambe2"); "" for a codec that needs none.
    pub id: &'static str,
    pub name: &'static str,
    pub kind: CodecKind,
    /// The modes that use it.
    pub modes: &'static str,
    /// What the user must do, or why it is not supported.
    pub note: &'static str,
}

/// Every voice codec OnAir knows.
pub const CODECS: &[CodecInfo] = &[
    CodecInfo {
        id: "ambe2",
        name: "AMBE+2 (3600x2450)",
        kind: CodecKind::Patented,
        modes: "DMR, NXDN, dPMR, P25 phase 2",
        note: "a decoder the user installs (onair-codec-ambe2)",
    },
    CodecInfo {
        id: "ambe",
        name: "AMBE (3600x2400)",
        kind: CodecKind::Patented,
        modes: "D-STAR",
        note: "a decoder the user installs (onair-codec-ambe)",
    },
    CodecInfo {
        id: "aeroambe",
        name: "AMBE 4800x3600 (Inmarsat Aero)",
        kind: CodecKind::Patented,
        modes: "Inmarsat Aero C channel voice",
        note: "a decoder the user installs (onair-codec-aeroambe)",
    },
    CodecInfo {
        id: "imbe",
        name: "IMBE (7200x4400)",
        kind: CodecKind::Patented,
        modes: "P25 phase 1, ProVoice / EDACS",
        note: "a decoder the user installs (onair-codec-imbe)",
    },
    CodecInfo {
        id: "ysf",
        name: "AMBE+2 (Yaesu)",
        kind: CodecKind::Patented,
        modes: "Yaesu System Fusion (C4FM)",
        note: "a decoder the user installs (onair-codec-ysf)",
    },
    CodecInfo {
        id: "iridium",
        name: "AMBE-family (Iridium)",
        kind: CodecKind::Patented,
        modes: "Iridium voice",
        note: "a decoder the user installs (onair-codec-iridium); gets the 39 byte voice field of each frame",
    },
    CodecInfo {
        id: "tetra",
        name: "TETRA ACELP",
        kind: CodecKind::Patented,
        modes: "TETRA",
        note: "a decoder the user installs (onair-codec-tetra; unencrypted calls only)",
    },
    CodecInfo {
        id: "tetrapol",
        name: "TETRAPOL RP-CELP",
        kind: CodecKind::Patented,
        modes: "TETRAPOL",
        note: "a decoder the user installs (onair-codec-tetrapol; clear calls only)",
    },
    CodecInfo {
        id: "",
        name: "Codec 2",
        kind: CodecKind::Open,
        modes: "M17, FreeDV 700D / 700E / 1600",
        note: "open codec (not yet in the Rust port)",
    },
    CodecInfo {
        id: "",
        name: "KA codecs",
        kind: CodecKind::Open,
        modes: "KAAL, KAPP, KAFT, KAVB, KAIT, KAWS",
        note: "built in",
    },
    CodecInfo {
        id: "",
        name: "DECT and satellite voice",
        kind: CodecKind::Unsupported,
        modes: "DECT, other satellite voice",
        note: "no voice decoder in OnAir (signalling and data only)",
    },
];

/// The codec with this plug-in id.
pub fn find_codec(id: &str) -> Option<&'static CodecInfo> {
    if id.is_empty() {
        return None;
    }
    CODECS.iter().find(|c| c.id == id)
}

/// The size of one coded frame for ids with a fixed frame (0 for others).
///
/// * ambe2, ambe, aeroambe: 12 bytes = the four code words C0..C3 (24 bits
///   each), row by row, most significant bit first;
/// * imbe: 23 bytes = the eight code words c0..c7 (23 bits each);
/// * iridium: the 39 byte voice field;
/// * tetrapol: 16 bytes = the 120 RP-CELP bits, then a flag byte.
pub fn frame_bytes(id: &str) -> usize {
    match id {
        "ambe2" | "ambe" | "aeroambe" => 12,
        "imbe" => 23,
        "iridium" => 39,
        "tetrapol" => 16,
        _ => 0,
    }
}

/// Packs code words (bits, one per byte, row by row) into bytes, most
/// significant bit first.
pub fn pack_code_words(bits: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; bits.len().div_ceil(8)];
    for (i, &b) in bits.iter().enumerate() {
        if b & 1 != 0 {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
    out
}

/// What a voice mode uses: one decoder, one coded frame at a time.
pub trait SpeechCodec: Send {
    /// PCM sample rate, Hz.
    fn sample_rate(&self) -> u32;
    /// One coded frame in, PCM out. Empty when the frame could not be decoded.
    fn decode(&mut self, coded: &[u8]) -> Vec<i16>;
}

/// Makes a new decoder.
pub type DecoderFactory = Arc<dyn Fn() -> Option<Box<dyn SpeechCodec>> + Send + Sync>;

/// The state of a codec's decoder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CodecStatus {
    Ready,
    /// No decoder installed.
    NotInstalled,
    /// Installed, but the user has not accepted the legal notice.
    NoticeRequired,
    /// Installed, but it did not start.
    LoadFailed(String),
}

/// The legal notice the user accepts once per codec.
pub const CODEC_NOTICE: &str = "This voice codec may be covered by patents or other rights in your country. \
OnAir does not include it. Use a codec only where you are allowed to, and only to listen to transmissions \
you may lawfully receive. Encrypted calls are never decoded.";

/// The file name a codec program has for this id ("onair-codec-ambe2", with
/// ".exe" on Windows).
pub fn codec_program_name(id: &str) -> String {
    format!("onair-codec-{id}{}", std::env::consts::EXE_SUFFIX)
}

/// Looks for the codec program of `id` in the folders, in order.
pub fn find_codec_program(id: &str, folders: &[PathBuf]) -> Option<PathBuf> {
    let name = codec_program_name(id);
    folders.iter().map(|f| f.join(&name)).find(|p| p.is_file())
}

/// The registered decoders. Cheap to clone (shared).
#[derive(Clone, Default)]
pub struct CodecRegistry {
    slots: Arc<Mutex<BTreeMap<String, (DecoderFactory, String)>>>,
}

impl CodecRegistry {
    pub fn new() -> CodecRegistry {
        CodecRegistry::default()
    }

    /// Registers a factory for `id` (`source`: where it came from, for the
    /// status line); None removes it.
    pub fn set(&self, id: &str, f: Option<DecoderFactory>, source: &str) {
        let mut g = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        match f {
            Some(f) => {
                g.insert(id.to_owned(), (f, source.to_owned()));
            }
            None => {
                g.remove(id);
            }
        }
    }

    /// Where the decoder of `id` came from, when one is registered.
    pub fn loaded(&self, id: &str) -> Option<String> {
        self.slots
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(id)
            .map(|s| s.1.clone())
    }

    /// A new decoder for `id`, or None.
    pub fn decoder(&self, id: &str) -> Option<Box<dyn SpeechCodec>> {
        let f = self
            .slots
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(id)
            .map(|s| s.0.clone())?;
        f()
    }

    /// The status line of the install helper.
    pub fn status_line(&self, id: &str, folder: &Path) -> String {
        match self.loaded(id) {
            Some(p) => format!("Codec decoder loaded: {p}"),
            None => format!(
                "Codec decoder not found. OnAir looks for {} in {}.",
                codec_program_name(id),
                folder.display()
            ),
        }
    }

    /// Registers every patented codec whose program is in `folders` and
    /// whose notice the user accepted. Returns each codec's status.
    pub fn register_programs(
        &self,
        folders: &[PathBuf],
        accepted: &dyn Fn(&str) -> bool,
    ) -> Vec<(String, CodecStatus)> {
        let mut out = Vec::new();
        for c in CODECS
            .iter()
            .filter(|c| c.kind == CodecKind::Patented && !c.id.is_empty())
        {
            let st = match find_codec_program(c.id, folders) {
                None => CodecStatus::NotInstalled,
                Some(_) if !accepted(c.id) => CodecStatus::NoticeRequired,
                Some(p) => match ProcessCodec::start(&p) {
                    Err(e) => CodecStatus::LoadFailed(e),
                    Ok(_) => {
                        let p2 = p.clone();
                        let f: DecoderFactory = Arc::new(move || {
                            ProcessCodec::start(&p2)
                                .ok()
                                .map(|c| Box::new(c) as Box<dyn SpeechCodec>)
                        });
                        self.set(c.id, Some(f), &p.to_string_lossy());
                        CodecStatus::Ready
                    }
                },
            };
            out.push((c.id.to_owned(), st));
        }
        out
    }
}

/// A codec in another program. The protocol on its pipes:
/// * at start the program writes its sample rate as 4 bytes (u32 LE);
/// * for each frame OnAir writes a 2-byte length (u16 LE) and the coded
///   bytes; the program answers with a 2-byte sample count (u16 LE) and
///   the samples (i16 LE). A count of 0 means the frame was not decoded.
///
/// A program that exits or writes rubbish ends the codec: `decode` then
/// gives empty frames.
pub struct ProcessCodec {
    child: Child,
    stdin: ChildStdin,
    stdout: ChildStdout,
    rate: u32,
    dead: bool,
}

impl ProcessCodec {
    pub fn start(program: &Path) -> Result<ProcessCodec, String> {
        let mut child = Command::new(program)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("cannot start {}: {e}", program.display()))?;
        let (Some(stdin), Some(mut stdout)) = (child.stdin.take(), child.stdout.take()) else {
            let _ = child.kill();
            return Err("no pipes".into());
        };
        let mut b = [0u8; 4];
        if let Err(e) = stdout.read_exact(&mut b) {
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!(
                "{} did not say its sample rate: {e}",
                program.display()
            ));
        }
        let rate = u32::from_le_bytes(b);
        if !(4000..=192_000).contains(&rate) {
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!(
                "{} gave a bad sample rate {rate}",
                program.display()
            ));
        }
        Ok(ProcessCodec {
            child,
            stdin,
            stdout,
            rate,
            dead: false,
        })
    }

    fn exchange(&mut self, coded: &[u8]) -> std::io::Result<Vec<i16>> {
        let n = u16::try_from(coded.len()).map_err(|_| std::io::Error::other("frame too long"))?;
        self.stdin.write_all(&n.to_le_bytes())?;
        self.stdin.write_all(coded)?;
        self.stdin.flush()?;
        let mut b = [0u8; 2];
        self.stdout.read_exact(&mut b)?;
        let m = usize::from(u16::from_le_bytes(b));
        let mut raw = vec![0u8; 2 * m];
        self.stdout.read_exact(&mut raw)?;
        Ok(raw
            .chunks_exact(2)
            .map(|c| i16::from_le_bytes([c[0], c[1]]))
            .collect())
    }
}

impl SpeechCodec for ProcessCodec {
    fn sample_rate(&self) -> u32 {
        self.rate
    }
    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        if self.dead {
            return Vec::new();
        }
        match self.exchange(coded) {
            Ok(v) => v,
            Err(_) => {
                self.dead = true;
                let _ = self.child.kill();
                Vec::new()
            }
        }
    }
}

impl Drop for ProcessCodec {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake;
    impl SpeechCodec for Fake {
        fn sample_rate(&self) -> u32 {
            8000
        }
        fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
            vec![i16::from(coded.first().copied().unwrap_or(0)); 160]
        }
    }

    #[test]
    fn table() {
        assert_eq!(find_codec("ambe2").unwrap().kind, CodecKind::Patented);
        assert!(find_codec("").is_none() && find_codec("x").is_none());
        assert_eq!(frame_bytes("imbe"), 23);
        assert_eq!(frame_bytes("x"), 0);
        // 72 bits of AMBE code words give 9 bytes, MSB first
        let mut bits = vec![0u8; 72];
        bits[0] = 1;
        bits[71] = 1;
        let p = pack_code_words(&bits);
        assert_eq!((p.len(), p[0], p[8]), (9, 0x80, 0x01));
    }

    #[test]
    fn registry() {
        let r = CodecRegistry::new();
        assert!(r.decoder("ambe2").is_none());
        r.set(
            "ambe2",
            Some(Arc::new(|| Some(Box::new(Fake) as Box<dyn SpeechCodec>))),
            "test",
        );
        let mut d = r.decoder("ambe2").unwrap();
        assert_eq!(d.decode(&[7]).len(), 160);
        assert!(r.status_line("ambe2", Path::new("/x")).contains("test"));
        r.set("ambe2", None, "");
        assert!(
            r.status_line("ambe2", Path::new("/x"))
                .contains("onair-codec-ambe2")
        );
        let st = r.register_programs(&[PathBuf::from("/nonexistent")], &|_| true);
        assert!(st.iter().all(|(_, s)| *s == CodecStatus::NotInstalled));
    }

    #[cfg(unix)]
    #[test]
    fn a_codec_program() {
        // A shell codec: says 8000 Hz, then answers every frame with 2 samples of 0x0101.
        let dir = std::env::temp_dir().join(format!("onair-codec-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(codec_program_name("ambe2"));
        std::fs::write(
            &p,
            "#!/bin/sh\nprintf '\\100\\037\\000\\000'\nwhile dd bs=1 count=14 status=none of=/dev/null; do printf '\\002\\000\\001\\001\\001\\001'; done\n",
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755)).unwrap();
        let r = CodecRegistry::new();
        let st = r.register_programs(std::slice::from_ref(&dir), &|id| id == "ambe2");
        assert!(st.contains(&("ambe2".into(), CodecStatus::Ready)), "{st:?}");
        assert!(st.contains(&("imbe".into(), CodecStatus::NotInstalled)));
        let mut d = r.decoder("ambe2").unwrap();
        assert_eq!(d.sample_rate(), 8000);
        assert_eq!(d.decode(&[0; 12]), vec![0x0101, 0x0101]);
        let st = r.register_programs(std::slice::from_ref(&dir), &|_| false);
        assert!(st.contains(&("ambe2".into(), CodecStatus::NoticeRequired)));
        std::fs::remove_dir_all(dir).ok();
    }
}

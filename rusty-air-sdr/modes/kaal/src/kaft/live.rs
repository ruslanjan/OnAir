// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAFT receiver for the engine, after `core/src/kaft/kaft_live.cpp`: frames from the frame receiver, OPEN starts a session, data blocks
//! fill the file, FINISH checks that every byte came and that the hash matches, then the file is reported (and saved when a folder is set).
//! It only listens: no ACK is sent, so the sender's passes are what fills the gaps.

use super::ID;
use super::frame::{self, FrameType, PROFILES};
use super::rx::{FrameRx, INPUT_RATE, RxFrame};
use super::session::{self, Hash32, OpenMsg, RangeSet};
use num_complex::Complex32;
use rusty_air_sdr_core::{
    Decode, Error, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use std::path::{Path, PathBuf};

/// Largest file held in memory.
pub const MAX_FILE: u64 = 64 << 20;
const MAX_FILES: usize = 32;
const TIMEOUT_S: f64 = 5.0;
const WIDTH_NAMES: [&str; 4] = ["all", "1 MHz", "500 kHz", "200 kHz"];

struct Sess {
    key: (String, u64, Hash32),
    open: OpenMsg,
    buf: Vec<u8>,
    have: RangeSet,
}

pub struct KaftRx {
    rx: FrameRx,
    width_sel: usize,
    samples: u64,
    frames: Vec<RxFrame>,
    sess: Option<Sess>,
    done_key: Option<(String, u64, Hash32)>,
    ignoring: bool,
    folder: String,
    files: Vec<(String, u64, String)>,
    status: RxStatus,
    last_frame: f64,
    n_ctrl: u64,
    n_data: u64,
    blocks_ok: u64,
    blocks_bad: u64,
}

impl Default for KaftRx {
    fn default() -> Self {
        Self::new()
    }
}

fn unique_path(dir: &Path, name: &str) -> Option<PathBuf> {
    let p = dir.join(name);
    if !p.exists() {
        return Some(p);
    }
    let (stem, ext) = match name.rfind('.') {
        Some(d) if d > 0 => (&name[..d], &name[d..]),
        _ => (name, ""),
    };
    (1..10000)
        .map(|i| dir.join(format!("{stem} ({i}){ext}")))
        .find(|p| !p.exists())
}

fn preview(d: &[u8]) -> Option<String> {
    let s = std::str::from_utf8(&d[..d.len().min(400)]).ok()?;
    s.chars()
        .all(|c| !c.is_control() || c == '\n' || c == '\t' || c == '\r')
        .then(|| s.to_string())
}

impl KaftRx {
    pub fn new() -> Self {
        Self::with_width(0)
    }

    /// `sel`: 0 all widths, 1 + width index for one.
    fn with_width(sel: usize) -> Self {
        KaftRx {
            rx: FrameRx::new(sel.checked_sub(1)),
            width_sel: sel,
            samples: 0,
            frames: Vec::new(),
            sess: None,
            done_key: None,
            ignoring: false,
            folder: String::new(),
            files: Vec::new(),
            status: RxStatus::default(),
            last_frame: -1e9,
            n_ctrl: 0,
            n_data: 0,
            blocks_ok: 0,
            blocks_bad: 0,
        }
    }

    fn now(&self) -> f64 {
        self.samples as f64 / INPUT_RATE
    }

    fn on_frame(&mut self, f: &RxFrame, out: &mut RxOutput) {
        self.last_frame = self.now();
        self.status.snr_db = Some(f.esn0_db);
        match f.header.kind {
            FrameType::Ctrl => {
                self.n_ctrl += 1;
                if let Some(m) = session::msg_from_blocks(&f.blocks) {
                    self.on_ctrl(&m, f, out);
                }
            }
            FrameType::Data => {
                self.n_data += 1;
                let ok = f.blocks_ok() as u64;
                self.blocks_ok += ok;
                self.blocks_bad += f.blocks.len() as u64 - ok;
                if self.ignoring {
                    return;
                }
                let Some(s) = self.sess.as_mut() else { return };
                if s.open.session != f.header.session {
                    return;
                }
                for b in f.blocks.iter().flatten() {
                    let Some((off, data)) = frame::unpack_data_block(b) else {
                        continue;
                    };
                    let (a, e) = (u64::from(off), u64::from(off) + data.len() as u64);
                    if data.is_empty() || e > s.buf.len() as u64 {
                        continue;
                    }
                    s.buf[a as usize..e as usize].copy_from_slice(data);
                    s.have.add(a, e);
                }
            }
            _ => {}
        }
    }

    fn on_ctrl(&mut self, m: &[u8], f: &RxFrame, out: &mut RxOutput) {
        match m.first().copied() {
            Some(session::MSG_OPEN) => {
                let Some(o) = session::decode_open(m) else {
                    return;
                };
                let key = (o.file_name.clone(), o.payload_size, o.hash);
                if self.done_key.as_ref() == Some(&key) {
                    self.ignoring = true;
                    return;
                }
                self.ignoring = false;
                if self
                    .sess
                    .as_ref()
                    .is_some_and(|s| s.key == key && s.open.session == o.session)
                {
                    return;
                }
                if o.payload_size == 0
                    || o.payload_size > MAX_FILE
                    || o.compression != 0
                    || o.hash_code > 1
                {
                    log::info!(
                        "KAFT session {} refused ({} bytes)",
                        o.session,
                        o.payload_size
                    );
                    self.sess = None;
                    return;
                }
                log::info!(
                    "KAFT session {}: {}, {} bytes",
                    o.session,
                    session::safe_name(&o.file_name),
                    o.payload_size
                );
                self.sess = Some(Sess {
                    key,
                    buf: vec![0; o.payload_size as usize],
                    have: RangeSet::default(),
                    open: o,
                });
            }
            Some(session::MSG_ABORT) => {
                if let Some(id) = session::decode_abort(m)
                    && self.sess.as_ref().is_some_and(|s| s.open.session == id)
                {
                    self.sess = None;
                }
            }
            Some(session::MSG_FINISH) => {
                if self.ignoring {
                    return;
                }
                let Some(fin) = session::decode_finish(m) else {
                    return;
                };
                let Some(s) = self.sess.as_ref() else { return };
                if s.open.session != fin.session
                    || fin.payload_size != s.buf.len() as u64
                    || !s.have.covers(0, fin.payload_size)
                {
                    return;
                }
                if session::hash_bytes(s.open.hash_code, &s.buf) != fin.hash
                    || fin.hash != s.open.hash
                {
                    log::info!("KAFT session {}: hash mismatch", fin.session);
                    self.sess = None;
                    return;
                }
                if let Some(s) = self.sess.take() {
                    self.deliver(s, f, out);
                }
            }
            _ => {}
        }
    }

    fn deliver(&mut self, s: Sess, f: &RxFrame, out: &mut RxOutput) {
        let name = session::safe_name(&s.open.file_name);
        let note = self.save(&name, &s.buf);
        let mut d = Decode::new(
            ID,
            format!(
                "{} {} ({} bytes), {}",
                s.open.call_tx,
                name,
                s.buf.len(),
                note
            ),
        )
        .field("callsign", s.open.call_tx.clone())
        .field("file", name.clone())
        .field("bytes", s.buf.len().to_string())
        .field("session", s.open.session.to_string())
        .field("width", frame::WIDTHS[f.header.width.min(2)].name)
        .field(
            "profile",
            PROFILES[usize::from(s.open.start_profile).min(PROFILES.len() - 1)].name,
        )
        .field(
            "hash",
            if s.open.hash_code == 1 {
                "SHA-256 ok"
            } else {
                "BLAKE2s ok"
            },
        )
        .field("saved", note.clone());
        if let Some(t) = preview(&s.buf) {
            d = d.field("text", t.clone());
            out.text.push(TextOut {
                channel: "kaft".into(),
                text: format!("{name}:\n{t}"),
            });
        }
        out.decodes.push(d);
        self.status.decodes += 1;
        self.done_key = Some(s.key);
        self.files.insert(0, (name, s.buf.len() as u64, note));
        self.files.truncate(MAX_FILES);
        self.table(out);
    }

    fn save(&self, name: &str, data: &[u8]) -> String {
        if self.folder.is_empty() {
            return "not saved (no folder)".into();
        }
        let dir = Path::new(&self.folder);
        if std::fs::create_dir_all(dir).is_err() {
            return "could not create the folder".into();
        }
        let Some(p) = unique_path(dir, name) else {
            return "no free file name".into();
        };
        match std::fs::write(&p, data) {
            Ok(()) => format!("saved to {}", p.display()),
            Err(_) => {
                let _ = std::fs::remove_file(&p);
                format!("could not write {}", p.display())
            }
        }
    }

    fn table(&self, out: &mut RxOutput) {
        let rows = self
            .files
            .iter()
            .map(|(n, b, s)| vec![n.clone(), b.to_string(), s.clone()])
            .collect();
        out.tables.push(TableOut {
            key: "kaft_files".into(),
            title: "KAFT files".into(),
            columns: vec!["File".into(), "Bytes".into(), "Note".into()],
            rows,
        });
    }
}

impl Receiver for KaftRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p: f32 = iq.iter().map(|v| v.norm_sqr()).sum::<f32>() / iq.len() as f32;
        if p.is_finite() {
            self.status.level_db = 10.0 * p.max(1e-12).log10();
        }
        self.samples += iq.len() as u64;
        let mut frames = std::mem::take(&mut self.frames);
        self.rx.push(iq, &mut frames);
        for f in frames.drain(..) {
            self.on_frame(&f, out);
        }
        self.frames = frames;
        self.status.locked = self.now() - self.last_frame <= TIMEOUT_S;
        self.status.text = match &self.sess {
            Some(s) => format!(
                "{} {}: {} of {} bytes; frames {} ctrl, {} data; blocks {} ok, {} bad",
                s.open.call_tx,
                session::safe_name(&s.open.file_name),
                s.have.total(),
                s.buf.len(),
                self.n_ctrl,
                self.n_data,
                self.blocks_ok,
                self.blocks_bad
            ),
            None => format!(
                "frames {} ctrl, {} data; blocks {} ok, {} bad",
                self.n_ctrl, self.n_data, self.blocks_ok, self.blocks_bad
            ),
        };
    }

    fn status(&self) -> RxStatus {
        self.status.clone()
    }

    fn reset(&mut self) {
        let (d, folder, files) = (
            self.status.decodes,
            std::mem::take(&mut self.folder),
            std::mem::take(&mut self.files),
        );
        *self = KaftRx::with_width(self.width_sel);
        self.status.decodes = d;
        self.folder = folder;
        self.files = files;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::new(
                "width",
                "Width",
                WIDTH_NAMES[self.width_sel],
                ParamKind::Choice(WIDTH_NAMES.iter().map(|s| s.to_string()).collect()),
            ),
            Param::new("folder", "Save folder", &self.folder, ParamKind::Text),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "width" => {
                let Some(i) = WIDTH_NAMES.iter().position(|n| *n == value) else {
                    return Err(Error::Unsupported(format!("no width \"{value}\"")));
                };
                if i != self.width_sel {
                    self.width_sel = i;
                    self.reset();
                }
                Ok(())
            }
            "folder" => {
                self.folder = value.trim().to_string();
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

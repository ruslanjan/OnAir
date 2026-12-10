// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Speech models (port of the C++ `transcribe/models`): whisper.cpp "ggml"
//! files. The program has none: the user downloads one with a click, from
//! the official model repository (huggingface.co/ggerganov/whisper.cpp, MIT)
//! with its SHA-256 checked, or puts a file in the models folder. The
//! download asks for that one file and sends nothing else.

use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// One model of the catalogue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpeechModel {
    /// "tiny.en"
    pub id: &'static str,
    /// "ggml-tiny.en.bin"
    pub file: &'static str,
    /// The exact size of the file.
    pub bytes: u64,
    /// Of the file, lower case hex.
    pub sha256: &'static str,
    pub multilingual: bool,
    /// The size for the words on the button.
    pub mib: u32,
}

const BASE: &str = "https://huggingface.co/ggerganov/whisper.cpp/resolve/main/";

const fn model(
    id: &'static str,
    file: &'static str,
    bytes: u64,
    sha256: &'static str,
    multilingual: bool,
    mib: u32,
) -> SpeechModel {
    SpeechModel {
        id,
        file,
        bytes,
        sha256,
        multilingual,
        mib,
    }
}

/// The catalogue (the sizes and digests of the C++ list, which come from
/// the file list of the model repository).
pub const SPEECH_MODELS: [SpeechModel; 6] = [
    model(
        "tiny.en",
        "ggml-tiny.en.bin",
        77_704_715,
        "921e4cf8686fdd993dcd081a5da5b6c365bfde1162e72b08d75ac75289920b1f",
        false,
        75,
    ),
    model(
        "base.en",
        "ggml-base.en.bin",
        147_964_211,
        "a03779c86df3323075f5e796cb2ce5029f00ec8869eee3fdfb897afe36c6d002",
        false,
        142,
    ),
    model(
        "small.en",
        "ggml-small.en.bin",
        487_614_201,
        "c6138d6d58ecc8322097e0f987c32f1be8bb0a18532a3f88f734d1bbf9c41e5d",
        false,
        466,
    ),
    model(
        "tiny",
        "ggml-tiny.bin",
        77_691_713,
        "be07e048e1e599ad46341c8d2a135645097a538221678b7acdd1b1919c6e1b21",
        true,
        75,
    ),
    model(
        "base",
        "ggml-base.bin",
        147_951_465,
        "60ed5bc3dd14eea856493d334349b405782ddcaf0028d4b5df4088345fba2efe",
        true,
        142,
    ),
    model(
        "small",
        "ggml-small.bin",
        487_601_967,
        "1be3a9b2063867b937e64e2ec7483364a79917e157fa98c5d94b5c1fffea987b",
        true,
        466,
    ),
];

pub fn find_speech_model(id: &str) -> Option<&'static SpeechModel> {
    SPEECH_MODELS.iter().find(|m| m.id == id)
}

impl SpeechModel {
    pub fn url(&self) -> String {
        format!("{BASE}{}", self.file)
    }

    pub fn path(&self, dir: &Path) -> PathBuf {
        dir.join(self.file)
    }

    /// The file is there and has the right size.
    pub fn installed(&self, dir: &Path) -> bool {
        std::fs::metadata(self.path(dir)).is_ok_and(|m| m.is_file() && m.len() == self.bytes)
    }
}

/// True for a ggml file with an English-only model (its name has ".en"),
/// which cannot do other languages, detect the language or translate.
pub fn english_only_file(name: &str) -> bool {
    name.contains(".en")
}

/// Other "*.bin" files that the user put in the folder (names, sorted).
/// They are used as they are.
pub fn user_speech_models(dir: &Path) -> Vec<String> {
    let mut out: Vec<String> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| n.len() >= 5 && n.ends_with(".bin"))
        .filter(|n| SPEECH_MODELS.iter().all(|m| m.file != n))
        .collect();
    out.sort();
    out
}

/// A model setting ("tiny.en", or "file:<name>" for a user file) as the
/// file name; None when it names no model.
pub fn model_file(setting: &str) -> Option<String> {
    match setting.strip_prefix("file:") {
        Some(f) if f.is_empty() || f.contains(['/', '\\']) || f == ".." => None,
        Some(f) => Some(f.to_owned()),
        None => find_speech_model(setting).map(|m| m.file.to_owned()),
    }
}

/// True when the model of the setting is in the folder.
pub fn model_present(dir: &Path, setting: &str) -> bool {
    match find_speech_model(setting) {
        Some(m) => m.installed(dir),
        None => model_file(setting).is_some_and(|f| dir.join(f).is_file()),
    }
}

/// The model to use when the chosen one is not in the folder: the best one
/// that is (English first). Nothing is downloaded.
pub fn auto_pick_model(dir: &Path, setting: &str) -> Option<String> {
    if model_present(dir, setting) {
        return None;
    }
    ["small.en", "base.en", "tiny.en", "small", "base", "tiny"]
        .iter()
        .find(|id| model_present(dir, id))
        .map(|id| (*id).to_owned())
        .or_else(|| user_speech_models(dir).first().map(|f| format!("file:{f}")))
}

/// What the downloader does now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DownloadState {
    Idle,
    Downloading,
    Verifying,
    Done,
    Failed,
}

struct DlShared {
    state: AtomicU8,
    done: AtomicU64,
    total: AtomicU64,
    cancel: AtomicBool,
    /// (error, model id)
    text: Mutex<(String, String)>,
}

/// Downloads one model in the background. The file is written as
/// "<file>.part", checked against the size and the SHA-256 of the catalogue
/// and only then renamed.
pub struct ModelDownloader {
    sh: Arc<DlShared>,
    base: String,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Default for ModelDownloader {
    fn default() -> Self {
        ModelDownloader {
            sh: Arc::new(DlShared {
                state: AtomicU8::new(DownloadState::Idle as u8),
                done: AtomicU64::new(0),
                total: AtomicU64::new(0),
                cancel: AtomicBool::new(false),
                text: Mutex::new(Default::default()),
            }),
            base: BASE.to_owned(),
            thread: None,
        }
    }
}

impl DlShared {
    fn set(&self, s: DownloadState) {
        self.state.store(s as u8, Ordering::Release);
    }
    fn text(&self) -> std::sync::MutexGuard<'_, (String, String)> {
        self.text.lock().unwrap_or_else(|e| e.into_inner())
    }
}

impl ModelDownloader {
    pub fn new() -> ModelDownloader {
        ModelDownloader::default()
    }

    /// For tests: another base address than the official one.
    pub fn set_base_url(&mut self, base: &str) {
        self.base = base.to_owned();
    }

    pub fn state(&self) -> DownloadState {
        match self.sh.state.load(Ordering::Acquire) {
            1 => DownloadState::Downloading,
            2 => DownloadState::Verifying,
            3 => DownloadState::Done,
            4 => DownloadState::Failed,
            _ => DownloadState::Idle,
        }
    }

    pub fn busy(&self) -> bool {
        matches!(
            self.state(),
            DownloadState::Downloading | DownloadState::Verifying
        )
    }

    pub fn done_bytes(&self) -> u64 {
        self.sh.done.load(Ordering::Relaxed)
    }

    pub fn total_bytes(&self) -> u64 {
        self.sh.total.load(Ordering::Relaxed)
    }

    pub fn error(&self) -> String {
        self.sh.text().0.clone()
    }

    pub fn model_id(&self) -> String {
        self.sh.text().1.clone()
    }

    pub fn cancel(&self) {
        self.sh.cancel.store(true, Ordering::Release);
    }

    /// Starts in the background. False: a download runs already.
    pub fn start(&mut self, m: &SpeechModel, dir: &Path) -> bool {
        if self.busy() {
            return false;
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        self.sh.cancel.store(false, Ordering::Release);
        self.sh.done.store(0, Ordering::Relaxed);
        self.sh.total.store(m.bytes, Ordering::Relaxed);
        *self.sh.text() = (String::new(), m.id.to_owned());
        self.sh.set(DownloadState::Downloading);
        let (sh, m, dir, url) = (
            self.sh.clone(),
            *m,
            dir.to_owned(),
            format!("{}{}", self.base, m.file),
        );
        self.thread = std::thread::Builder::new()
            .name("onair-models".into())
            .spawn(move || {
                let part = dir.join(format!("{}.part", m.file));
                match download(&sh, &m, &dir, &url, &part) {
                    Ok(()) => {
                        sh.done.store(m.bytes, Ordering::Relaxed);
                        sh.set(DownloadState::Done);
                    }
                    Err(e) => {
                        let _ = std::fs::remove_file(&part);
                        sh.text().0 = e;
                        sh.set(DownloadState::Failed);
                    }
                }
            })
            .ok();
        if self.thread.is_none() {
            self.sh.text().0 = "cannot start the download thread".into();
            self.sh.set(DownloadState::Failed);
        }
        true
    }
}

impl Drop for ModelDownloader {
    fn drop(&mut self) {
        self.cancel();
        // the worker sees the cancel at its next read (bounded by the read
        // timeout): do not make the program wait for it
        drop(self.thread.take());
    }
}

// ring is the crypto provider without C build tools (as in modes/tvcore);
// it is marked deprecated only for the post-quantum key exchange.
#[allow(deprecated)]
fn agent() -> ureq::Agent {
    use ureq::tls::{TlsConfig, TlsProvider};
    let tls = TlsConfig::builder()
        .provider(TlsProvider::Rustls)
        .unversioned_rustls_crypto_provider(Arc::new(rustls::crypto::ring::default_provider()))
        .build();
    let t = Some(Duration::from_secs(30));
    ureq::Agent::config_builder()
        .tls_config(tls)
        .timeout_connect(t)
        .timeout_recv_response(t)
        .timeout_per_read(t)
        .max_redirects(5)
        .user_agent("RustyAirSDR")
        .build()
        .new_agent()
}

fn download(
    sh: &DlShared,
    m: &SpeechModel,
    dir: &Path,
    url: &str,
    part: &Path,
) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("cannot make the models folder: {e}"))?;
    let resp = agent().get(url).call().map_err(|e| match e {
        ureq::Error::StatusCode(c) => format!("the model server answered HTTP {c}"),
        e => format!("the download failed: {e}"),
    })?;
    let mut body = resp.into_body().into_reader();
    let mut f =
        std::fs::File::create(part).map_err(|e| format!("cannot write the model file: {e}"))?;
    let mut hash = Sha256::new();
    let mut buf = vec![0u8; 64 * 1024];
    let mut got = 0u64;
    loop {
        if sh.cancel.load(Ordering::Acquire) {
            return Err("the download was cancelled".into());
        }
        let n = body
            .read(&mut buf)
            .map_err(|e| format!("the download failed: {e}"))?;
        if n == 0 {
            break;
        }
        got += n as u64;
        if got > m.bytes {
            return Err("the downloaded file has the wrong size: not used".into());
        }
        hash.update(&buf[..n]);
        f.write_all(&buf[..n])
            .map_err(|e| format!("cannot write the model file: {e}"))?;
        sh.done.store(got, Ordering::Relaxed);
    }
    f.flush().map_err(|e| e.to_string())?;
    drop(f);
    sh.set(DownloadState::Verifying);
    if got != m.bytes {
        return Err("the downloaded file has the wrong size: not used".into());
    }
    let hex: String = hash.finalize().iter().map(|b| format!("{b:02x}")).collect();
    if hex != m.sha256 {
        return Err(
            "the SHA-256 of the downloaded file does not match the expected one: deleted, not used"
                .into(),
        );
    }
    std::fs::rename(part, m.path(dir)).map_err(|e| format!("cannot move the model into place: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("onair-models-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn catalogue_and_folder() {
        assert_eq!(
            find_speech_model("base").unwrap().url(),
            "https://huggingface.co/ggerganov/whisper.cpp/resolve/main/ggml-base.bin"
        );
        assert!(
            SPEECH_MODELS
                .iter()
                .all(|m| m.sha256.len() == 64 && m.multilingual != english_only_file(m.file))
        );
        let d = tmp("folder");
        assert!(!model_present(&d, "tiny.en"));
        assert_eq!(auto_pick_model(&d, "tiny.en"), None);
        std::fs::write(d.join("ggml-tiny.en.bin"), b"short").unwrap(); // wrong size: not installed
        std::fs::write(d.join("ggml-large-v3.bin"), b"x").unwrap();
        std::fs::write(d.join("notes.txt"), b"x").unwrap();
        assert!(!model_present(&d, "tiny.en"));
        assert_eq!(user_speech_models(&d), ["ggml-large-v3.bin"]);
        assert!(model_present(&d, "file:ggml-large-v3.bin"));
        assert!(!model_present(&d, "file:../x.bin"));
        assert_eq!(model_file("file:a/b"), None);
        assert_eq!(model_file("small").as_deref(), Some("ggml-small.bin"));
        assert_eq!(
            auto_pick_model(&d, "tiny.en").as_deref(),
            Some("file:ggml-large-v3.bin")
        );
        assert_eq!(auto_pick_model(&d, "file:ggml-large-v3.bin"), None);
        let _ = std::fs::remove_dir_all(&d);
    }

    /// Serves `body` once for each connection, on a loopback port.
    fn serve(body: &'static [u8], connections: usize) -> String {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let base = format!("http://{}/", l.local_addr().unwrap());
        std::thread::spawn(move || {
            for mut s in l.incoming().take(connections).flatten() {
                let mut req = [0u8; 2048];
                let _ = s.read(&mut req);
                let _ = write!(
                    s,
                    "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    body.len()
                );
                let _ = s.write_all(body);
            }
        });
        base
    }

    fn wait(d: &ModelDownloader) -> DownloadState {
        for _ in 0..1000 {
            if !d.busy() {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        d.state()
    }

    #[test]
    fn download_checks_the_size_and_the_digest() {
        let dir = tmp("dl");
        // SHA-256 of "hello"
        let good = model(
            "t",
            "ggml-t.bin",
            5,
            "2cf24dba5fb0a30e26e83b2ac5b9e29e1b161e5c1fa7425e73043362938b9824",
            false,
            1,
        );
        let mut d = ModelDownloader::new();
        d.set_base_url(&serve(b"hello", 3));
        assert!(d.start(&good, &dir));
        assert_eq!(wait(&d), DownloadState::Done, "{}", d.error());
        assert_eq!(std::fs::read(dir.join("ggml-t.bin")).unwrap(), b"hello");
        assert_eq!(
            (d.done_bytes(), d.total_bytes(), d.model_id().as_str()),
            (5, 5, "t")
        );
        let bad_hash = SpeechModel {
            file: "ggml-u.bin",
            sha256: "00",
            ..good
        };
        assert!(d.start(&bad_hash, &dir));
        assert_eq!(wait(&d), DownloadState::Failed);
        assert!(d.error().contains("SHA-256"));
        let bad_size = SpeechModel {
            file: "ggml-v.bin",
            bytes: 4,
            ..good
        };
        assert!(d.start(&bad_size, &dir));
        assert_eq!(wait(&d), DownloadState::Failed);
        assert!(d.error().contains("wrong size"));
        let names: Vec<String> = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().into_string().unwrap())
            .collect();
        assert_eq!(names, ["ggml-t.bin"], "no partial or bad file stays");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

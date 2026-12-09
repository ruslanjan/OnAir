// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Offline data packs: what can be fetched for use without the internet
//! (satellite elements, airports, transmitter lists), and the fetch, check,
//! re-check and delete of a pack. Port of core/src/packs/packs.cpp.
//!
//! Nothing is fetched unless the caller starts a pack (the user's click).
//! This crate has no network code: a transfer goes through a [`Fetcher`].
//! [`FileFetcher`] reads `file://` addresses (local copies and the tests);
//! `https://` needs a fetcher from the program, and the manager refuses
//! network addresses until [`PackManager::set_allow_network`] is on (a user
//! setting, off by default).
//!
//! The record of an installed pack is `packs/<id>.rec`: a line
//! `<unix time>\t<bytes>\t<root>`, then `<path>\t<sha256>` per file.

use sha2::{Digest, Sha256};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

/// Where the files of a pack go: the data folder (kept) or the cache
/// folder (the system may clean it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Root {
    #[default]
    Data,
    Cache,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct PackFile {
    pub url: String,
    /// Path under the root, '/' separated.
    pub rel: String,
    /// Exact size when known (0: only "not empty" is checked).
    pub bytes: u64,
    /// Pinned SHA-256 (hex) when known.
    pub sha256: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Pack {
    pub id: String,
    pub title: String,
    pub category: String,
    pub source: String,
    pub licence: String,
    /// The credit that has to stay visible.
    pub attribution: String,
    pub est_bytes: u64,
    pub root: Root,
    pub files: Vec<PackFile>,
}

#[allow(clippy::too_many_arguments)]
fn file1(
    id: &str,
    title: &str,
    cat: &str,
    src: &str,
    lic: &str,
    attr: &str,
    est: u64,
    url: &str,
    rel: &str,
    root: Root,
) -> Pack {
    Pack {
        id: id.into(),
        title: title.into(),
        category: cat.into(),
        source: src.into(),
        licence: lic.into(),
        attribution: attr.into(),
        est_bytes: est,
        root,
        files: vec![PackFile {
            url: url.into(),
            rel: rel.into(),
            ..Default::default()
        }],
    }
}

/// The built-in catalog (the C++ list without the map tile packs).
pub fn builtin_catalog() -> Vec<Pack> {
    let mut v = Vec::new();
    let (ck, ck_l, ck_a) = (
        "CelesTrak (celestrak.org)",
        "Public data, free use with credit",
        "T.S. Kelso, CelesTrak",
    );
    for (id, name, group, file, est) in [
        (
            "tle-weather",
            "Weather satellites",
            "weather",
            "weather.txt",
            20u64 << 10,
        ),
        (
            "tle-stations",
            "Space stations",
            "stations",
            "stations.txt",
            6 << 10,
        ),
        ("tle-orbcomm", "Orbcomm", "orbcomm", "orbcomm.txt", 8 << 10),
        (
            "tle-amateur",
            "Amateur radio satellites",
            "amateur",
            "amateur.txt",
            30 << 10,
        ),
        (
            "tle-globalstar",
            "Globalstar",
            "globalstar",
            "globalstar.txt",
            8 << 10,
        ),
    ] {
        v.push(file1(
            id,
            &format!("Satellite elements: {name}"),
            "Satellites",
            ck,
            ck_l,
            ck_a,
            est,
            &format!("https://celestrak.org/NORAD/elements/gp.php?GROUP={group}&FORMAT=tle"),
            &format!("tle/{file}"),
            Root::Data,
        ));
    }
    v.push(Pack {
        id: "airports".into(),
        title: "Airports and their frequencies".into(),
        category: "Airports".into(),
        source: "OurAirports (davidmegginson.github.io/ourairports-data)".into(),
        licence: "Public domain".into(),
        attribution: "David Megginson and contributors, OurAirports".into(),
        est_bytes: 14 << 20,
        root: Root::Data,
        files: vec![
            PackFile {
                url: "https://davidmegginson.github.io/ourairports-data/airports.csv".into(),
                rel: "packs/airports/airports.csv".into(),
                ..Default::default()
            },
            PackFile {
                url: "https://davidmegginson.github.io/ourairports-data/airport-frequencies.csv"
                    .into(),
                rel: "packs/airports/airport-frequencies.csv".into(),
                ..Default::default()
            },
        ],
    });
    for cc in ["DE", "GB", "FR", "PL", "NL", "LT", "AT", "CH"] {
        v.push(file1(
            &format!("dab-tii-{}", cc.to_lowercase()),
            &format!("DAB transmitter list (TII): {cc}"),
            "Transmitters",
            "OnAir-channels (github.com/adswill/OnAir-channels)",
            "CC0 (public domain)",
            "OnAir-channels contributors",
            40 << 10,
            &format!(
                "https://raw.githubusercontent.com/adswill/OnAir-channels/main/dab-tii/{cc}.csv"
            ),
            &format!("dab-tii-{cc}.csv"),
            Root::Cache,
        ));
    }
    v
}

fn safe_rel(rel: &str) -> bool {
    crate::backup::safe_rel_path(rel, 240)
}

/// Extra packs from the user: tab separated, one file per line:
/// `id title category source licence attribution url rel [bytes [sha256]]`;
/// lines with the same id are files of one pack; `#` comments. Bad lines
/// are listed in the second item.
pub fn parse_catalog_tsv(text: &str) -> (Vec<Pack>, Vec<String>) {
    let mut v: Vec<Pack> = Vec::new();
    let mut errs = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.trim_end_matches('\r');
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let c: Vec<&str> = line.split('\t').collect();
        if c.len() < 8 {
            errs.push(format!(
                "line {}: needs 8 or more tab separated fields",
                n + 1
            ));
            continue;
        }
        if !safe_rel(c[7]) {
            errs.push(format!(
                "line {}: the path must stay inside the data folder",
                n + 1
            ));
            continue;
        }
        if !c[6].starts_with("https://") && !c[6].starts_with("file://") {
            errs.push(format!("line {}: the address must be https", n + 1));
            continue;
        }
        let f = PackFile {
            url: c[6].into(),
            rel: c[7].into(),
            bytes: c.get(8).and_then(|s| s.trim().parse().ok()).unwrap_or(0),
            sha256: c
                .get(9)
                .map(|s| s.trim().to_lowercase())
                .unwrap_or_default(),
        };
        let i = match v.iter().position(|p| p.id == c[0]) {
            Some(i) => i,
            None => {
                v.push(Pack {
                    id: c[0].into(),
                    title: c[1].into(),
                    category: c[2].into(),
                    source: c[3].into(),
                    licence: c[4].into(),
                    attribution: c[5].into(),
                    ..Default::default()
                });
                v.len() - 1
            }
        };
        v[i].est_bytes += f.bytes;
        v[i].files.push(f);
    }
    (v, errs)
}

/// Why a transfer stopped.
#[derive(Debug, Clone, PartialEq)]
pub enum FetchError {
    Cancelled,
    /// The other side said no (a missing file): a retry will not help.
    Refused(String),
    Failed(String),
}

/// A transfer of one address into a file. `tick` gets the bytes so far.
pub trait Fetcher: Send + Sync {
    fn fetch(
        &self,
        url: &str,
        out: &Path,
        max_bytes: u64,
        cancel: &AtomicBool,
        tick: &dyn Fn(u64),
    ) -> Result<(), FetchError>;
}

/// Reads `file://` addresses (no network).
pub struct FileFetcher;

impl Fetcher for FileFetcher {
    fn fetch(
        &self,
        url: &str,
        out: &Path,
        max_bytes: u64,
        cancel: &AtomicBool,
        tick: &dyn Fn(u64),
    ) -> Result<(), FetchError> {
        let path = url
            .strip_prefix("file://")
            .ok_or_else(|| FetchError::Refused(format!("only file:// addresses: {url}")))?;
        let mut src = std::fs::File::open(path).map_err(|e| FetchError::Refused(e.to_string()))?;
        let mut dst = std::fs::File::create(out).map_err(|e| FetchError::Failed(e.to_string()))?;
        let mut buf = vec![0u8; 1 << 16];
        let mut n: u64 = 0;
        loop {
            if cancel.load(Ordering::Relaxed) {
                return Err(FetchError::Cancelled);
            }
            let k = src
                .read(&mut buf)
                .map_err(|e| FetchError::Failed(e.to_string()))?;
            if k == 0 {
                return Ok(());
            }
            n += k as u64;
            if n > max_bytes {
                return Err(FetchError::Failed(
                    "the file is larger than expected".into(),
                ));
            }
            std::io::Write::write_all(&mut dst, &buf[..k])
                .map_err(|e| FetchError::Failed(e.to_string()))?;
            tick(n);
        }
    }
}

/// The SHA-256 of a file, hex (None when it cannot be read).
pub fn sha256_file(p: &Path) -> Option<String> {
    let mut f = std::fs::File::open(p).ok()?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 1 << 16];
    loop {
        let k = f.read(&mut buf).ok()?;
        if k == 0 {
            break;
        }
        h.update(&buf[..k]);
    }
    Some(h.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// An installed pack, from its record.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Installed {
    pub when: i64,
    pub files: usize,
    pub bytes: u64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct VerifyResult {
    pub checked: usize,
    pub bad: usize,
    pub missing: usize,
    pub detail: String,
}

/// The state of the manager.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Idle = 0,
    Fetching = 1,
    Done = 2,
    Failed = 3,
    Cancelled = 4,
}

#[derive(Default)]
struct Progress {
    state: AtomicU8,
    done_bytes: AtomicU64,
    total_bytes: AtomicU64,
    done_files: AtomicU64,
    total_files: AtomicU64,
    cancel: AtomicBool,
    error: Mutex<String>,
    active: Mutex<String>,
}

/// Fetches, checks and deletes packs. One pack at a time, on its own thread.
pub struct PackManager {
    data: PathBuf,
    cache: PathBuf,
    catalog: Vec<Pack>,
    fetcher: Arc<dyn Fetcher>,
    allow_network: bool,
    prog: Arc<Progress>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl PackManager {
    /// The built-in catalog, the [`FileFetcher`], network off.
    pub fn new(data: &Path, cache: &Path) -> PackManager {
        PackManager {
            data: data.to_owned(),
            cache: cache.to_owned(),
            catalog: builtin_catalog(),
            fetcher: Arc::new(FileFetcher),
            allow_network: false,
            prog: Arc::default(),
            thread: None,
        }
    }

    pub fn set_catalog(&mut self, c: Vec<Pack>) {
        self.catalog = c;
    }
    pub fn catalog(&self) -> &[Pack] {
        &self.catalog
    }
    pub fn find(&self, id: &str) -> Option<&Pack> {
        self.catalog.iter().find(|p| p.id == id)
    }
    pub fn set_fetcher(&mut self, f: Arc<dyn Fetcher>) {
        self.fetcher = f;
    }
    /// The user's consent to network transfers (off by default).
    pub fn set_allow_network(&mut self, on: bool) {
        self.allow_network = on;
    }
    pub fn allow_network(&self) -> bool {
        self.allow_network
    }

    pub fn root(&self, p: &Pack) -> &Path {
        match p.root {
            Root::Cache => &self.cache,
            Root::Data => &self.data,
        }
    }

    fn rec_path(&self, id: &str) -> PathBuf {
        self.data
            .join("packs")
            .join(format!("{}.rec", crate::util::safe_name(id)))
    }

    pub fn installed(&self, id: &str) -> Option<Installed> {
        let text = std::fs::read_to_string(self.rec_path(id)).ok()?;
        let mut lines = text.lines();
        let h: Vec<&str> = lines.next()?.split('\t').collect();
        Some(Installed {
            when: h.first()?.parse().ok()?,
            bytes: h.get(1)?.parse().ok()?,
            files: lines.filter(|l| !l.is_empty()).count(),
        })
    }

    pub fn state(&self) -> State {
        match self.prog.state.load(Ordering::Relaxed) {
            1 => State::Fetching,
            2 => State::Done,
            3 => State::Failed,
            4 => State::Cancelled,
            _ => State::Idle,
        }
    }
    pub fn error(&self) -> String {
        self.prog
            .error
            .lock()
            .map(|e| e.clone())
            .unwrap_or_default()
    }
    pub fn active(&self) -> String {
        self.prog
            .active
            .lock()
            .map(|e| e.clone())
            .unwrap_or_default()
    }
    /// (bytes done, bytes expected, files done, files)
    pub fn progress(&self) -> (u64, u64, u64, u64) {
        let p = &self.prog;
        (
            p.done_bytes.load(Ordering::Relaxed),
            p.total_bytes.load(Ordering::Relaxed),
            p.done_files.load(Ordering::Relaxed),
            p.total_files.load(Ordering::Relaxed),
        )
    }

    /// Start a pack in the background. Files that are already in place and
    /// right are kept (that is the resume).
    pub fn start(&mut self, id: &str) -> Result<(), String> {
        if self.state() == State::Fetching {
            return Err("a download is already running".into());
        }
        let p = self.find(id).cloned().ok_or("unknown pack")?;
        if p.files.is_empty() {
            return Err("nothing to download".into());
        }
        if !self.allow_network && p.files.iter().any(|f| !f.url.starts_with("file://")) {
            return Err("network downloads are off (Settings: allow data pack downloads)".into());
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        let prog = self.prog.clone();
        prog.cancel.store(false, Ordering::Relaxed);
        prog.done_bytes.store(0, Ordering::Relaxed);
        prog.done_files.store(0, Ordering::Relaxed);
        prog.total_bytes.store(p.est_bytes, Ordering::Relaxed);
        prog.total_files
            .store(p.files.len() as u64, Ordering::Relaxed);
        if let Ok(mut e) = prog.error.lock() {
            e.clear();
        }
        if let Ok(mut a) = prog.active.lock() {
            *a = p.id.clone();
        }
        prog.state.store(State::Fetching as u8, Ordering::Relaxed);
        let root = self.root(&p).to_owned();
        let rec = self.rec_path(&p.id);
        let fetcher = self.fetcher.clone();
        self.thread = Some(
            std::thread::Builder::new()
                .name("onair-packs".into())
                .spawn(move || {
                    let r = run(&p, &root, &rec, fetcher.as_ref(), &prog);
                    let st = match r {
                        Ok(()) => State::Done,
                        Err(None) => State::Cancelled,
                        Err(Some(e)) => {
                            if let Ok(mut x) = prog.error.lock() {
                                *x = e;
                            }
                            State::Failed
                        }
                    };
                    prog.state.store(st as u8, Ordering::Relaxed);
                })
                .map_err(|e| e.to_string())?,
        );
        Ok(())
    }

    pub fn cancel(&self) {
        self.prog.cancel.store(true, Ordering::Relaxed);
    }

    /// Wait for the running pack (tests).
    pub fn join(&mut self) {
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    /// Check the files of an installed pack against its record.
    pub fn verify(&self, id: &str) -> VerifyResult {
        let mut r = VerifyResult::default();
        let (Some(p), Ok(text)) = (self.find(id), std::fs::read_to_string(self.rec_path(id)))
        else {
            r.detail = "not installed".into();
            return r;
        };
        let root = self.root(p);
        for line in text.lines().skip(1) {
            let Some((rel, hash)) = line.split_once('\t') else {
                continue;
            };
            if !safe_rel(rel) {
                continue;
            }
            r.checked += 1;
            match sha256_file(&root.join(rel)) {
                None => {
                    r.missing += 1;
                    r.detail = format!("{rel} is missing");
                }
                Some(h) if h != hash => {
                    r.bad += 1;
                    r.detail = format!("{rel} has changed");
                }
                _ => {}
            }
        }
        r
    }

    /// Delete the files and the record. False when nothing was installed.
    pub fn remove(&self, id: &str) -> bool {
        let rec = self.rec_path(id);
        let Ok(text) = std::fs::read_to_string(&rec) else {
            return false;
        };
        if let Some(p) = self.find(id) {
            let root = self.root(p);
            for line in text.lines().skip(1) {
                if let Some((rel, _)) = line.split_once('\t')
                    && safe_rel(rel)
                {
                    let _ = std::fs::remove_file(root.join(rel));
                }
            }
        }
        std::fs::remove_file(rec).is_ok()
    }
}

impl Drop for PackManager {
    fn drop(&mut self) {
        self.cancel();
        self.join();
    }
}

/// Err(None): cancelled.
fn run(
    p: &Pack,
    root: &Path,
    rec: &Path,
    fetcher: &dyn Fetcher,
    prog: &Progress,
) -> Result<(), Option<String>> {
    let mut hashes = Vec::with_capacity(p.files.len());
    let mut done: u64 = 0;
    for (i, f) in p.files.iter().enumerate() {
        if prog.cancel.load(Ordering::Relaxed) {
            return Err(None);
        }
        if !safe_rel(&f.rel) {
            return Err(Some(format!(
                "a path in the pack is not allowed: {}",
                f.rel
            )));
        }
        let dst = root.join(&f.rel);
        let mut part = dst.as_os_str().to_owned();
        part.push(".part");
        let part = PathBuf::from(part);
        if let Some(d) = dst.parent() {
            std::fs::create_dir_all(d).map_err(|e| Some(e.to_string()))?;
        }
        // resume: a file that is already there and right is kept
        let have = std::fs::metadata(&dst).map(|m| m.len()).unwrap_or(0);
        if have > 0 && (f.bytes == 0 || have == f.bytes) {
            let h = sha256_file(&dst).unwrap_or_default();
            if f.sha256.is_empty() || h == f.sha256 {
                hashes.push(h);
                done += have;
                prog.done_bytes.store(done, Ordering::Relaxed);
                prog.done_files.store(i as u64 + 1, Ordering::Relaxed);
                continue;
            }
        }
        let max = if f.bytes > 0 {
            f.bytes + (f.bytes >> 6) + 4096
        } else {
            1 << 30
        };
        let mut res = Err(FetchError::Failed("not tried".into()));
        for attempt in 0..3 {
            if attempt > 0 {
                std::thread::sleep(std::time::Duration::from_millis(200 * attempt));
            }
            let _ = std::fs::remove_file(&part);
            res = fetcher.fetch(&f.url, &part, max, &prog.cancel, &|n| {
                prog.done_bytes.store(done + n, Ordering::Relaxed);
            });
            if !matches!(res, Err(FetchError::Failed(_))) {
                break;
            }
        }
        match res {
            Ok(()) => {}
            Err(FetchError::Cancelled) => {
                let _ = std::fs::remove_file(&part);
                return Err(None);
            }
            Err(FetchError::Refused(e) | FetchError::Failed(e)) => {
                let _ = std::fs::remove_file(&part);
                return Err(Some(format!(
                    "download of {} failed: {e} ({})",
                    f.rel, f.url
                )));
            }
        }
        let sz = std::fs::metadata(&part).map(|m| m.len()).unwrap_or(0);
        if sz == 0 || (f.bytes != 0 && sz != f.bytes) {
            let _ = std::fs::remove_file(&part);
            return Err(Some(format!(
                "{}: the downloaded file has the wrong size, not used",
                f.rel
            )));
        }
        let h = sha256_file(&part).unwrap_or_default();
        if !f.sha256.is_empty() && h != f.sha256 {
            let _ = std::fs::remove_file(&part);
            return Err(Some(format!(
                "{}: the SHA-256 does not match the expected one, deleted",
                f.rel
            )));
        }
        std::fs::rename(&part, &dst)
            .map_err(|e| Some(format!("cannot move {} into place: {e}", f.rel)))?;
        hashes.push(h);
        done += sz;
        prog.done_bytes.store(done, Ordering::Relaxed);
        prog.done_files.store(i as u64 + 1, Ordering::Relaxed);
    }
    prog.total_bytes.store(done, Ordering::Relaxed);
    let mut text = format!(
        "{}\t{done}\t{}\n",
        crate::util::now_ms() / 1000,
        if p.root == Root::Cache {
            "cache"
        } else {
            "data"
        }
    );
    for (f, h) in p.files.iter().zip(&hashes) {
        text.push_str(&format!("{}\t{h}\n", f.rel));
    }
    crate::util::write_atomic(rec, text.as_bytes())
        .map_err(|e| Some(format!("cannot write the record of the pack: {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::TempDir;

    #[test]
    fn sha256_known_answer() {
        let d = TempDir::new("sha");
        let p = d.path().join("abc");
        std::fs::write(&p, b"abc").unwrap();
        assert_eq!(
            sha256_file(&p).unwrap(),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn catalog_tsv() {
        let text = "# comment\n\
                    p1\tPack one\tTest\tsrc\tCC0\tme\thttps://x/a\ta/a.txt\t5\tABC\n\
                    p1\tPack one\tTest\tsrc\tCC0\tme\tfile:///tmp/b\ta/b.txt\n\
                    bad\tshort\n\
                    p2\tt\tc\ts\tl\ta\thttp://insecure\tx.txt\n\
                    p3\tt\tc\ts\tl\ta\thttps://x\t../escape\n";
        let (v, errs) = parse_catalog_tsv(text);
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].files.len(), 2);
        assert_eq!(v[0].files[0].sha256, "abc");
        assert_eq!(errs.len(), 3);
        assert!(
            builtin_catalog()
                .iter()
                .all(|p| p.files.iter().all(|f| safe_rel(&f.rel)))
        );
    }

    #[test]
    fn fetch_verify_resume_remove() {
        let src = TempDir::new("pk-src");
        let data = TempDir::new("pk-data");
        let cache = TempDir::new("pk-cache");
        std::fs::write(src.path().join("a.txt"), b"alpha").unwrap();
        std::fs::write(src.path().join("b.txt"), b"beta!").unwrap();
        let url = |n: &str| format!("file://{}", src.path().join(n).display());
        let mut m = PackManager::new(data.path(), cache.path());
        let good = Pack {
            id: "p".into(),
            files: vec![
                PackFile {
                    url: url("a.txt"),
                    rel: "p/a.txt".into(),
                    bytes: 5,
                    ..Default::default()
                },
                PackFile {
                    url: url("b.txt"),
                    rel: "p/b.txt".into(),
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        let wrong = Pack {
            id: "w".into(),
            files: vec![PackFile {
                url: url("a.txt"),
                rel: "w/a.txt".into(),
                sha256: "00".into(),
                ..Default::default()
            }],
            root: Root::Cache,
            ..Default::default()
        };
        let net = Pack {
            id: "n".into(),
            files: vec![PackFile {
                url: "https://example.invalid/x".into(),
                rel: "n.txt".into(),
                ..Default::default()
            }],
            ..Default::default()
        };
        m.set_catalog(vec![good, wrong, net]);
        // network is off by default
        assert!(m.start("n").unwrap_err().contains("network"));
        assert!(m.start("zzz").is_err());

        m.start("p").unwrap();
        m.join();
        assert_eq!(m.state(), State::Done, "{}", m.error());
        assert_eq!(
            std::fs::read(data.path().join("p/b.txt")).unwrap(),
            b"beta!"
        );
        let inst = m.installed("p").unwrap();
        assert_eq!((inst.files, inst.bytes), (2, 10));
        assert_eq!(
            m.verify("p"),
            VerifyResult {
                checked: 2,
                ..Default::default()
            }
        );
        // a changed file is found; a new start fetches it again
        std::fs::write(data.path().join("p/a.txt"), b"ALPHA").unwrap();
        assert_eq!(m.verify("p").bad, 1);
        std::fs::remove_file(data.path().join("p/b.txt")).unwrap();
        assert_eq!(m.verify("p").missing, 1);
        m.start("p").unwrap();
        m.join();
        assert_eq!(m.state(), State::Done);
        assert_eq!(m.verify("p").missing, 0);
        // a pinned checksum that does not match
        m.start("w").unwrap();
        m.join();
        assert_eq!(m.state(), State::Failed);
        assert!(m.error().contains("SHA-256"));
        assert!(!cache.path().join("w/a.txt").exists());
        assert!(m.installed("w").is_none());
        assert!(m.remove("p"));
        assert!(!data.path().join("p/a.txt").exists());
        assert!(!m.remove("p"));
        assert_eq!(m.verify("p").detail, "not installed");
    }
}

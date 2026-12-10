// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Offline data packs: what can be fetched for use without the internet
//! (satellite elements, airports, transmitter lists), and the fetch, check,
//! re-check and delete of a pack. Port of core/src/packs/packs.cpp.
//!
//! Nothing is fetched unless the caller starts a pack (the user's click).
//! This crate has no network code: a transfer goes through a [`Fetcher`].
//! [`FileFetcher`] reads `file://` addresses (local copies and the tests);
//! [`HttpsFetcher`] (feature `https`, the default of a new manager when the
//! feature is on) also takes `https://` addresses. The manager refuses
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

mod catalog;
#[cfg(feature = "https")]
mod https;
mod manager;

#[cfg(feature = "https")]
pub use https::HttpsFetcher;

use catalog::safe_rel;
pub use catalog::{builtin_catalog, parse_catalog_tsv, sha256_file};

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

#[cfg(test)]
mod tests;

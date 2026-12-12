// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `store` (rusty-air-sdr-store); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! History, Sessions, Memories, Frequencies, Images, Band plans, Presets, Backup and Data packs.
//! The data folder is `rusty_air_sdr_store::default_root()`. Nothing touches the
//! disk before a panel is used or the engine starts (the store opens then).
//! Long work (queries, exports, backups, file saves) runs on threads; the
//! results come back through channels that `tick` / `ui` read.

use super::{EngineHost, NewMemory, Panel, PanelCtx, PanelGroup, Slot};
use egui::Ui;
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_store::bandplan::{self, Registry};
use rusty_air_sdr_store::export::{self, Format};
use rusty_air_sdr_store::listfmt::{self, ImportPreview, ListFormat, MergeRule};
use rusty_air_sdr_store::memory::{self, DupPolicy, Memory, MemoryBank, MemoryQuery, MemorySort};
use rusty_air_sdr_store::preset::{self, PValue, Preset};
use rusty_air_sdr_store::{
    HistoryStore, Page, Query, Record, Retention, StoreConfig, backup, freqdb, packs, util,
};
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

mod backups;
mod bandplans;
mod freq_form;
#[cfg(test)]
mod freq_tests;
mod frequencies;
mod gallery;
mod gallery_io;
#[cfg(test)]
mod gallery_tests;
mod history;
mod history_export;
mod memories;
mod memory_star;
mod presets;
mod recent;
#[cfg(test)]
mod tests;

use backups::*;
use bandplans::*;
use frequencies::FrequenciesPanel;
use history::*;
use history_export::HistFormat;
use memories::*;
use presets::*;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let sh: Rc<RefCell<Shared>> = Rc::default();
    vec![
        Box::new(HistoryPanel::new(sh.clone())),
        Box::new(SessionsPanel::new(sh.clone())),
        Box::new(MemoriesPanel::new(sh.clone())),
        Box::new(FrequenciesPanel::new(sh.clone())),
        Box::new(gallery::GalleryPanel::new(sh.clone())),
        Box::new(BandPlansPanel::new(sh.clone())),
        Box::new(PresetsPanel::new(sh.clone())),
        Box::new(BackupPanel::new(sh.clone())),
        Box::new(PacksPanel::new(sh)),
    ]
}

// ---------------------------------------------------------------- shared

/// The store settings, saved with the History panel.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
struct StoreSettings {
    keep_history: bool,
    max_days: u32,
    max_gb: f64,
}

impl Default for StoreSettings {
    fn default() -> Self {
        let r = Retention::default();
        StoreSettings {
            keep_history: true,
            max_days: r.max_days,
            max_gb: r.max_bytes as f64 / (1u64 << 30) as f64,
        }
    }
}

impl StoreSettings {
    fn retention(&self) -> Retention {
        Retention {
            max_days: self.max_days,
            max_bytes: (self.max_gb.clamp(0.0, 1e4) * (1u64 << 30) as f64) as u64,
        }
    }
}

#[derive(Default)]
struct Shared {
    root: Option<PathBuf>,
    store: Option<Arc<HistoryStore>>,
    open_error: String,
    settings: StoreSettings,
    /// Set by the Sessions panel: the History panel shows this session.
    show_session: Option<u64>,
}

impl Shared {
    fn root(&mut self) -> PathBuf {
        self.root
            .get_or_insert_with(rusty_air_sdr_store::default_root)
            .clone()
    }

    /// Open the store once (on the first use).
    fn store(&mut self) -> Option<Arc<HistoryStore>> {
        if self.store.is_none() && self.open_error.is_empty() {
            let mut cfg = StoreConfig::new(&self.root());
            cfg.retention = self.settings.retention();
            match HistoryStore::open(cfg) {
                Ok(s) => {
                    s.set_logging(self.settings.keep_history);
                    self.store = Some(Arc::new(s));
                }
                Err(e) => self.open_error = format!("cannot open the data folder: {e}"),
            }
        }
        self.store.clone()
    }
}

type Sh = Rc<RefCell<Shared>>;

/// Write a file on a thread; the result comes back on the receiver.
fn write_later(path: PathBuf, data: Vec<u8>) -> Receiver<Result<String, String>> {
    let (tx, rx) = channel();
    crate::panels::spawn_job(move || {
        let r = util::write_atomic(&path, &data)
            .map(|_| format!("saved {}", path.display()))
            .map_err(|e| format!("cannot write {}: {e}", path.display()));
        let _ = tx.send(r);
    });
    rx
}

/// Write a small export now and say how it went (for the status line).
fn write_now(path: &std::path::Path, data: &[u8]) -> String {
    match util::write_atomic(path, data) {
        Ok(_) => format!("saved {}", path.display()),
        Err(e) => format!("cannot write {}: {e}", path.display()),
    }
}

fn poll<T>(rx: &mut Option<Receiver<T>>) -> Option<T> {
    let r = rx.as_ref()?.try_recv();
    match r {
        Ok(v) => {
            *rx = None;
            Some(v)
        }
        Err(std::sync::mpsc::TryRecvError::Empty) => None,
        Err(_) => {
            *rx = None;
            None
        }
    }
}

fn freq_text(hz: f64) -> String {
    crate::format::format_freq(hz)
}

fn time_text(ms: i64) -> String {
    let s = util::iso_utc(ms);
    s.replace('T', " ").trim_end_matches('Z').to_string()
}

/// Tune to a frequency (centre there, offset 0) and, when known, the mode.
fn tune_to(cx: &mut PanelCtx<'_>, hz: f64, mode: &str) {
    if !hz.is_finite() || hz <= 0.0 {
        return;
    }
    if !mode.is_empty()
        && let Some(def) = rusty_air_sdr_modes::registry::lookup(mode)
        && def.info.id != cx.mode
    {
        cx.set_mode(def.info.id);
    }
    cx.tune(Some(hz), Some(0.0));
}

fn mode_known(mode: &str) -> bool {
    mode.is_empty() || rusty_air_sdr_modes::registry::lookup(mode).is_some()
}

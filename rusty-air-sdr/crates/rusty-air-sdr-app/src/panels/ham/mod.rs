// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `ham` (rusty-air-sdr-ham); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! Operate (the weak-signal sequencer and the ham header), logbook,
//! contest, activations, guide, the stations heard, the DX cluster, APRS
//! board, antenna designer, repeaters, Winlink and EchoLink. File and network work runs on worker threads; the panels only
//! poll for results. Network use is off until the user turns it on.

use super::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_ham::adif::LogQso;
use rusty_air_sdr_ham::antd::templates::{TEMPLATES, build_template, template_params};
use rusty_air_sdr_ham::antd::{Ground, GroundType, figures, pattern, solve, sweep, vswr};
use rusty_air_sdr_ham::aprs_board::AprsBoard;
use rusty_air_sdr_ham::band::{band_name_for, from_maidenhead, great_circle};
use rusty_air_sdr_ham::cluster::{ClusterClient, ClusterEvent};
use rusty_air_sdr_ham::dxcc::DxccDb;
use rusty_air_sdr_ham::echolink::client::{Client, ClientConfig, directory_list};
use rusty_air_sdr_ham::echolink::proto::{DIRECTORY_PORT, Station as ElStation, search_stations};
use rusty_air_sdr_ham::echolink::session::QsoState;
use rusty_air_sdr_ham::keyer::{KeyerCfg, KeyerMode, keyer_audio, keyer_decode, keyer_text};
use rusty_air_sdr_ham::log::{Award, Logbook, Mark, award_table, log_stats};
use rusty_air_sdr_ham::repeaters::{Repeater, nearest, parse_csv};
use rusty_air_sdr_ham::spots::{SpotBook, hhmm};
use rusty_air_sdr_ham::winlink::b2msg::make_message;
use rusty_air_sdr_ham::winlink::mailbox::{Folder, Mailbox};
use rusty_air_sdr_ham::winlink::telnet::{WinlinkSettings, run_telnet_session};
use serde::{Deserialize, Serialize};
use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

mod activate;
mod contest;
mod echolink_panel;
mod guide;
mod heard_panel;
mod hub;
mod keyer_antenna;
mod log_cache;
#[cfg(test)]
mod log_cache_tests;
mod logbook;
mod operate;
mod repeaters_winlink;
mod spots_aprs;
#[cfg(test)]
mod tests;

use activate::ActivatePanel;
use contest::ContestPanel;
use echolink_panel::*;
use guide::GuidePanel;
use heard_panel::HeardPanel;
use operate::OperatePanel;
use keyer_antenna::*;
use logbook::*;
use repeaters_winlink::*;
use spots_aprs::*;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let hub = hub::new_hub();
    vec![
        Box::new(OperatePanel::new(hub.clone())),
        Box::new(LogPanel::new(hub.clone())),
        Box::new(ContestPanel::new(hub.clone())),
        Box::new(ActivatePanel::new(hub.clone())),
        Box::new(GuidePanel),
        Box::new(HeardPanel::new(hub)),
        Box::new(SpotsPanel::default()),
        Box::new(AprsPanel::default()),
        Box::new(KeyerPanel::default()),
        Box::new(AntennaPanel::default()),
        Box::new(RepeaterPanel::default()),
        Box::new(WinlinkPanel::default()),
        Box::new(EchoLinkPanel::default()),
    ]
}

fn now_utc() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// One result from a worker thread.
struct Job<T>(Option<Receiver<T>>);

impl<T: Send + 'static> Job<T> {
    fn none() -> Self {
        Job(None)
    }
    fn start(f: impl FnOnce() -> T + Send + 'static) -> Self {
        let (tx, rx) = channel();
        crate::panels::spawn_job(move || {
            let _ = tx.send(f());
        });
        Job(Some(rx))
    }
    fn running(&self) -> bool {
        self.0.is_some()
    }
    fn poll(&mut self) -> Option<T> {
        let r = self.0.as_ref()?.try_recv();
        match r {
            Ok(v) => {
                self.0 = None;
                Some(v)
            }
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                self.0 = None;
                None
            }
        }
    }
}

impl<T> Default for Job<T> {
    fn default() -> Self {
        Job(None)
    }
}

fn load_json<T: for<'de> Deserialize<'de> + Default>(s: &str) -> T {
    serde_json::from_str(s).unwrap_or_default()
}

fn pick_file(title: &str, ext: &[&str]) -> Option<PathBuf> {
    crate::filedlg::FileDialog::new()
        .set_title(title)
        .add_filter("Files", ext)
        .add_filter("All files", &["*"])
        .pick_file()
}

fn save_file(title: &str, name: &str) -> Option<PathBuf> {
    crate::filedlg::FileDialog::new()
        .set_title(title)
        .set_file_name(name)
        .save_file()
}

fn write_atomic(path: PathBuf, text: String) -> Result<(), String> {
    rusty_air_sdr_store::util::write_atomic(&path, text.as_bytes()).map_err(|e| e.to_string())
}

/// Write an export and say where it went.
fn saved(path: PathBuf, text: String) -> Result<String, String> {
    write_atomic(path.clone(), text).map(|()| format!("Saved {}", path.display()))
}

fn new_logbook() -> Logbook {
    let mut lb = Logbook::new();
    lb.enrich = Some(Box::new(|q: &mut LogQso| DxccDb::builtin().enrich(q)));
    lb
}

fn mark_text(m: Mark) -> RichText {
    match m {
        Mark::None => RichText::new("·"),
        Mark::Worked => RichText::new("W").color(Color32::YELLOW),
        Mark::Confirmed => RichText::new("C").color(Color32::GREEN),
    }
}

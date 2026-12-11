// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the ham pages share: the QSOs to log (the Logbook panel adds them),
//! a copy of the log for the other pages, contest mode, the running
//! activation, the station grid and a station picked on another page.
//! The panels of this package run on the UI thread only, so they share
//! it through `Rc<RefCell<..>>`.

use super::*;
use rusty_air_sdr_ham::activate::{Activation, apply_activation};
use rusty_air_sdr_ham::contest::ContestSession;
use std::cell::RefCell;
use std::rc::Rc;

/// The shared state of the ham pages.
#[derive(Default)]
pub(super) struct HamHub {
    /// QSOs that a page finished; the Logbook panel adds them in its next tick.
    pub inbox: Vec<LogQso>,
    /// A copy of the logbook, for the pages that only read it.
    pub log: Arc<Vec<LogQso>>,
    /// Counts up each time `log` changes.
    pub log_version: u64,
    /// The log has a file (else the QSOs are lost when the app closes).
    pub log_saved: bool,
    /// Contest mode (the Contest page saves it).
    pub contest: ContestSession,
    /// The running activation (the Activate page saves it).
    pub act: Activation,
    /// My grid locator (the Operate page saves it).
    pub my_grid: String,
    /// A station picked on the Spots or Cluster page: (call, grid). The Operate page takes it.
    pub picked: Option<(String, String)>,
    /// A short message for the header, and its time.
    pub toast: Option<(String, f64)>,
}

pub(super) type Hub = Rc<RefCell<HamHub>>;

pub(super) fn new_hub() -> Hub {
    Rc::new(RefCell::new(HamHub::default()))
}

impl HamHub {
    /// Give a finished QSO to the log: the activation reference and, in
    /// contest mode, the contest go into it first.
    pub fn log_qso(&mut self, mut q: LogQso) {
        apply_activation(&mut q, &self.act);
        let hhmm = rusty_air_sdr_ham::adif::adif_time(q.start_utc);
        self.contest.apply(&mut q, "", &hhmm[..4.min(hhmm.len())]);
        self.toast = Some((format!("Logged {}", q.call), now_utc()));
        self.inbox.push(q);
    }

    /// The Logbook panel publishes its QSOs.
    pub fn publish(&mut self, qsos: &[LogQso], saved: bool) {
        self.log = Arc::new(qsos.to_vec());
        self.log_version += 1;
        self.log_saved = saved;
    }
}

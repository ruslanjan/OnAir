// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the panels of the Scan tab share: the hunt list, the hit log of
//! the Log tab and the radio that the Sweep tab uses.

use rusty_air_sdr_scan::hitlog::HitRecord;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

/// The most rows of the Log tab.
pub(super) const MAX_LOG: usize = 5000;

/// The hunt list when nothing was saved.
pub(super) const DEFAULT_LIST: &str = "freq_mhz,mode,name,step_khz\n# 446.00625,nfm,PMR 1\n# 446.0-446.2,nfm,PMR band,12.5\n";

pub(super) struct ScanShared {
    /// The channel list of the hunt (CSV, as typed). Hunt and Lists edit it.
    pub list_csv: String,
    /// Lists or Sweep asks the hunt to start on the list: the items of
    /// this mode ("": all).
    pub hunt_request: Option<String>,
    /// The Lists tab asks the hunt to start on this list.
    pub hunt_list: Option<rusty_air_sdr_scan::lists::ScanList>,
    /// The hits of the Sweep and the Hunt, oldest first.
    pub log: VecDeque<HitRecord>,
    /// The radio family that the Sweep uses now (empty: no scan yet).
    pub sweep_radio: String,
    /// The Sweep runs now.
    pub sweeping: bool,
    /// The hunt is parked on a signal now: its frequency and mode (the
    /// Channels tab opens a channel there).
    pub hunt_open: Option<(f64, String)>,
    /// The listening channels as the engine reports them.
    pub listen: Vec<rusty_air_sdr_engine::ListenState>,
}

impl Default for ScanShared {
    fn default() -> Self {
        ScanShared {
            list_csv: DEFAULT_LIST.into(),
            hunt_request: None,
            hunt_list: None,
            log: VecDeque::new(),
            sweep_radio: String::new(),
            sweeping: false,
            hunt_open: None,
            listen: Vec::new(),
        }
    }
}

impl ScanShared {
    pub fn push_log(&mut self, r: HitRecord) {
        if self.log.len() >= MAX_LOG {
            self.log.pop_front();
        }
        self.log.push_back(r);
    }
}

#[derive(Clone, Default)]
pub(super) struct Sh(pub Rc<RefCell<ScanShared>>);

impl Sh {
    pub fn get(&self) -> std::cell::RefMut<'_, ScanShared> {
        self.0.borrow_mut()
    }

    /// The engine's report of listening channel `id`.
    pub fn get_listen(&self, id: u32) -> Option<rusty_air_sdr_engine::ListenState> {
        self.0.borrow().listen.iter().find(|l| l.id == id).cloned()
    }
}

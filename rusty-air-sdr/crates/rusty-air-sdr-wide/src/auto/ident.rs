// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The identification of one carrier of the automatic search, on a thread
//! of its own: named as "Tuned channel" names it, with the decoders of the
//! best candidates as proof (DMR and P25 have the same 4FSK; without them a
//! DMR control channel came out "P25 Phase 1"). The decoders take ~0.1 s,
//! too long for the wide worker's block.

use crate::sigid;
use rusty_air_sdr_core::{Complex32, Hz};
use std::sync::mpsc;

pub(super) type Job = mpsc::Receiver<sigid::IdResult>;

/// Where an identification is.
pub(super) enum Poll {
    /// Done: its result.
    Ready(Box<sigid::IdResult>),
    /// Still running.
    Busy,
    /// None running (or its thread died): collect samples.
    Idle,
}

/// Look at the identification `job` (taken when it is over).
pub(super) fn poll(job: &mut Option<Job>) -> Poll {
    let Some(j) = job.as_ref() else {
        return Poll::Idle;
    };
    match j.try_recv() {
        Ok(r) => {
            *job = None;
            Poll::Ready(Box::new(r))
        }
        Err(mpsc::TryRecvError::Empty) => Poll::Busy,
        Err(mpsc::TryRecvError::Disconnected) => {
            *job = None;
            Poll::Idle
        }
    }
}

/// Start naming the carrier in `buf` (at baseband, `rate`, at `abs_hz`).
/// `wait`: return its result at once (a caller that feeds samples faster
/// than real time).
pub(super) fn start(
    buf: Vec<Complex32>,
    rate: f64,
    abs_hz: Hz,
    wait: bool,
) -> Result<sigid::IdResult, Option<Job>> {
    let (tx, rx) = mpsc::channel();
    let spawned = std::thread::Builder::new()
        .name("rusty-air-sdr-wide-id".into())
        .spawn(move || {
            let o = sigid::Options {
                rf_hz: abs_hz,
                lo_hz: 0.0,
                hi_hz: 0.0,
            };
            let _ = tx.send(sigid::identify_verified(&buf, rate, &o, sigid::MAX_TRIES));
        });
    if spawned.is_err() {
        return Err(None);
    }
    if wait {
        rx.recv().map_err(|_| None)
    } else {
        Err(Some(rx))
    }
}

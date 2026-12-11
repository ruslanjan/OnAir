// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The receivers of the ham science modes: one type for all sixteen rows, built with the kind. Port of
//! core/src/hamsci/hamsci_rx.cpp (the engine side): the audio kinds take the upper sideband of the channel (USB
//! dial at 0 Hz, 12 kHz) into their decoder; the science kinds take the complex samples. What the C++ panels showed
//! is given as decodes, running text, tables and pictures.

use crate::evt::{EvtKind, EvtMonitor};
use crate::fsk441::Fsk441Decoder;
use crate::iscat::IscatDecoder;
use crate::jt6m::Jt6mDecoder;
use crate::pi4::Pi4Decoder;
use crate::pulsar::{PulsarConfig, PulsarFolder, PulsarResult, TARGETS};
use crate::qrss::QrssGrabber;
use crate::rio::Riometer;
use crate::sid::{STATIONS, SidMonitor};
use crate::throb::ThrobDecoder;
use crate::util::{clean, line_plot, spectrogram};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use rusty_air_sdr_dsp::{Sideband, SsbDemod};
use std::thread::JoinHandle;

/// The audio rate of the digital and grabber kinds (their complex input rate too).
pub const AUDIO_RATE: f64 = 12_000.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Qrss,
    Dfcw,
    Fsk441,
    Iscat,
    Pi4,
    Throb,
    Jt6m,
    Sid,
    Riometer,
    Pulsar,
    Evt(EvtKind),
}

impl Kind {
    pub fn is_audio(self) -> bool {
        matches!(
            self,
            Kind::Qrss
                | Kind::Dfcw
                | Kind::Fsk441
                | Kind::Iscat
                | Kind::Pi4
                | Kind::Throb
                | Kind::Jt6m
        )
    }
}

enum AudioDec {
    Fsk(Fsk441Decoder),
    Jt6m(Box<Jt6mDecoder>),
    Iscat(IscatDecoder),
    Pi4(Pi4Decoder),
    Throb(ThrobDecoder),
    Qrss(Box<QrssGrabber>),
}

struct PulsarRx {
    folder: PulsarFolder,
    worker: Option<JoinHandle<PulsarResult>>,
    result: PulsarResult,
    next: f64,
    reported: bool,
    target: usize,
}

#[allow(clippy::large_enum_variant)] // one per receiver
enum Core {
    Audio {
        demod: SsbDemod,
        audio: Vec<f32>,
        dec: AudioDec,
    },
    Sid(Box<SidMonitor>),
    Rio(Box<Riometer>),
    Pulsar(Box<PulsarRx>),
    Evt(Box<EvtMonitor>),
}

pub struct HamsciRx {
    id: ModeId,
    kind: Kind,
    rate: f64,
    core: Core,
    centre_hz: Hz,
    offset_hz: Hz,
    n: u64,
    next_show: u64,
    level_acc: f64,
    level_n: u64,
    level_db: f32,
    snr_db: Option<f32>,
    decodes: u64,
    /// The lock: the slow modes decode rarely, so it is held for minutes of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    found: String,
    text_sent: String,
    folded: String,
    last_event: bool,
    // settings kept across reset
    qrss_centre: f64,
    qrss_dot: f64,
    dfcw_rev: bool,
    variant: Option<usize>,
    thr_db: f64,
    sid_rise: f64,
    rio_lon: f64,
    rio_thr: f64,
    period_s: f64,
    dm: f64,
}

const ISCAT_VARIANTS: [&str; 3] = ["Auto", "ISCAT-A", "ISCAT-B"];
const THROB_VARIANTS: [&str; 7] = [
    "Auto", "Throb1", "Throb2", "Throb4", "ThrobX1", "ThrobX2", "ThrobX4",
];

mod hamsci_rx;
mod hamsci_rx_impl;

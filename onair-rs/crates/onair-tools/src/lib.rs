// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools: analysis of captured IQ. Signal Lab (blind analysis of an unknown
//! digital signal), Protocol Lab, reception doctor, self-calibration,
//! direction finding, RFI hunter, RF fingerprint, standard detection, image
//! tools and more.
//!
//! Each tool works on an [`capture::IqClip`]: IQ that the
//! [`capture::CaptureTap`] copied from the engine (a bounded buffer), or IQ
//! read from a file. Long work runs on a [`job::Job`] thread.
//!
//! Owned by the platform package `tools` (see `docs/PLATFORM_PLAN.md`).

pub mod capture;
pub mod df;
pub mod doctor;
pub mod fingerprint;
pub mod job;
pub mod protolab;
pub mod rfi;
pub mod selfcal;
pub mod signallab;
pub mod util;

pub use capture::{CaptureBuffer, CaptureKind, CaptureTap, IqClip};
pub use job::Job;

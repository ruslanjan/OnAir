// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wideband: more receivers from one source.
//!
//! An engine tap ([`WideTap`]) copies the source IQ into a bounded queue. A
//! worker thread ([`Wide`]) splits the span with a polyphase filter bank
//! ([`pfb`]) and runs N receivers from `rusty_air_sdr_modes::registry` ([`bank`]),
//! one per channel. Their decodes go back into the engine's decode stream
//! through the `DecodeInjector`. A receiver that panics removes only its
//! own channel.
//!
//! Owned by the platform package `wide` (see `docs/PLATFORM_PLAN.md`).

// `!(x > 0.0)` is on purpose: it is also true for NaN. The DSP loops index
// several arrays with one counter, as the C++ does.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::needless_range_loop)]

pub mod auto;
pub mod bank;
pub mod capture;
pub mod carrierfind;
pub mod channel;
pub mod follow;
pub mod notch;
pub mod pfb;
pub mod quality;
pub mod sigid;
pub mod transponders;
pub mod widespan;
mod worker;

pub use bank::{
    Bank, BankView, ChannelId, ChannelSpec, ChannelState, ChannelView, DecodeOut, FIELD_CHANNEL,
    FIELD_FREQ,
};
pub use worker::{Counters, IqBlock, Msg, Wide, WideConfig, WideStatus, WideTap};

#[cfg(test)]
mod tests;

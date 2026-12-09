// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wideband: more receivers from one source.
//!
//! An engine tap ([`WideTap`]) copies the source IQ into a bounded queue. A
//! worker thread ([`Wide`]) splits the span with a polyphase filter bank
//! ([`pfb`]) and runs N receivers from `onair_modes::registry` ([`bank`]),
//! one per channel. Their decodes go back into the engine's decode stream
//! through the `DecodeInjector`. A receiver that panics removes only its
//! own channel.
//!
//! Owned by the platform package `wide` (see `docs/PLATFORM_PLAN.md`).

pub mod bank;
pub mod capture;
pub mod channel;
pub mod pfb;
pub mod quality;
pub mod sigid;
pub mod transponders;
mod worker;

pub use bank::{
    Bank, BankView, ChannelId, ChannelSpec, ChannelState, ChannelView, DecodeOut, FIELD_CHANNEL,
    FIELD_FREQ,
};
pub use worker::{Counters, IqBlock, Msg, Wide, WideConfig, WideStatus, WideTap};

#[cfg(test)]
mod tests;

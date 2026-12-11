// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generated signals through the receivers.

use crate::links::Profile;
use crate::rx::LinkReceiver;
use crate::tx::{GenCfg, LinkGen};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

mod lora_satellite_pass;
mod psk_demodulator_orders;

pub(crate) use lora_satellite_pass::*;

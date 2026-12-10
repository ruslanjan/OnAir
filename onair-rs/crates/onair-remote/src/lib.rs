// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Network services: the remote-control API and its web page, the WebSocket
//! stream, the rtl_tcp share server, the data feeds, MQTT, the MCP server and
//! the Wireshark output. The `rustyairsdr-server` binary is a headless engine with
//! these services.
//!
//! Owned by the platform package `net` (see `docs/PLATFORM_PLAN.md`). Every
//! listener binds to 127.0.0.1 unless the user asks for the LAN, and every
//! service is off until the user turns it on.

pub mod api;
pub mod bridge;
pub mod feeds;
pub mod feeds_fmt;
pub mod mcp;
pub mod mqtt;
pub mod net;
pub mod policy;
pub mod pskreporter;
pub mod services;
pub mod share;
pub mod swarm;
pub mod wirecap;

pub use bridge::{Bridge, Control, DecodeSink, DeviceEntry};
pub use services::{NetServices, NetSettings, ServiceOptions};

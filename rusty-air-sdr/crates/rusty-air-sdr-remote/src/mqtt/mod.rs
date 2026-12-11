// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MQTT 3.1.1 output (C++ `core/src/integrations/mqtt.cpp` and
//! `integrations.cpp`): each decoded message is published as a JSON object
//! to a topic made from a template (`rustyairsdr/{family}/{sub}/{ident}`).
//!
//! The packet codec is here (no MQTT crate: the async ones need a runtime);
//! the client runs on its own thread with a bounded queue. Off by default;
//! nothing connects until the user gives a broker and turns it on.

use crate::bridge::DecodeSink;
use crate::policy::{Event, json_num, json_string};
use crossbeam_channel::{Receiver, Sender, bounded};
use rusty_air_sdr_core::Decode;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

mod client;
mod packet;

pub use client::event_json;
#[cfg(test)]
use client::read_packet;
pub use packet::{
    check_topic_template, decode_connect, decode_publish, encode_connect, encode_publish,
    expand_topic, frame, get_var_int, parse_packet, put_var_int, topic_name_valid,
};

pub const CONNECT: u8 = 1;
pub const CONNACK: u8 = 2;
pub const PUBLISH: u8 = 3;
pub const PUBACK: u8 = 4;
pub const SUBSCRIBE: u8 = 8;
pub const PINGREQ: u8 = 12;
pub const PINGRESP: u8 = 13;
pub const DISCONNECT: u8 = 14;

/// One packet: type, flags, body.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Packet {
    pub kind: u8,
    pub flags: u8,
    pub body: Vec<u8>,
}

/// The CONNECT options.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ConnectOpts {
    pub client_id: String,
    pub user: String,
    pub password: String,
    pub keep_alive: u16,
    pub clean_session: bool,
    pub will_topic: String,
    pub will_payload: String,
    pub will_retain: bool,
}

// ---------------------------------------------------------------- the client

/// The MQTT settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MqttConfig {
    pub on: bool,
    /// "host" or "host:port" (1883 when no port).
    pub broker: String,
    pub user: String,
    pub password: String,
    /// Empty: "rustyairsdr-<random>".
    pub client_id: String,
    pub topic: String,
    pub retain: bool,
    /// 0 or 1.
    pub qos: u8,
    /// Most messages a second (0: no limit); more are dropped.
    pub max_per_second: u32,
}

struct Worker {
    tx: Sender<Arc<Event>>,
    quit: Arc<AtomicBool>,
    th: Option<JoinHandle<()>>,
}

/// The MQTT output. Add it to a bridge as a [`DecodeSink`].
#[derive(Default)]
pub struct Mqtt {
    w: Mutex<Option<Worker>>,
    state: Arc<Mutex<String>>,
    sent: Arc<AtomicU64>,
    dropped: AtomicU64,
}

#[cfg(test)]
mod tests;

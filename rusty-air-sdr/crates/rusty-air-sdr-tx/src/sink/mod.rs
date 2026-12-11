// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The places a transmission can go that are not a radio (ports of `tx_iqfile.cpp`, `tx_netsink.cpp` and the
//! packet of `tx_iqstream.cpp`): a dummy load (nothing goes out), an IQ file, and an IQ stream on the network.
//! Radios come from `rusty_air_sdr_sdr::open_sink`. All of these are an `rusty_air_sdr_core::Sink`.

use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Sink};
use rusty_air_sdr_source::{IqFormat, IqWriter, write_sigmf_meta};
use std::fs::File;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

mod sinks;
mod sound;

pub use sinks::{file_base_name, file_path, iq_packet, parse_iq_packet_header};
pub use sound::{AudioOut, SoundCardSink, SoundMode, to_frames};

/// Writes at the pace of a sample rate (nothing in a file or a socket does it).
#[derive(Debug, Clone)]
pub struct Pacer {
    rate: f64,
    next: Option<Instant>,
}

/// Counters that the panel reads while the session owns the sink.
#[derive(Debug, Default)]
pub struct SinkCounters {
    pub samples: AtomicU64,
    pub bytes: AtomicU64,
    pub clients: AtomicU64,
    pub dropped: AtomicU64,
}

// ---- dummy load ---------------------------------------------------------------------------------------------------

/// Takes the samples and sends them nowhere: the dry run. Paced at the rate when `paced`.
pub struct DummyLoad {
    rate: f64,
    center: Hz,
    pacer: Option<Pacer>,
    pub counters: Arc<SinkCounters>,
}

// ---- IQ file ------------------------------------------------------------------------------------------------------

/// The formats of the IQ file sink.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FileFormat {
    SigmfCf32,
    SigmfCi16,
    SigmfCi8,
    RawCf32,
    /// Two-channel 16-bit WAV (I left, Q right), with the centre in an `auxi` chunk.
    WavIq16,
}

/// Writes the transmission into an IQ file. No radio is opened.
pub struct IqFileSink {
    path: PathBuf,
    format: FileFormat,
    rate: f64,
    center: Hz,
    description: String,
    writer: Option<IqWriter<BufWriter<File>>>,
    pacer: Option<Pacer>,
    data_bytes: u64,
    pub counters: Arc<SinkCounters>,
}

// ---- network ------------------------------------------------------------------------------------------------------

/// IQ pairs in one packet: 8036 bytes, one UDP datagram that stays under a loopback's size limit.
pub const NET_PAIRS_PER_PACKET: usize = 1000;
/// The default port of the IQ stream.
pub const NET_PORT: u16 = 7355;

/// UDP: send datagrams to an address. TCP: serve on an address; each receiver that connects gets the packets.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum NetMode {
    Udp,
    Tcp,
}

struct TcpClient {
    s: TcpStream,
    out: Vec<u8>,
}

/// The transmission as RustyAirSDR IQ-stream packets over UDP or TCP. A receiver of RustyAirSDR with the "IQ stream" source
/// tunes and decodes it as if it were a radio. Paced at the rate. Loopback (127.0.0.1) by default.
pub struct NetSink {
    rate: f64,
    center: Hz,
    udp: Option<(UdpSocket, SocketAddr)>,
    tcp: Option<(TcpListener, Vec<TcpClient>)>,
    seq: u32,
    pkt: Vec<u8>,
    pacer: Pacer,
    max_pending: usize,
    pub counters: Arc<SinkCounters>,
}

#[cfg(test)]
mod tests;

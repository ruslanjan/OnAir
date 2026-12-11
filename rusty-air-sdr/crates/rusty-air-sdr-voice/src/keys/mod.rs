// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice keys (port of the C++ `voicekeys`): the decryption keys the USER
//! imports so RustyAirSDR can listen to digital-voice channels the user is
//! authorised to hear, the per-call key choice, and the cipher primitives
//! with public specifications.
//!
//! The legal contract of the C++ stays:
//! * Nothing is decrypted by default: only a call that matches a key the
//!   user loaded, and only after the user accepted the notice.
//! * No key search, recovery or brute force. The only "trial" is the
//!   user's own enabled list, in stored order, for a call that carries no
//!   key id.
//! * Keys stay local; they are never logged (`VoiceKey` does not print the
//!   key in `Debug`).
//! * Restricted algorithms (TETRA TEA1-4) are not here.
//!
//! Hytera Basic and Enhanced Privacy follow the open-source decoder DSD-FME
//! (github.com/lwvmobile/dsd-fme, ISC licence, "Copyright (C) 2010 DSD
//! Author" and the DSD-FME authors); checked only against that algorithm.

use aes::cipher::{Block, BlockCipherEncrypt, KeyInit};
use std::sync::Mutex;

mod crypto;
mod parse;

pub use crypto::{
    aes_ofb_keystream, des_ofb_keystream, hytera_bp_frame_keystream, hytera_enhanced_keystream,
    hytera_is_silence, hytera_is_zero_frame, xor_bits, xor_bytes,
};
pub use parse::{parse_csv, parse_key_hex};

/// The protocol a key is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Protocol {
    #[default]
    Any,
    Dmr,
    P25,
    Nxdn,
    Dpmr,
    Zigbee,
    ZWave,
    WiSun,
    WMBus,
    LoRaWan,
    EspNow,
    Thread,
    Meshtastic,
    MeshCore,
}

/// The cipher families RustyAirSDR can apply with a user key (public ones only).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Algorithm {
    #[default]
    None,
    /// RC4 / ARCFOUR keystream (P25 ADP).
    Rc4,
    /// Single DES in OFB (P25 DES-OFB).
    DesOfb,
    Aes128Ofb,
    Aes256Ofb,
    /// 15-bit LFSR scrambler (NXDN, dPMR).
    Scrambler,
    /// Hytera Basic Privacy (DMR; not an ETSI standard).
    HyteraBp,
    /// The user's own mesh node private key.
    MeshPrivKey,
    /// Hytera Enhanced Privacy (DMR; not an ETSI standard).
    HyteraEnhanced,
}

/// One user key. Association fields are optional (None: not used to match).
#[derive(Clone, PartialEq, Default)]
pub struct VoiceKey {
    pub name: String,
    pub protocol: Protocol,
    pub algorithm: Algorithm,
    pub key: Vec<u8>,
    pub enabled: bool,
    pub key_id: Option<i64>,
    pub alg_id: Option<i64>,
    pub talkgroup: Option<i64>,
    pub unit_id: Option<i64>,
    pub nac: Option<i64>,
    pub colour_code: Option<i64>,
}

/// The call's identifying fields, as much as the receiver knows.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CallKeyInfo {
    pub protocol: Protocol,
    pub key_id: Option<i64>,
    pub alg_id: Option<i64>,
    pub nac: Option<i64>,
    pub colour_code: Option<i64>,
    pub talkgroup: Option<i64>,
    pub unit_id: Option<i64>,
}

/// The user's keys. Thread-safe; receivers only read.
#[derive(Debug, Default)]
pub struct KeyStore {
    inner: Mutex<(Vec<VoiceKey>, bool)>,
}

// ---------------------------------------------------------------- ciphers

/// RC4 / ARCFOUR keystream.
#[derive(Clone)]
pub struct Rc4 {
    s: [u8; 256],
    i: u8,
    j: u8,
}

/// The 15-bit scrambler (x^15 + x^14 + 1) of NXDN and dPMR.
#[derive(Debug, Clone, Copy)]
pub struct Lfsr15 {
    st: u16,
}

// ---------------------------------------------------------------- Hytera

pub const HYTERA_FRAMES_PER_SUPERFRAME: usize = 18;
const SILENCE56: u64 = 0x00F8_01A9_9F8C_E080; // AMBE+2 silence vector (49 bits used)

/// Which Hytera privacy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HyteraKind {
    Basic,
    Enhanced,
}

/// Per-call helper: feed the frames of a superframe in order.
pub struct HyteraDecryptor {
    kind: HyteraKind,
    key: Vec<u8>,
    ok: bool,
    mi: [u8; 5],
    ks: [u8; 135],
    frame: usize,
    bit_pos: usize,
}

#[cfg(test)]
mod tests;

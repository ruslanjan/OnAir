// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes on IEEE 802.15.4 and other low-power IoT radios: Zigbee / 802.15.4 and Thread (2.4 GHz O-QPSK and the
//! sub-GHz BPSK PHYs). Receive only; nothing is decrypted beyond what the C++ app does.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

pub mod flipper;
pub mod ieee154;
pub mod loraraw;
pub mod lrfhss;
pub mod sidewalk;
pub mod sigfox;
pub mod util;
pub mod whart;
pub mod wisun;

const MESH: &str = "Mesh & LoRa";

pub const ZIGBEE: ModeId = ModeId("zigbee");
pub const THREAD: ModeId = ModeId("thread");
/// The 802.15.4 receivers run at 4 Msps (one 2 MHz channel; the sub-GHz BPSK channels fit too).
pub const IEEE154_RATE: f64 = 4.0e6;

fn zigbee_rx() -> Box<dyn Receiver> {
    Box::new(ieee154::rx::Ieee154Receiver::new(
        ZIGBEE,
        false,
        IEEE154_RATE,
    ))
}
fn zigbee_gen() -> Box<dyn Generator> {
    let cfg = ieee154::testsig::GenConfig::new(IEEE154_RATE, ieee154::testsig::zigbee_schedule());
    Box::new(ieee154::testsig::Ieee154Gen::new(ZIGBEE, cfg))
}
fn thread_rx() -> Box<dyn Receiver> {
    Box::new(ieee154::rx::Ieee154Receiver::new(
        THREAD,
        true,
        IEEE154_RATE,
    ))
}
fn thread_gen() -> Box<dyn Generator> {
    let cfg = ieee154::testsig::GenConfig::new(IEEE154_RATE, ieee154::testsig::thread_schedule());
    Box::new(ieee154::testsig::Ieee154Gen::new(THREAD, cfg))
}

pub const WHART: ModeId = ModeId("whart");
/// WirelessHART: a 20 Msps window at 2440 MHz holds channels 17 - 19 whole.
pub const WHART_RATE: f64 = 20.0e6;
pub const WHART_CENTER: f64 = 2440.0e6;

fn whart_rx() -> Box<dyn Receiver> {
    Box::new(whart::rx::WhartReceiver::new(WHART, WHART_RATE))
}
fn whart_gen() -> Box<dyn Generator> {
    let ch = whart::rx::WhartReceiver::channels_for(WHART_RATE, WHART_CENTER, 0xFFFF);
    let (a, b) = (
        ch.first().map_or(11, |c| c.0),
        ch.last().map_or(25, |c| c.0),
    );
    let cfg = whart::testsig::WhartGenConfig::new(
        WHART_RATE,
        WHART_CENTER,
        whart::testsig::schedule(a, b),
    );
    Box::new(whart::testsig::WhartGen::new(WHART, cfg))
}

pub const SIGFOX: ModeId = ModeId("sigfox");
/// Sigfox: the 200 kHz macro channel at 400 ksps (the receiver watches +-98 kHz).
pub const SIGFOX_RATE: f64 = 400.0e3;

fn sigfox_rx() -> Box<dyn Receiver> {
    Box::new(sigfox::rx::SigfoxReceiver::new(SIGFOX, SIGFOX_RATE))
}
fn sigfox_gen() -> Box<dyn Generator> {
    Box::new(sigfox::testsig::SigfoxGen::new(
        SIGFOX,
        sigfox::testsig::SigfoxGenConfig::new(SIGFOX_RATE),
    ))
}

pub const SIDEWALK: ModeId = ModeId("sidewalk");
/// Amazon Sidewalk: 2 Msps at 915 MHz holds nine 200 kHz channels.
pub const SIDEWALK_RATE: f64 = 2.0e6;
pub const SIDEWALK_CENTER: f64 = 915.0e6;

fn sidewalk_rx() -> Box<dyn Receiver> {
    Box::new(sidewalk::rx::SidewalkReceiver::new(SIDEWALK, SIDEWALK_RATE))
}
fn sidewalk_gen() -> Box<dyn Generator> {
    Box::new(sidewalk::testsig::SidewalkGen::new(
        SIDEWALK,
        SIDEWALK_RATE,
        30.0,
        0.0,
        1,
    ))
}

pub const FLIPPER: ModeId = ModeId("flipper_chat");
/// Flipper chat: the channel at 200 ksps (the receiver's own channel rate).
pub const FLIPPER_RATE: f64 = 200.0e3;

fn flipper_rx() -> Box<dyn Receiver> {
    Box::new(flipper::rx::FlipperReceiver::new(FLIPPER, FLIPPER_RATE))
}
fn flipper_gen() -> Box<dyn Generator> {
    Box::new(flipper::testsig::FlipperGen::new(
        FLIPPER,
        FLIPPER_RATE,
        30.0,
        0.0,
        1,
    ))
}

pub const LORARAW: ModeId = ModeId("lora_raw");
/// LoRa (raw): 1.2 Msps holds a 500 kHz channel at 0 Hz.
pub const LORARAW_RATE: f64 = 1.2e6;

fn loraraw_rx() -> Box<dyn Receiver> {
    Box::new(loraraw::rx::LoraRawReceiver::new(LORARAW, LORARAW_RATE))
}
fn loraraw_gen() -> Box<dyn Generator> {
    let c = loraraw::testsig::GenConfig::new(LORARAW_RATE, loraraw::testsig::schedule(0x12));
    Box::new(loraraw::testsig::LoraRawGen::new(LORARAW, c))
}

pub const LRFHSS: ModeId = ModeId("lr_fhss");
/// LR-FHSS: 4096 x 488.28125 Hz = 2 Msps, one FFT bin per symbol rate; the 1523 kHz channel fits.
pub const LRFHSS_RATE: f64 = 2.0e6;

fn lrfhss_rx() -> Box<dyn Receiver> {
    Box::new(lrfhss::rx::LrfhssReceiver::new(LRFHSS, LRFHSS_RATE))
}
fn lrfhss_gen() -> Box<dyn Generator> {
    Box::new(lrfhss::testsig::LrfhssGen::new(
        LRFHSS,
        lrfhss::testsig::GenConfig::new(LRFHSS_RATE),
    ))
}

pub const WISUN: ModeId = ModeId("wisun");
/// Wi-SUN FAN: 20 Msps at 921.5 MHz covers the whole 915 - 928 MHz band (the nodes hop over every channel).
pub const WISUN_RATE: f64 = 20.0e6;
pub const WISUN_CENTER: f64 = 921.5e6;

fn wisun_rx() -> Box<dyn Receiver> {
    Box::new(wisun::rx::WisunReceiver::new(
        WISUN,
        WISUN_RATE,
        WISUN_CENTER,
    ))
}
fn wisun_gen() -> Box<dyn Generator> {
    let frames = wisun::testsig::test_schedule(WISUN_CENTER / 1e6, 6.0);
    Box::new(wisun::testsig::WisunGen::new(
        WISUN,
        wisun::testsig::GenConfig::new(WISUN_RATE, WISUN_CENTER / 1e6, frames),
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: ZIGBEE,
            name: "Zigbee / 802.15.4",
            group: MESH,
            blurb: "Zigbee / 802.15.4: networks and devices from the headers every sniffer sees (receive only, no decryption; needs a fast 2.4 GHz radio)",
            default_frequency: 2405.0e6,
            sample_rate: IEEE154_RATE,
            source_rate: IEEE154_RATE,
            bandwidth: 2.0e6,
            band_center: 0.0,
            audio: false,
            keys: "zigbee 802.15.4 ieee 802154 thread zigbee3 zha hue ikea tradfri aqara xiaomi lumi smartthings pan coordinator router o-qpsk 2405 2.4 ghz iot sensor smart home mesh channel 11 15 20 25 26 beacon 868 915 bpsk",
        },
        receiver: zigbee_rx,
        generator: Some(zigbee_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: THREAD,
            name: "Thread",
            group: MESH,
            blurb: "Thread: networks and devices from beacons and 802.15.4 headers, 6LoWPAN where sent in the clear (receive only, encrypted traffic is shown as encrypted; needs a fast 2.4 GHz radio)",
            default_frequency: 2405.0e6,
            sample_rate: IEEE154_RATE,
            source_rate: IEEE154_RATE,
            bandwidth: 2.0e6,
            band_center: 0.0,
            audio: false,
            keys: "thread openthread matter 802.15.4 ieee 802154 6lowpan mle meshcop border router nest google apple homepod eero smart home mesh ipv6 network name o-qpsk 2405 2.4 ghz iot sensor channel 11 15 20 25 26 beacon",
        },
        receiver: thread_rx,
        generator: Some(thread_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: WHART,
            name: "WirelessHART",
            group: MESH,
            blurb: "WirelessHART: networks, devices and packet types from the link and network headers (payloads encrypted)",
            default_frequency: WHART_CENTER,
            sample_rate: WHART_RATE,
            source_rate: WHART_RATE,
            bandwidth: 20.0e6,
            band_center: 0.0,
            audio: false,
            keys: "whart wirelesshart hart iec 62591 industrial process control wireless mesh 802.15.4 2.4 ghz network id nickname eui-64 advertise isa100 emerson",
        },
        receiver: whart_rx,
        generator: Some(whart_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: SIGFOX,
            name: "Sigfox",
            group: MESH,
            blurb: "Sigfox: uplink device IDs, counters and payloads at 868 / 902 MHz (receive only, no keys)",
            default_frequency: 868.130e6,
            sample_rate: SIGFOX_RATE,
            source_rate: 1.024e6,
            bandwidth: 200.0e3,
            band_center: 0.0,
            audio: false,
            keys: "sigfox 0g unb ultra narrow band ultra-narrowband dbpsk d-bpsk 100 bps 600 bps rc1 rc2 rc3 rc4 rc5 rc6 868.13 868.130 902.2 902.200 920.8 923.2 865.2 lpwan iot uplink device id sequence counter payload",
        },
        receiver: sigfox_rx,
        generator: Some(sigfox_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: SIDEWALK,
            name: "Amazon Sidewalk",
            group: MESH,
            blurb: "Amazon Sidewalk: gateway beacons and data frame headers on every 200 kHz FSK channel of the capture (receive only, payloads encrypted)",
            default_frequency: SIDEWALK_CENTER,
            sample_rate: SIDEWALK_RATE,
            source_rate: SIDEWALK_RATE,
            bandwidth: 1.8e6,
            band_center: 0.0,
            audio: false,
            keys: "amazon sidewalk echo ring tile 900 mhz 915 fsk gfsk 50 kbit beacon gateway iot",
        },
        receiver: sidewalk_rx,
        generator: Some(sidewalk_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: FLIPPER,
            name: "Flipper Zero Sub-GHz chat",
            group: MESH,
            blurb: "Flipper Zero Sub-GHz chat: the lines Flippers send on 433.92 MHz, plain or AES-encrypted with your chat password (receive only here)",
            default_frequency: flipper::proto::DEFAULT_HZ,
            sample_rate: FLIPPER_RATE,
            source_rate: 2.0e6,
            bandwidth: 100.0e3,
            band_center: 0.0,
            audio: false,
            keys: "flipper zero flipperzero esubghz esubghz_chat enhanced sub-ghz subghz chat cc1101 gfsk 433 433.92 315 868 915 text message aes gcm password key",
        },
        receiver: flipper_rx,
        generator: Some(flipper_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: LORARAW,
            name: "LoRa (raw)",
            group: MESH,
            blurb: "LoRa (raw): point-to-point LoRa frames as hex and text, SF / bandwidth set or searched (receive only, no decryption)",
            default_frequency: 868.1e6,
            sample_rate: LORARAW_RATE,
            source_rate: 2.0e6,
            bandwidth: 250.0e3,
            band_center: 0.0,
            audio: false,
            keys: "lora raw p2p point to point sx127x sx126x sx1276 sx1262 rfm95 ra-02 chirp spread spectrum css 433 868 915 eu868 us915 sf7 sf12 spreading factor implicit header sync word 0x12 arduino esp32 heltec ttgo",
        },
        receiver: loraraw_rx,
        generator: Some(loraraw_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: LRFHSS,
            name: "LR-FHSS",
            group: MESH,
            blurb: "LR-FHSS: LoRaWAN long-range frequency-hopping uplinks (GMSK 488 bit/s hopping over 137 / 336 / 1523 kHz): headers, hop sequence, payload and the LoRaWAN header",
            default_frequency: 868.3e6,
            sample_rate: LRFHSS_RATE,
            source_rate: LRFHSS_RATE,
            bandwidth: 1.6e6,
            band_center: 0.0,
            audio: false,
            keys: "lr-fhss lrfhss lora fhss frequency hopping semtech lorawan lr1110 lr1120 sx1261 sx1262 satellite iot eu868 us915 dr8 dr9 dr10 dr11 dr5 dr6 gmsk 868 915 uplink",
        },
        receiver: lrfhss_rx,
        generator: Some(lrfhss_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: WISUN,
            name: "Wi-SUN FAN",
            group: MESH,
            blurb: "Wi-SUN FAN: smart meter and street light networks (802.15.4g SUN FSK): PANs, nodes, schedules, joins and links from every channel at once (receive only, no decryption)",
            default_frequency: WISUN_CENTER,
            sample_rate: WISUN_RATE,
            source_rate: WISUN_RATE,
            bandwidth: 18.0e6,
            band_center: 0.0,
            audio: false,
            keys: "wi-sun wisun fan field area network smart meter street light 802.15.4g sun fsk itron landis gyr silicon labs ti pan advert eapol border router anz 915 920 902 868 863 utility ami",
        },
        receiver: wisun_rx,
        generator: Some(wisun_gen),
    },
];

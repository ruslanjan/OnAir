// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: ham science and slow / scatter amateur modes (C++ core/src/hamsci). Measurement monitors (Schumann
//! resonances, whistlers and tweeks, Radio Jove, e-CALLISTO style bursts, SuperSID, riometer, pulsar folding, Moon
//! echo test, beacon openings), slow-CW grabbers (QRSS, DFCW) and the text modes FSK441, JT6M, ISCAT, PI4 and Throb.
// The DSP is ported index by index from the C++: indexed loops keep it comparable line by line.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod evt;
pub mod evt_gen;
pub mod fsk441;
pub mod iscat;
pub mod jt6m;
pub mod pi4;
pub mod pulsar;
pub mod qrss;
pub mod rio;
pub mod rx;
pub mod sid;
pub mod signal;
pub mod throb;
pub mod util;

#[cfg(test)]
mod tests;

use evt::EvtKind;
use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};
use rx::Kind;

macro_rules! mode {
    ($id:literal, $name:literal, $group:literal, $blurb:literal, $keys:literal, $kind:expr, $freq:expr, $rate:expr,
     $src:expr, $bw:expr, $centre:expr) => {
        ModeDef {
            info: ModeInfo {
                id: ModeId($id),
                name: $name,
                group: $group,
                blurb: $blurb,
                default_frequency: $freq,
                sample_rate: $rate,
                source_rate: $src,
                bandwidth: $bw,
                band_center: $centre,
                audio: false,
                keys: $keys,
            },
            receiver: || -> Box<dyn Receiver> {
                Box::new(rx::HamsciRx::new(ModeId($id), $kind, $rate))
            },
            generator: Some(|| -> Box<dyn Generator> {
                Box::new(signal::HamsciGen::new(
                    ModeId($id),
                    $kind,
                    $rate,
                    &signal::GenOptions::default(),
                ))
            }),
        }
    };
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    mode!(
        "schumann_resonance_monitor",
        "Schumann resonance monitor",
        "Science & Sensing",
        "Schumann resonances: the Earth-ionosphere cavity rings at about 7.83, 14.1, 20.3, 26.3 and 32.5 Hz, driven by lightning worldwide. A spectrogram of 3 - 45 Hz, a five minute average spectrum with the five peaks marked (frequency, height over the baseline, Q), the fundamental over the day, and a list of ELF transients with times and strengths. Needs an ELF input: a magnetic-field coil and sound card or ADC (a radio cannot hear 8 Hz). Receive only. Tested on simulated signals only",
        "schumann resonance elf 7.83 magnetometer coil earth ionosphere cavity lightning global thunderstorm q-burst",
        Kind::Evt(EvtKind::Schumann),
        0.0,
        2000.0,
        48000.0,
        90.0,
        0.0
    ),
    mode!(
        "whistler_and_tweek_detector",
        "Whistler and tweek detector",
        "Science & Sensing",
        "Whistlers and tweeks in a VLF audio recording (1 - 10 kHz): whistlers are descending tones that follow t = t0 + D / sqrt(f), found by a path search over the dispersion D; tweeks are the ringing of the Earth-ionosphere waveguide after a lightning impulse, a short ridge near 1.8 kHz (or a multiple). A spectrogram, an event list with time, dispersion or ridge frequency, strength, and sferics per minute. Needs a VLF receiver or antenna into a sound card. Receive only. Tested on simulated signals only",
        "whistler tweek vlf dawn chorus sferic lightning magnetosphere dispersion audio inspire",
        Kind::Evt(EvtKind::Whistler),
        0.0,
        24000.0,
        48000.0,
        19000.0,
        0.0
    ),
    mode!(
        "radio_jove",
        "Radio Jove",
        "Science & Sensing",
        "Radio Jove: Jupiter, the Sun and the galactic background around 20.1 MHz (the project's frequency, inside the Jupiter decametric band and above the ionospheric cut-off). A spectrogram of the capture with narrowband interference ignored, broadband bursts counted with time, duration, strength and width, the background level over the day (galactic noise). Needs an HF-capable radio and an antenna for 20 MHz (a dipole pair as in the Radio Jove kit, or an active loop). Receive only. Tested on simulated signals only",
        "radio jove jupiter io decametric sun solar burst galactic noise 20.1 mhz 20 radio astronomy nasa spectrograph",
        Kind::Evt(EvtKind::Jove),
        20100000.0,
        2000000.0,
        2000000.0,
        2000000.0,
        0.0
    ),
    mode!(
        "e_callisto_solar_bursts",
        "e-CALLISTO solar bursts",
        "Science & Sensing",
        "Solar radio bursts in the style of the e-CALLISTO network (45 - 870 MHz, 62.5 kHz frequency steps, 0.25 s rows): a spectrogram of one capture of the radio, bursts as events with start, duration, strength, bandwidth and drift rate (MHz per second, from the sloping ridge of the burst), the background over the day. One capture covers only a few MHz: the CALLISTO spectrometer sweeps 200 channels per sweep over the whole band and this mode does not (it does not write CALLISTO FITS files either). Receive only. Tested on simulated signals only",
        "callisto e-callisto solar radio burst type ii type iii spectrometer fits sun flare cme drift 45 870 mhz heliophysics",
        Kind::Evt(EvtKind::Callisto),
        200000000.0,
        2000000.0,
        2000000.0,
        2000000.0,
        0.0
    ),
    mode!(
        "supersid_vlf",
        "SuperSID (VLF)",
        "Science & Sensing",
        "SuperSID: the strength of the VLF navy transmitters (NAA, NLK, NPM, NWC, DHO38, GQD, HWU, ICV ...) from a VLF-capable radio, one value per 5 s, and a mark when a station jumps within ten minutes: the signature of a solar flare in the lower ionosphere",
        "supersid sid vlf solar flare sudden ionospheric disturbance naa nlk npm nwc dho38 gqd hwu icv ionosphere stanford",
        Kind::Sid,
        22000.0,
        48000.0,
        250000.0,
        40000.0,
        0.0
    ),
    mode!(
        "riometer",
        "Riometer",
        "Science & Sensing",
        "Riometer: cosmic radio noise near 30 MHz measured with interference rejected, compared with a quiet-day curve per sidereal hour, so that ionospheric absorption (a geomagnetic or particle event) shows in dB. Needs a fixed-gain receiver, an antenna looking up and one to two days to build the curve",
        "riometer cosmic noise absorption ionosphere aurora geomagnetic storm sidereal quiet day curve 30 mhz",
        Kind::Riometer,
        30000000.0,
        48000.0,
        2000000.0,
        43000.0,
        0.0
    ),
    mode!(
        "pulsar_folding",
        "Pulsar folding",
        "Science & Sensing",
        "Pulsar detection: a filter bank, incoherent dedispersion and folding at the period of a chosen pulsar (B0329+54, B0950+08, B1133+16, Crab, Vela ...), with the S/N, a profile and a plain statement of the antenna it needs: about a square metre of effective area with a low-noise amplifier, not a whip",
        "pulsar folding dedispersion radio astronomy b0329 crab vela dm period profile dish 408 mhz 1420",
        Kind::Pulsar,
        408000000.0,
        2400000.0,
        2400000.0,
        2400000.0,
        0.0
    ),
    mode!(
        "qrss_grabber",
        "QRSS grabber",
        "Amateur - Weak Signal",
        "QRSS slow Morse (dots of 1 to 120 s): a spectrogram of the narrow window around the keyed tone and the text read from it. The tone and the element length are found automatically; both can be set under Advanced",
        "qrss slow cw morse grabber spectrogram low power lf 136 10140 30m amateur",
        Kind::Qrss,
        10140000.0,
        12000.0,
        2400000.0,
        200.0,
        1000.0
    ),
    mode!(
        "dfcw_grabber",
        "DFCW grabber",
        "Amateur - Weak Signal",
        "DFCW dual-frequency slow Morse: all elements are the same length, dots on one frequency and dashes on a second one, with a gap between letters. Spectrogram of the keyed tone and the decoded text",
        "dfcw dual frequency cw slow morse grabber spectrogram lf 136 137 amateur",
        Kind::Dfcw,
        137500.0,
        12000.0,
        2400000.0,
        200.0,
        1000.0
    ),
    mode!(
        "fsk441",
        "FSK441",
        "Amateur - Weak Signal",
        "FSK441 meteor scatter (4 tones at 882 / 1323 / 1764 / 2205 Hz, 441 baud, three tones per character): finds the short pings above the noise, the tuning error and the dit timing, and prints what is in them",
        "fsk441 meteor scatter wsjt ping 144 50 6m 2m amateur",
        Kind::Fsk441,
        144140000.0,
        12000.0,
        2400000.0,
        2800.0,
        1500.0
    ),
    mode!(
        "jt6m",
        "JT6M",
        "Amateur - Weak Signal",
        "JT6M 6 m scatter (44 tones 21.5 Hz apart from 1076.66 Hz, 21.5 baud, a sync tone every third symbol): finds the pings, the tuning error and the frame timing, lists the characters of each ping and folds a long signal into its repeating message",
        "jt6m wsjt 6m 50 meteor scatter ionoscatter ping amateur",
        Kind::Jt6m,
        50230000.0,
        12000.0,
        2400000.0,
        2800.0,
        1500.0
    ),
    mode!(
        "moon_echo_eme_test",
        "Moon echo (EME) test",
        "Amateur - Weak Signal",
        "Moon-echo test: finds your own keyed carrier (a pulse of 1 s or more) and looks 2.3 - 2.85 s later for the echo from the Moon, anywhere within +-500 Hz (the Doppler shift at 144 MHz reaches about +-440 Hz). Per pulse: delay, Doppler shift, level (below your carrier and over the noise) and spread (libration). A spectrogram around the carrier, an event list. The transmitter is yours and is not controlled here; pulses should be 10 s apart or more. Receive only. Tested on simulated signals only",
        "eme moon echo moonbounce earth moon earth test 144 432 1296 libration doppler delay 2.5 s",
        Kind::Evt(EvtKind::Eme),
        144000000.0,
        8000.0,
        250000.0,
        1000.0,
        0.0
    ),
    mode!(
        "aurora_es_tep_beacons",
        "Aurora / Es / TEP beacons",
        "Amateur - Weak Signal",
        "Beacon event log for VHF and up: a carrier at the tuned frequency is followed in a +-1 kHz window and every opening is logged with start, duration, peak S/N, Doppler width and shift, and flutter. The kind is named by the signal's character only: a Doppler-spread signal as aurora-like, a fluttering carrier as TEP or scatter-like, a steady carrier as sporadic-E-like; the path itself is not proven. A spectrogram. Receive only. Tested on simulated signals only",
        "aurora sporadic e es tep trans equatorial beacon propagation opening vhf 50 70 144 beacon log doppler spread flutter 6m 2m",
        Kind::Evt(EvtKind::Aurora),
        50000000.0,
        8000.0,
        250000.0,
        2000.0,
        0.0
    ),
    mode!(
        "iscat",
        "ISCAT",
        "Amateur - Weak Signal",
        "ISCAT-A and ISCAT-B (WSJT, 42 tones, 24-symbol frames with Costas sync and length symbols) for scatter and aircraft scatter: variant, tuning error and message are found automatically",
        "iscat wsjt scatter aircraft 42 tone costas amateur",
        Kind::Iscat,
        144140000.0,
        12000.0,
        2400000.0,
        2800.0,
        1500.0
    ),
    mode!(
        "pi4",
        "PI4",
        "Amateur - Weak Signal",
        "PI4 (PA0NHC, 4-FSK, 146 symbols of 186 ms, a rate 1/2 K = 32 code, 8 characters): the microwave beacon mode of the 10 GHz and 24 GHz bands; sync, frequency and message are found automatically. A converter brings the band to the radio",
        "pi4 pa0nhc microwave beacon 10 ghz 24 ghz 4fsk jt4 wspr amateur",
        Kind::Pi4,
        1296000000.0,
        12000.0,
        2400000.0,
        2800.0,
        1500.0
    ),
    mode!(
        "throb",
        "Throb",
        "Amateur - Text Modes",
        "Throb and ThrobX (one or two tones at a time out of 9 or 11, symbols of 1, 0.5 or 0.25 s): the tone comb, the variant and the timing are found automatically and the text is printed as it comes",
        "throb throbx fldigi two tone keyboard hf amateur digital",
        Kind::Throb,
        14075000.0,
        12000.0,
        2400000.0,
        2800.0,
        1500.0
    ),
];

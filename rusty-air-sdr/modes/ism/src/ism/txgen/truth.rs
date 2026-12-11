// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! The expected reading of each device.

use super::*;

/// What the receiver must read from transmission `k` of a device: model, id, one field and its tolerance.
pub struct Truth {
    pub model: &'static str,
    pub id: &'static str,
    pub field: &'static str,
    pub value: f64,
    pub tol: f64,
}

pub fn truth(p: Tx, k: i32) -> Truth {
    let kf = (k % 2) as f64;
    let t = |model, id, field, value, tol| Truth {
        model,
        id,
        field,
        value,
        tol,
    };
    match p {
        Tx::Nexus => t("Nexus-TH", "90", "Temperature", nexus_t(k), 0.05),
        Tx::Tx141th => t("LaCrosse-TX141THBv2", "3c", "Temperature", tx141_t(k), 0.05),
        Tx::AcuriteTower => t("Acurite-Tower", "4660", "Temperature", acu_t(k), 0.05),
        Tx::Wh1080 => t("Fineoffset-WHx080", "123", "Temperature", wh1080_t(k), 0.05),
        Tx::F007th => t(
            "Ambientweather-F007TH",
            "156",
            "Temperature",
            f007_f(k),
            0.05,
        ),
        Tx::OregonV3 => t("Oregon-THGR810", "165", "Temperature", os3_t(k), 0.05),
        Tx::OregonV21 => t("Oregon-THGR228N", "62", "Temperature", os21_t(k), 0.05),
        Tx::Schrader => t("Schrader", "1A2B3C4", "Pressure", (92.0 + kf) * 2.5, 0.01),
        Tx::Ev1527 => t("Generic-Remote", "23100", "Command", 129.0, 0.01),
        Tx::Toyota => t(
            "Toyota",
            "a1b2c3d4",
            "Pressure",
            (156.0 + kf) * 0.25 - 7.0,
            0.01,
        ),
        Tx::Renault => t("Renault", "c0ffee", "Pressure", (333.0 + kf) * 0.75, 0.01),
        Tx::Ford => t("Ford", "12ab34cd", "Pressure", (140.0 + kf) * 0.25, 0.01),
        Tx::Efergy => t(
            "Efergy-e2CT",
            "1234",
            "Current",
            (((0x58 + (k % 2)) << 8) as f64) / 4096.0,
            0.001,
        ),
        Tx::CurrentCost => t("CurrentCost-TX", "1957", "Power 0", 1234.0 + kf, 0.01),
        Tx::Bresser6in1 => t(
            "Bresser-6in1",
            "12345678",
            "Temperature",
            15.6 + 0.1 * (k % 3) as f64,
            0.05,
        ),
        Tx::Bresser5in1 => t("Bresser-5in1", "108", "Temperature", 8.7 + 0.1 * kf, 0.05),
        Tx::Tx29 => t(
            "LaCrosse-TX29IT",
            "43",
            "Temperature",
            21.7 + 0.1 * kf,
            0.05,
        ),
        Tx::Wh24 => t(
            "Fineoffset-WH24",
            "191",
            "Temperature",
            11.8 + 0.1 * kf,
            0.05,
        ),
        Tx::MbusT => t("Wireless-MBus", "12345678", "Version", 27.0, 0.01),
        Tx::KnxRf => t("KNX-RF", "000102030405", "Hop count", 3.0, 0.01),
        Tx::HomeMatic => t(
            "HomeMatic-BidCoS",
            "1A2B3C",
            "Temperature",
            19.5 + 0.1 * kf,
            0.05,
        ),
        Tx::EnOcean => t("EnOcean-ERP1", "01801234", "Repeaters", 1.0, 0.01),
        Tx::Dash7 => t("DASH7", "4041424344454647", "EIRP", 10.0, 0.01),
        Tx::ZwaveR1 => t(
            "Z-Wave-R1",
            "C0FFEE01:2",
            "Command Class",
            0x25 as f64,
            0.01,
        ),
        Tx::ZwaveR2 => t(
            "Z-Wave-R2",
            "DEADBEEF:7",
            "Temperature",
            21.5 + 0.1 * kf,
            0.05,
        ),
        Tx::ZwaveR3 => t("Z-Wave-R3", "12345678:9", "Power", 1234.5 + 0.1 * kf, 0.05),
        Tx::X10Rf => t(
            "X10-RF",
            "5",
            "Command code",
            if k % 2 != 0 { 96.0 } else { 64.0 },
            0.01,
        ),
        Tx::Insteon => t("Insteon", "2B7811", "Cmd1", 0x11 as f64 + 2.0 * kf, 0.01),
        Tx::Infactory => t(
            "inFactory-TH",
            "92",
            "Temperature",
            (70.2 + 0.1 * kf - 32.0) / 1.8,
            0.05,
        ),
        Tx::Wh31e => t(
            "AmbientWeather-WH31E",
            "195",
            "Temperature",
            6.9 + 0.1 * kf,
            0.05,
        ),
        Tx::Nissan => t("Nissan", "abc123", "Pressure", 32.0 + 0.25 * kf, 0.01),
        Tx::GmTpms => t(
            "GM-Aftermarket",
            "2018056038",
            "Temperature",
            23.0 + kf,
            0.01,
        ),
        Tx::EfergyOptical => t("Efergy-Optical", "6699", "Pulse count", 12.0 + kf, 0.01),
        Tx::Emt7110 => t("ESIC-EMT7110", "12345678", "Power", 230.5 + 0.5 * kf, 0.01),
        Tx::ScmPlus => t("SCMplus", "68211547", "Consumption", 6883.0 + kf, 0.01),
        Tx::Davis => t(
            "Davis-VantagePro2",
            "3",
            "Temperature",
            ((721.0 + kf) / 10.0 - 32.0) / 1.8,
            0.05,
        ),
    }
}

/// True when `r` is the reading the generator sent as transmission `k` of `p`.
pub fn truth_matches(r: &Reading, p: Tx, k: i32) -> bool {
    let t = truth(p, k);
    r.model == t.model
        && r.id == t.id
        && r.fields
            .iter()
            .any(|f| f.name == t.field && (f.value - t.value).abs() <= t.tol)
}

/// The usual FSK deviation of a device.
pub(super) fn default_dev(p: Tx) -> f64 {
    match p {
        Tx::Davis => 5e3,
        Tx::MbusT | Tx::KnxRf | Tx::Dash7 => 50e3,
        Tx::ZwaveR1 | Tx::ZwaveR2 | Tx::HomeMatic | Tx::Efergy | Tx::CurrentCost => 20e3,
        Tx::ZwaveR3 => 29e3,
        Tx::Bresser6in1 | Tx::Bresser5in1 => 40e3,
        _ => 30e3,
    }
}

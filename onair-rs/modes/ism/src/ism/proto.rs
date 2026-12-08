// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors: the protocol layer. A burst arrives as a train of pulses with their lengths in microseconds; every device
//! protocol slices it its own way (PWM, PPM, Manchester, NRZ) into rows of bits and checks them.
//!
//! The formats follow rtl_433 (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>, src/devices/*.c, and its
//! pulse_slicer.c / bitbuffer.c for the slicing): every decoder names the rtl_433 file it was written from, and the timings of
//! the table below are the r_device values of those files. A reading leaves this layer only when its CRC, checksum or (for the
//! few protocols without one) the repetition and constant-bit checks that rtl_433 uses have passed.
//! Port of core/src/ism/ism_proto.cpp.

use super::bits::Bits;
use super::slice::{Pulse, Timing, Train, slice_mc_zero, slice_pcm, slice_ppm, slice_pwm};
use super::{dec_39, dec_energy, dec_iot, dec_misc, dec_more, dec_tpms, dec_weather};

/// One value of a reading.
#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    pub name: String,
    pub unit: &'static str,
    pub value: f64,
    pub decimals: usize,
    /// Shown instead of the number when not empty.
    pub text: String,
}

impl Field {
    pub fn show(&self) -> String {
        if !self.text.is_empty() {
            return self.text.clone();
        }
        let v = format!("{:.*}", self.decimals, self.value);
        if self.unit.is_empty() {
            v
        } else {
            format!("{v} {}", self.unit)
        }
    }
}

/// One decoded message of a device.
#[derive(Clone, Debug, PartialEq)]
pub struct Reading {
    /// rtl_433's model name, "Bresser-6in1".
    pub model: String,
    /// Weather, TPMS, Remote, Energy, Meter, Sensor, Z-Wave.
    pub kind: &'static str,
    /// As the device broadcasts it.
    pub id: String,
    /// -1: the device has none.
    pub channel: i32,
    /// Instead of the number when the device names it (Acurite: A, B, C).
    pub channel_name: String,
    /// 1 ok, 0 low, -1 not sent.
    pub battery: i32,
    /// What validated it: CRC, CHECKSUM, PARITY, REPEAT...
    pub mic: &'static str,
    pub fields: Vec<Field>,
}

impl Reading {
    pub fn new(
        model: &str,
        kind: &'static str,
        id: impl Into<String>,
        mic: &'static str,
    ) -> Reading {
        Reading {
            model: model.to_owned(),
            kind,
            id: id.into(),
            channel: -1,
            channel_name: String::new(),
            battery: -1,
            mic,
            fields: Vec::new(),
        }
    }
    pub fn add(&mut self, name: &str, value: f64, unit: &'static str, decimals: usize) {
        self.fields.push(Field {
            name: name.to_owned(),
            unit,
            value,
            decimals,
            text: String::new(),
        });
    }
    pub fn add_text(&mut self, name: &str, text: impl Into<String>) {
        self.fields.push(Field {
            name: name.to_owned(),
            unit: "",
            value: 0.0,
            decimals: 0,
            text: text.into(),
        });
    }
    /// A number with a text label (the Z-Wave fields).
    pub fn add_both(&mut self, name: &str, value: f64, text: impl Into<String>) {
        self.fields.push(Field {
            name: name.to_owned(),
            unit: "",
            value,
            decimals: 0,
            text: text.into(),
        });
    }
    pub fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|f| f.name == name)
    }
    /// The channel as shown: its name, its number, or "".
    pub fn channel_text(&self) -> String {
        if !self.channel_name.is_empty() {
            self.channel_name.clone()
        } else if self.channel >= 0 {
            self.channel.to_string()
        } else {
            String::new()
        }
    }
    /// The fields as one line.
    pub fn fields_text(&self) -> String {
        self.fields
            .iter()
            .map(|f| format!("{} {}", f.name, f.show()))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

pub type Out = Vec<Reading>;

/// What a decoder may know beyond its bits (the C++ thread-locals).
#[derive(Default)]
pub struct Ctx {
    /// The bit width the PCM slicer measured for the rows it handed out.
    pub pcm_bit_us: f32,
    /// The remote codes seen in the current train.
    pub remote_seen: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mod {
    OokPwm,
    OokPpm,
    OokPcm,
    OokMcZero,
    FskPcm,
    FskPwm,
}

pub type DecFn = fn(&mut Bits, &mut Ctx, &mut Out);

/// One protocol of the table.
pub struct Proto {
    pub name: &'static str,
    /// The rtl_433 file (or other source) it was written from.
    pub file: &'static str,
    pub kind: &'static str,
    pub fsk: bool,
    pub modulation: Mod,
    pub t: Timing,
    pub dec: DecFn,
    /// FSK noise: tone runs shorter than this are merged into their neighbours before slicing.
    pub despike_us: f32,
}

const fn tm(s: f32, l: f32, reset: f32, gap: f32, sync: f32, tol: f32) -> Timing {
    Timing {
        s,
        l,
        reset,
        gap,
        sync,
        tol,
    }
}

macro_rules! p {
    ($name:expr, $file:expr, $kind:expr, $fsk:expr, $m:ident, $t:expr, $dec:expr) => {
        p!($name, $file, $kind, $fsk, $m, $t, $dec, 0.0)
    };
    ($name:expr, $file:expr, $kind:expr, $fsk:expr, $m:ident, $t:expr, $dec:expr, $ds:expr) => {
        Proto {
            name: $name,
            file: $file,
            kind: $kind,
            fsk: $fsk,
            modulation: Mod::$m,
            t: $t,
            dec: $dec,
            despike_us: $ds,
        }
    };
}

use dec_39 as d39;
use dec_energy as en;
use dec_iot as iot;
use dec_misc as misc;
use dec_more as more;
use dec_tpms as tp;
use dec_weather as wx;

/// Every protocol, in the order they are tried.
pub static PROTOS: &[Proto] = &[
    p!(
        "Nexus / FreeTec / TFA 30.3209",
        "nexus.c",
        "Weather",
        false,
        OokPpm,
        tm(1000.0, 2000.0, 5000.0, 3000.0, 0.0, 0.0),
        wx::nexus
    ),
    p!(
        "Rubicson / TFA 30.3197",
        "rubicson.c",
        "Weather",
        false,
        OokPpm,
        tm(1000.0, 2000.0, 4800.0, 3000.0, 0.0, 0.0),
        wx::rubicson
    ),
    p!(
        "Generic temperature sensor 1",
        "generic_temperature_sensor.c",
        "Weather",
        false,
        OokPpm,
        tm(2000.0, 4000.0, 10000.0, 4800.0, 0.0, 0.0),
        wx::generic_temp
    ),
    p!(
        "LaCrosse TX141 / TX141TH-Bv2 / TFA 30.3221",
        "lacrosse_tx141x.c",
        "Weather",
        false,
        OokPwm,
        tm(208.0, 417.0, 1700.0, 625.0, 833.0, 0.0),
        wx::tx141
    ),
    p!(
        "Acurite 592TXR tower, 5-in-1",
        "acurite.c",
        "Weather",
        false,
        OokPwm,
        tm(220.0, 408.0, 4000.0, 500.0, 620.0, 0.0),
        wx::acurite
    ),
    p!(
        "Fine Offset WH1080 / WH3080",
        "fineoffset_wh1080.c",
        "Weather",
        false,
        OokPwm,
        tm(544.0, 1524.0, 2800.0, 0.0, 0.0, 0.0),
        wx::wh1080
    ),
    p!(
        "Ambient Weather F007TH / TFA 30.3208",
        "ambient_weather.c",
        "Weather",
        false,
        OokMcZero,
        tm(500.0, 0.0, 2400.0, 0.0, 0.0, 0.0),
        wx::f007th
    ),
    p!(
        "Oregon Scientific v2.1 / v3",
        "oregon_scientific.c",
        "Weather",
        false,
        OokMcZero,
        tm(440.0, 0.0, 2400.0, 0.0, 0.0, 0.0),
        wx::oregon
    ),
    p!(
        "Acurite 606TX / Technoline TX960",
        "acurite.c",
        "Weather",
        false,
        OokPpm,
        tm(2000.0, 4000.0, 10000.0, 7000.0, 0.0, 0.0),
        more::acurite606
    ),
    p!(
        "Acurite 609TXC",
        "acurite.c",
        "Weather",
        false,
        OokPpm,
        tm(1000.0, 2000.0, 10000.0, 3000.0, 0.0, 0.0),
        more::acurite609
    ),
    p!(
        "Prologue / FreeTec NC-7104",
        "prologue.c",
        "Weather",
        false,
        OokPpm,
        tm(2000.0, 4000.0, 10000.0, 7000.0, 0.0, 0.0),
        more::prologue
    ),
    p!(
        "Kedsum / Pearl NC-7415",
        "kedsum.c",
        "Weather",
        false,
        OokPpm,
        tm(2000.0, 4000.0, 9400.0, 4400.0, 0.0, 0.0),
        more::kedsum
    ),
    p!(
        "Globaltronics GT-WT-02",
        "gt_wt_02.c",
        "Weather",
        false,
        OokPpm,
        tm(2500.0, 5000.0, 12000.0, 8000.0, 0.0, 0.0),
        more::gt_wt02
    ),
    p!(
        "Bresser 3CH thermo-hygro",
        "bresser_3ch.c",
        "Weather",
        false,
        OokPwm,
        tm(250.0, 500.0, 1250.0, 625.0, 750.0, 0.0),
        more::bresser3ch
    ),
    p!(
        "Fine Offset WH2 / WH2A / WH5, Telldus",
        "fineoffset.c",
        "Weather",
        false,
        OokPwm,
        tm(500.0, 1500.0, 1200.0, 0.0, 0.0, 160.0),
        more::wh2
    ),
    p!(
        "ThermoPro TP11",
        "thermopro_tp11.c",
        "Weather",
        false,
        OokPpm,
        tm(500.0, 1500.0, 4000.0, 2000.0, 0.0, 0.0),
        more::tp11
    ),
    p!(
        "ThermoPro TP08 / TP12 / TP20",
        "thermopro_tp12.c",
        "Weather",
        false,
        OokPpm,
        tm(500.0, 1500.0, 4000.0, 2000.0, 0.0, 0.0),
        more::tp12
    ),
    p!(
        "FT-004-B temperature sensor",
        "ft004b.c",
        "Weather",
        false,
        OokPpm,
        tm(1956.0, 3900.0, 4000.0, 4000.0, 0.0, 0.0),
        more::ft004b
    ),
    p!(
        "Itron ERT SCM (utility meter)",
        "ert_scm.c",
        "Meter",
        false,
        OokMcZero,
        tm(30.0, 0.0, 64.0, 0.0, 0.0, 0.0),
        more::ert_scm
    ),
    p!(
        "Itron ERT IDM (utility meter)",
        "ert_idm.c",
        "Meter",
        false,
        OokMcZero,
        tm(30.0, 0.0, 20000.0, 0.0, 0.0, 0.0),
        more::ert_idm
    ),
    p!(
        "Solight TE44 / TE66, EMOS E0107T",
        "solight_te44.c",
        "Weather",
        false,
        OokPpm,
        tm(972.0, 1932.0, 6000.0, 3000.0, 0.0, 0.0),
        more::solight_te44
    ),
    p!(
        "Honeywell / Ademco 345 MHz door and window sensors",
        "honeywell.c",
        "Sensor",
        false,
        OokPcm,
        tm(136.0, 136.0, 408.0, 0.0, 0.0, 0.0),
        more::honeywell
    ),
    p!(
        "Kerui PIR / contact sensor",
        "kerui.c",
        "Sensor",
        false,
        OokPwm,
        tm(420.0, 960.0, 9900.0, 1100.0, 0.0, 160.0),
        more::kerui
    ),
    p!(
        "Springfield temperature and soil moisture",
        "springfield.c",
        "Weather",
        false,
        OokPpm,
        tm(2000.0, 4000.0, 9200.0, 5000.0, 0.0, 0.0),
        more::springfield
    ),
    p!(
        "Schrader TPMS",
        "schraeder.c",
        "TPMS",
        false,
        OokMcZero,
        tm(120.0, 0.0, 480.0, 0.0, 0.0, 0.0),
        tp::schrader
    ),
    p!(
        "Schrader EG53MA4 TPMS",
        "schraeder.c",
        "TPMS",
        false,
        OokMcZero,
        tm(123.0, 0.0, 300.0, 0.0, 0.0, 0.0),
        tp::schrader_eg53
    ),
    p!(
        "EV1527 / PT2262 remotes",
        "generic_remote.c",
        "Remote",
        false,
        OokPwm,
        tm(464.0, 1404.0, 1800.0, 0.0, 0.0, 200.0),
        tp::generic_remote
    ),
    p!(
        "Bresser 5-in-1",
        "bresser_5in1.c",
        "Weather",
        true,
        FskPcm,
        tm(124.0, 124.0, 25000.0, 0.0, 0.0, 0.0),
        tp::bresser5in1
    ),
    p!(
        "Bresser 6-in-1",
        "bresser_6in1.c",
        "Weather",
        true,
        FskPcm,
        tm(124.0, 124.0, 25000.0, 0.0, 0.0, 0.0),
        tp::bresser6in1
    ),
    p!(
        "Bresser 7-in-1 / air quality",
        "bresser_7in1.c",
        "Weather",
        true,
        FskPcm,
        tm(124.0, 124.0, 25000.0, 0.0, 0.0, 0.0),
        tp::bresser7in1
    ),
    p!(
        "LaCrosse TX29-IT / TFA 30.3159",
        "lacrosse_tx35.c",
        "Weather",
        true,
        FskPcm,
        tm(55.0, 55.0, 4000.0, 0.0, 0.0, 0.0),
        tp::tx29
    ),
    p!(
        "LaCrosse TX35DTH-IT / TFA 30.3155",
        "lacrosse_tx35.c",
        "Weather",
        true,
        FskPcm,
        tm(105.0, 105.0, 4000.0, 0.0, 0.0, 0.0),
        tp::tx35
    ),
    p!(
        "Fine Offset / Ecowitt WH24 / WH65",
        "fineoffset.c",
        "Weather",
        true,
        FskPcm,
        tm(58.0, 58.0, 20000.0, 0.0, 0.0, 0.0),
        tp::wh24
    ),
    p!(
        "Toyota TPMS (PMV-C210)",
        "tpms_toyota.c",
        "TPMS",
        true,
        FskPcm,
        tm(52.0, 52.0, 150.0, 0.0, 0.0, 0.0),
        tp::toyota
    ),
    p!(
        "PMV-107J TPMS (Toyota)",
        "tpms_pmv107j.c",
        "TPMS",
        true,
        FskPcm,
        tm(100.0, 100.0, 250.0, 0.0, 0.0, 0.0),
        tp::pmv107j
    ),
    p!(
        "Citroen / Peugeot TPMS",
        "tpms_citroen.c",
        "TPMS",
        true,
        FskPcm,
        tm(52.0, 52.0, 150.0, 0.0, 0.0, 0.0),
        tp::citroen
    ),
    p!(
        "Renault TPMS",
        "tpms_renault.c",
        "TPMS",
        true,
        FskPcm,
        tm(52.0, 52.0, 150.0, 0.0, 0.0, 0.0),
        tp::renault
    ),
    p!(
        "Ford TPMS",
        "tpms_ford.c",
        "TPMS",
        true,
        FskPcm,
        tm(52.0, 52.0, 150.0, 0.0, 0.0, 0.0),
        tp::ford
    ),
    p!(
        "Hyundai / Kia TPMS (VDO)",
        "tpms_hyundai_vdo.c",
        "TPMS",
        true,
        FskPcm,
        tm(52.0, 52.0, 150.0, 0.0, 0.0, 0.0),
        tp::hyundai
    ),
    p!(
        "Abarth 124 TPMS (VDO TG1C)",
        "tpms_abarth124.c",
        "TPMS",
        true,
        FskPcm,
        tm(52.0, 52.0, 150.0, 0.0, 0.0, 0.0),
        tp::abarth
    ),
    p!(
        "Efergy e2 classic",
        "efergy_e2_classic.c",
        "Energy",
        true,
        FskPwm,
        tm(64.0, 136.0, 400.0, 200.0, 500.0, 0.0),
        en::efergy
    ),
    p!(
        "CurrentCost TX / EnviR",
        "current_cost.c",
        "Energy",
        true,
        FskPcm,
        tm(250.0, 250.0, 8000.0, 0.0, 0.0, 0.0),
        en::current_cost
    ),
    p!(
        "Z-Wave R1 (9.6 kbit/s)",
        "G.9959",
        "Z-Wave",
        true,
        FskPcm,
        tm(52.0, 52.0, 3000.0, 0.0, 0.0, 0.0),
        en::zwave_r1,
        25.0
    ),
    p!(
        "Z-Wave R2 (40 kbit/s)",
        "G.9959",
        "Z-Wave",
        true,
        FskPcm,
        tm(25.0, 25.0, 1000.0, 0.0, 0.0, 0.0),
        en::zwave_r2,
        10.0
    ),
    p!(
        "Z-Wave R3 (100 kbit/s)",
        "G.9959",
        "Z-Wave",
        true,
        FskPcm,
        tm(10.0, 10.0, 500.0, 0.0, 0.0, 0.0),
        en::zwave_r3
    ),
    p!(
        "Wireless M-Bus T / C (header)",
        "m_bus.c",
        "Meter",
        true,
        FskPcm,
        tm(10.0, 10.0, 500.0, 0.0, 0.0, 0.0),
        en::mbus
    ),
    p!(
        "KNX RF 1.1 (S-mode PHY, 32.768 kchip/s)",
        "m_bus.c",
        "Sensor",
        true,
        FskPcm,
        tm(30.5, 30.5, 275.0, 0.0, 0.0, 0.0),
        iot::knx_rf,
        15.0
    ),
    p!(
        "DASH7 (55.555 kbit/s)",
        "Sub-IoT phy.c / dll.c",
        "Sensor",
        true,
        FskPcm,
        tm(18.0, 18.0, 1500.0, 0.0, 0.0, 0.0),
        iot::dash7_hi,
        8.0
    ),
    p!(
        "DASH7 (9.6 kbit/s)",
        "Sub-IoT phy.c / dll.c",
        "Sensor",
        true,
        FskPcm,
        tm(104.0, 104.0, 8000.0, 0.0, 0.0, 0.0),
        iot::dash7_lo,
        40.0
    ),
    p!(
        "EnOcean ERP1 (868.3 MHz ASK, 125 kbit/s)",
        "enocean_erp1.c",
        "Sensor",
        false,
        OokPcm,
        tm(8.0, 8.0, 800.0, 0.0, 0.0, 0.0),
        iot::enocean
    ),
    p!(
        "HomeMatic BidCoS (868.3 MHz, 10 kbit/s)",
        "culfw rf_asksin.c / FHEM HMConfig.pm",
        "Sensor",
        true,
        FskPcm,
        tm(100.0, 100.0, 4000.0, 0.0, 0.0, 0.0),
        iot::homematic,
        30.0
    ),
    p!(
        "X10 RF remotes and sensors",
        "x10_rf.c",
        "Remote",
        false,
        OokPpm,
        tm(562.0, 1687.0, 6000.0, 2200.0, 0.0, 0.0),
        d39::x10_rf
    ),
    p!(
        "inFactory / nor-tec / DAY / Tchibo thermo-hygro",
        "infactory.c",
        "Weather",
        false,
        OokPpm,
        tm(2000.0, 4000.0, 5000.0, 0.0, 500.0, 750.0),
        d39::infactory
    ),
    p!(
        "GM aftermarket TPMS",
        "tpms_gm.c",
        "TPMS",
        false,
        OokMcZero,
        tm(120.0, 0.0, 15600.0, 0.0, 0.0, 0.0),
        d39::gm_tpms
    ),
    p!(
        "Itron ERT SCM+ (utility meter)",
        "scmplus.c",
        "Meter",
        false,
        OokMcZero,
        tm(30.0, 0.0, 64.0, 0.0, 0.0, 0.0),
        d39::scm_plus
    ),
    p!(
        "Insteon RF (915 MHz)",
        "insteon.c",
        "Sensor",
        true,
        FskPcm,
        tm(110.0, 110.0, 1000.0, 500.0, 0.0, 15.0),
        d39::insteon
    ),
    p!(
        "Ambient Weather / Ecowitt WH31E, WH31B",
        "ambientweather_wh31e.c",
        "Weather",
        true,
        FskPcm,
        tm(56.0, 56.0, 1500.0, 1800.0, 0.0, 0.0),
        d39::wh31e
    ),
    p!(
        "Nissan TPMS",
        "tpms_nissan.c",
        "TPMS",
        true,
        FskPcm,
        tm(120.0, 120.0, 250.0, 0.0, 0.0, 0.0),
        d39::nissan
    ),
    p!(
        "Efergy Optical",
        "efergy_optical.c",
        "Energy",
        true,
        FskPwm,
        tm(64.0, 136.0, 400.0, 0.0, 500.0, 0.0),
        d39::efergy_optical
    ),
    p!(
        "ESIC EMT7110 power meter",
        "esic_emt7110.c",
        "Energy",
        true,
        FskPcm,
        tm(104.0, 104.0, 10000.0, 0.0, 0.0, 0.0),
        d39::emt7110
    ),
    p!(
        "Davis Vantage Pro2 / Vue ISS (868 / 915 MHz)",
        "DavisRFM69",
        "Weather",
        true,
        FskPcm,
        tm(52.08, 52.08, 1000.0, 0.0, 0.0, 0.0),
        misc::davis
    ),
    p!(
        "KeeLoq code-hopping remotes (HCS200 / HCS300, 433 / 315 MHz)",
        "hcs200.c",
        "Remote",
        false,
        OokPwm,
        tm(370.0, 772.0, 9000.0, 1500.0, 0.0, 152.0),
        misc::keeloq
    ),
    p!(
        "io-homecontrol blinds and remotes (868 MHz, 38.4 kbit/s)",
        "iown-homecontrol",
        "Remote",
        true,
        FskPcm,
        tm(26.04, 26.04, 1000.0, 0.0, 0.0, 0.0),
        misc::iohome
    ),
    p!(
        "Somfy RTS remote (433.42 MHz)",
        "somfy_rts.c",
        "Remote",
        false,
        OokPcm,
        tm(604.0, 604.0, 10000.0, 3000.0, 0.0, 0.0),
        misc::somfy_rts
    ),
    p!(
        "Security+ 2.0 garage door remotes (310 / 315 / 390 MHz)",
        "secplus_v2.c",
        "Remote",
        false,
        OokPcm,
        tm(230.0, 230.0, 10000.0, 7400.0, 0.0, 40.0),
        misc::secplus_v2
    ),
];

/// Merges every run shorter than `min_us` into the run before it (the run after it joins that one too): a noise spike of the
/// FSK discriminator inside a chip.
pub fn despike(t: &Train, min_us: f32) -> Train {
    merge_short(t, min_us, false)
}

/// The run list of a train with every run under `thr` merged into its neighbours; with `drop_first`, a short first run is
/// dropped with the run after it (the receiver's fold).
pub fn merge_short(t: &Train, thr: f32, drop_first: bool) -> Train {
    let mut d: Vec<f32> = Vec::with_capacity(t.p.len() * 2);
    for q in &t.p {
        d.push(q.pulse_us);
        d.push(q.gap_us);
    }
    let mut o: Vec<f32> = Vec::with_capacity(d.len());
    // a stack walk: equivalent to erasing d[i], d[i+1] and adding them to d[i-1], without the quadratic erase
    let mut i = 0;
    while i < d.len() {
        if !o.is_empty() && i + 1 < d.len() && d[i] < thr {
            let l = o.len() - 1;
            o[l] += d[i] + d[i + 1];
            i += 2;
        } else {
            o.push(d[i]);
            i += 1;
        }
    }
    if drop_first && o.len() >= 2 && o[0] < thr {
        o.drain(0..2);
    }
    let mut r = Train {
        fsk: t.fsk,
        p: Vec::with_capacity(o.len() / 2),
    };
    for c in o.chunks_exact(2) {
        r.p.push(Pulse {
            pulse_us: c[0],
            gap_us: c[1],
        });
    }
    r
}

/// Every protocol that matches the train (normally none or one). Bad input gives no reading.
pub fn decode(t: &Train) -> Vec<Reading> {
    let mut out: Out = Vec::new();
    if t.p.is_empty() || t.p.len() > 20000 {
        return out;
    }
    if t.p.iter().any(|q| {
        !(q.pulse_us >= 0.0 && q.gap_us >= 0.0 && q.pulse_us.is_finite() && q.gap_us.is_finite())
    }) {
        return out;
    }
    let mut ctx = Ctx::default();
    for pr in PROTOS {
        if pr.fsk != t.fsk {
            continue;
        }
        let clean;
        let tt = if pr.despike_us > 0.0 {
            clean = despike(t, pr.despike_us);
            &clean
        } else {
            t
        };
        let rows = match pr.modulation {
            Mod::OokPwm | Mod::FskPwm => slice_pwm(tt, &pr.t),
            Mod::OokPpm => slice_ppm(tt, &pr.t),
            Mod::OokPcm | Mod::FskPcm => {
                let (rows, w) = slice_pcm(tt, &pr.t);
                ctx.pcm_bit_us = w;
                rows
            }
            Mod::OokMcZero => slice_mc_zero(tt, &pr.t),
        };
        for b in rows {
            let mut c = b;
            (pr.dec)(&mut c, &mut ctx, &mut out);
        }
    }
    // a device repeats its packet within a burst: keep one of each
    let mut u: Out = Vec::new();
    for r in out {
        let dup = u.iter().any(|k| {
            k.model == r.model
                && k.id == r.id
                && k.channel == r.channel
                && k.fields.len() == r.fields.len()
                && k.fields
                    .iter()
                    .zip(&r.fields)
                    .all(|(a, b)| a.value == b.value && a.text == b.text)
        });
        if !dup {
            u.push(r);
        }
    }
    u
}

/// The line code of an unknown train, as rtl_433's analyzer would guess it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Guess {
    pub code: &'static str,
    pub short_us: f32,
    pub long_us: f32,
    pub gap_us: f32,
    pub bits: usize,
}

fn clusters(mut v: Vec<f32>) -> Vec<f32> {
    v.sort_by(|a, b| a.total_cmp(b));
    let mut c: Vec<f32> = Vec::new();
    let mut cnt: Vec<usize> = Vec::new();
    for &x in &v {
        if let (Some(cb), Some(nb)) = (c.last_mut(), cnt.last_mut())
            && x <= *cb * 1.3 + 2.0
        {
            *cb = (*cb * *nb as f32 + x) / (*nb + 1) as f32;
            *nb += 1;
            continue;
        }
        c.push(x);
        cnt.push(1);
    }
    // drop clusters under 10 % of the values (glitches, sync gaps, the end gap)
    c.iter()
        .zip(&cnt)
        .filter(|(_, n)| **n * 10 >= v.len())
        .map(|(c, _)| *c)
        .collect()
}

pub fn classify(t: &Train) -> Guess {
    let mut g = Guess {
        code: "?",
        ..Guess::default()
    };
    if t.p.len() < 4 {
        return g;
    }
    let mut pw: Vec<f32> = t.p.iter().map(|q| q.pulse_us).collect();
    let gw: Vec<f32> = t.p[..t.p.len() - 1].iter().map(|q| q.gap_us).collect();
    pw.truncate(t.p.len());
    let mut sg = gw.clone();
    sg.sort_by(|a, b| a.total_cmp(b));
    let med = if sg.is_empty() { 0.0 } else { sg[sg.len() / 2] };
    let mut g_in = Vec::new();
    for &x in &gw {
        if x < med * 6.0 + 1.0 {
            g_in.push(x);
        } else {
            g.gap_us = g.gap_us.max(x);
        }
    }
    let pc = clusters(pw.clone());
    let gc = clusters(g_in.clone());
    let near = |a: f32, b: f32| (a - b).abs() <= 0.25 * a.max(b) + 2.0;
    let total = || pw.iter().sum::<f32>() + g_in.iter().sum::<f32>();
    if pc.len() == 1 && gc.len() == 2 {
        g.code = "PPM";
        g.short_us = gc[0];
        g.long_us = gc[1];
        g.bits = g_in.len();
    } else if pc.len() == 2 && gc.len() <= 2 && !near(pc[1], 2.0 * pc[0]) {
        g.code = "PWM";
        g.short_us = pc[0];
        g.long_us = pc[1];
        g.bits = pw.len();
    } else if !pc.is_empty()
        && pc.len() <= 2
        && gc.len() <= 2
        && near(pc[0], if gc.is_empty() { pc[0] } else { gc[0] })
        && (pc.len() < 2 || near(pc[1], 2.0 * pc[0]))
        && (gc.len() < 2 || near(gc[1], 2.0 * gc[0]))
    {
        g.code = "Manchester";
        g.short_us = pc[0];
        g.long_us = 2.0 * pc[0];
        if pc[0] > 0.0 {
            g.bits = (total() / (2.0 * pc[0]) + 0.5) as usize;
        }
    } else if pc.len() == 2 && gc.len() <= 2 {
        g.code = "PWM";
        g.short_us = pc[0];
        g.long_us = pc[1];
        g.bits = pw.len();
    } else {
        let base = pc
            .first()
            .copied()
            .unwrap_or(1e9)
            .min(gc.first().copied().unwrap_or(1e9));
        let mut mult = base > 0.0 && base < 1e8;
        for &c in pc.iter().chain(gc.iter()) {
            mult = mult && (c / base - (c / base).round()).abs() < 0.2;
        }
        if mult {
            g.code = "NRZ";
            g.short_us = base;
            g.long_us = base;
            g.bits = (total() / base + 0.5) as usize;
        }
    }
    g
}

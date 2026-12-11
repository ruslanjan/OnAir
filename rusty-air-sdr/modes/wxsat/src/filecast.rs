// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HimawariCast and GeoNetCast: C-band DVB-S2 file broadcasts (IP over MPE, Fazzt files). The C++ app
//! receives them with its DVB-S2 receiver (core/src/dvbs); that receiver lives in the dvbs crate, which
//! this crate cannot use yet, so these modes are registered but only measure the signal level and say
//! so in their status. Nothing is decoded.

use rusty_air_sdr_core::{Complex32, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus};

pub struct FilecastStub {
    id: ModeId,
    what: &'static str,
    power: f64,
    n: u64,
    level_db: f32,
}

impl FilecastStub {
    pub fn new(id: ModeId, what: &'static str) -> Self {
        FilecastStub {
            id,
            what,
            power: 0.0,
            n: 0,
            level_db: -200.0,
        }
    }
}

impl Receiver for FilecastStub {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], _out: &mut RxOutput) {
        for x in iq {
            let p = (x.re as f64).powi(2) + (x.im as f64).powi(2);
            if p.is_finite() {
                self.power += p;
                self.n += 1;
            }
        }
        if self.n >= 1 << 20 {
            self.level_db = (10.0 * (self.power / self.n as f64).max(1e-20).log10()) as f32;
            self.power = 0.0;
            self.n = 0;
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: false,
            level_db: self.level_db,
            snr_db: None,
            text: format!(
                "needs DVB-S2: {} is carried by DVB-S2, whose receiver (dvbs crate) is not linked to this mode yet; nothing is decoded",
                self.what
            ),
            decodes: 0,
        }
    }
    fn reset(&mut self) {
        *self = FilecastStub::new(self.id, self.what);
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}

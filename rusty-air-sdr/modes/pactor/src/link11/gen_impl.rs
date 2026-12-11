// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Link11Gen {
    pub fn new(cfg: &Link11GenCfg, opt: &LoopOpt) -> Self {
        let fr = test_frames();
        let mut x = gen_link11(cfg, &fr);
        x.extend(gen_link11(cfg, &fr));
        Link11Gen(LoopGen::new(x, opt))
    }
}

impl Generator for Link11Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn default_opt() -> LoopOpt {
    LoopOpt {
        rate: RATE24,
        snr_db: Some(20.0),
        gap_sec: 0.5,
        ..LoopOpt::default()
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Link11Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Link11Gen::new(&Link11GenCfg::default(), &default_opt()))
}

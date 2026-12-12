mod common;
use common::*;
use rusty_air_sdr_core::{Complex32, RxOutput};
use rusty_air_sdr_dsp::resample::Resampler;
use rusty_air_sdr_mode_dvbt::MODES;

const FS: f64 = 64e6 / 7.0;

fn narrow(x: &[Complex32], rate: f64, offset: f64) -> Vec<Complex32> {
    let mut y = x.to_vec();
    shift(&mut y, -offset, FS);
    let mut d = Resampler::new(FS, rate);
    let mut a = Vec::new();
    d.process(&y, &mut a);
    let mut u = Resampler::new(rate, FS);
    let mut b = Vec::new();
    u.process(&a, &mut b);
    b
}

#[test]
#[ignore]
fn explore() {
    for id in ["tv_auto", "dvb"] {
        let m = MODES.iter().find(|m| m.info.id.0 == id).unwrap();
        let mut g = (m.generator.unwrap())();
        let mut x = vec![Complex32::new(0.0, 0.0); (1.0 * FS) as usize];
        g.generate(&mut x);
        add_noise(&mut x, 25.0, 3);
        for off in [0.0, 1.5e6, -2.9e6] {
            let y = narrow(&x, 2.4e6, off);
            let mut rx = (MODES[0].receiver)();
            let mut out = RxOutput::default();
            for c in y.chunks(4096) { rx.process(c, &mut out); }
            let s: Vec<_> = out.decodes.iter().map(|d| d.summary.clone()).collect();
            eprintln!("{id} off {off}: {:?}\n  status {}", s, rx.status().text);
            if let Some(d) = out.decodes.first() { eprintln!("  {:?}", d.fields); }
        }
    }
}

#[test]
#[ignore]
fn explore_dvbt() {
    use rusty_air_sdr_mode_dvbt::dvbt::rx::DvbtDemod;
    let m = MODES.iter().find(|m| m.info.id.0 == "tv_auto").unwrap();
    let mut g = (m.generator.unwrap())();
    let mut x = vec![Complex32::new(0.0, 0.0); (0.5 * FS) as usize];
    g.generate(&mut x);
    add_noise(&mut x, 25.0, 3);
    for off in [0.0, 1.5e6] {
        for nb in [false, true] {
            let y = if nb { narrow(&x, 2.4e6, off) } else { let mut y = x.clone(); shift(&mut y, -off, FS); y };
            let mut d = DvbtDemod::new(FS);
            d.set_narrow(true);
            let mut out = Vec::new();
            for c in y.chunks(4096) { d.feed(c, &mut out); }
            let s = d.status();
            eprintln!("off {off} narrowband {nb}: level {} cfo {:.0} tps {} / {} params {:?}", s.level, s.cfo_hz, s.tps_ok_frames, s.tps_bad_frames, s.params.map(|p| (p.mode, p.guard)));
        }
    }
}

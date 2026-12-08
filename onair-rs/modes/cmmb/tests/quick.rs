use onair_core::Complex32;
use onair_mode_cmmb::chain::{Chain, ChainOut};
use onair_mode_cmmb::defs::*;
use onair_mode_cmmb::ofdm::FrontEnd;
use onair_mode_cmmb::signal::*;

#[test]
fn quick_pipeline() {
    let cfg = SignalConfig { snr_db: 20.0, cfo_hz: 3000.0, sro_ppm: 0.0, ..Default::default() };
    let mut sig = Signal::new(cfg.clone(), test_packet_source(1));
    let mut fe = FrontEnd::new();
    let mut ch = Chain::new(cfg.tx);
    let mut buf = vec![Complex32::new(0.0, 0.0); 250_000];
    let mut good = 0;
    let mut outs = Vec::new();
    for _ in 0..12 {
        sig.generate(&mut buf);
        fe.process(&buf, |s| {
            eprintln!("slot {:?} cfo {:.1} drift {:.3} score {:.3}", s.txinfo, s.cfo_hz, s.drift, s.pilot_score);
            ch.push_slot(&s.carriers, &s.reliability, s.txinfo.byte_interleaver_sync, &mut outs);
            eprintln!("{:?}", ch.stats);
        });
    }
    for o in &outs {
        if let ChainOut::Payload(p) = o {
            for k in 0..p.len() / 188 {
                if check_test_packet(&p[k * 188..], 1).is_some() { good += 1; }
            }
            eprintln!("payload {} first {:02x?}", p.len(), &p[..8]);
        } else { eprintln!("loss"); }
    }
    eprintln!("good {good}");
    assert!(good > 0);
}

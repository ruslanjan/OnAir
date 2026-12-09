// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::sync::{Arc, Mutex};

#[derive(Default)]
struct FakeState {
    present: bool,
    tuned: f64,
    state: RxState,
    hearing: bool,
    encrypted: bool,
    tunes: u32,
    slices: Vec<bool>,
}

struct Fake {
    name: String,
    centre: f64,
    span: f64,
    control: bool,
    s: Arc<Mutex<FakeState>>,
}

fn fake(
    name: &str,
    centre: f64,
    span: f64,
    slices: usize,
) -> (Box<dyn VoiceReceiver>, Arc<Mutex<FakeState>>) {
    let s = Arc::new(Mutex::new(FakeState {
        present: true,
        slices: vec![false; slices],
        ..Default::default()
    }));
    (
        Box::new(Fake {
            name: name.into(),
            centre,
            span,
            control: true,
            s: s.clone(),
        }),
        s,
    )
}

impl VoiceReceiver for Fake {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn present(&self) -> bool {
        self.s.lock().unwrap().present
    }
    fn can_control(&self) -> bool {
        self.control
    }
    fn capture_centre_hz(&self) -> f64 {
        self.centre
    }
    fn capture_span_hz(&self) -> f64 {
        self.span
    }
    fn max_slices(&self) -> usize {
        self.s.lock().unwrap().slices.len()
    }
    fn tune(&mut self, r: &TuneRequest) -> bool {
        let mut s = self.s.lock().unwrap();
        s.tuned = r.freq_hz;
        s.state = RxState::Tuning;
        s.tunes += 1;
        true
    }
    fn state(&self) -> RxState {
        self.s.lock().unwrap().state
    }
    fn hearing_voice(&self) -> bool {
        self.s.lock().unwrap().hearing
    }
    fn encrypted_heard(&self) -> bool {
        self.s.lock().unwrap().encrypted
    }
    fn release(&mut self) {
        let mut s = self.s.lock().unwrap();
        s.tuned = 0.0;
        s.state = RxState::Idle;
        s.hearing = false;
    }
    fn open_slice(&mut self, _r: &TuneRequest) -> Option<usize> {
        let mut s = self.s.lock().unwrap();
        let k = s.slices.iter().position(|b| !b)?;
        s.slices[k] = true;
        Some(k)
    }
    fn close_slice(&mut self, k: usize) {
        self.s.lock().unwrap().slices[k] = false;
    }
    fn slice_hearing(&self, _k: usize) -> bool {
        self.s.lock().unwrap().hearing
    }
}

fn grant(tg: i64, hz: f64) -> GrantEvent {
    GrantEvent {
        proto: Proto::P25p1,
        tg,
        src: 100,
        freq_hz: hz,
        ..Default::default()
    }
}

#[test]
fn plan_csv_and_p25() {
    let mut p = ChannelPlan::default();
    let r = p.import_csv("# x\nsystem,Metro,0xBEE00,0x1A,0x293\niden,1,851.00625,6.25,-45,12.5\niden_up,2,769.00625,12.5,30,,2\nchan,5,460.125\nbogus,1\n");
    assert_eq!(r.taken, 4);
    assert_eq!(r.skipped, 1);
    assert_eq!(p.wacn, 0xBEE00);
    assert_eq!(
        p.p25_freq((1 << 12) | 10),
        Some((851_006_250.0 + 10.0 * 6250.0, -1))
    );
    let (f, slot) = p.p25_freq((2 << 12) | 7).unwrap();
    assert_eq!((f, slot), (769_006_250.0 + 3.0 * 12500.0, 1));
    assert_eq!(p.p25_freq(3 << 12), None);
    assert_eq!(p.channel_hz(5), 460_125_000.0);
    let mut q = ChannelPlan::default();
    assert_eq!(q.import_csv(&p.export_csv()).skipped, 0);
    assert_eq!(q, p);
    let mut t = ChannelPlan::default();
    assert_eq!(
        t.import_csv("LCN,Frequency\n1,453.1\n2,453.2\n3,x\n").taken,
        2
    );
    assert_eq!(t.channel_hz(2), 453_200_000.0);
    let g = grant_p25(&p, (2 << 12) | 7, 1, 2, false, false);
    assert_eq!(g.proto, Proto::P25p2);
    assert_eq!(g.slot, 1);
}

#[test]
fn adapters() {
    let g = grant_mpt1327(105, 100, 160e6, 12500.0, 1, 2, true);
    assert_eq!(g.freq_hz, 160e6 + 5.0 * 12500.0);
    let t = grant_tetra(380e6, 4, 1, 2, 1, 2, false);
    assert_eq!(t.freq_hz, 380e6 + 100_000.0 + 6250.0);
    assert_eq!(grant_tetra(380e6, 4, 9, 2, 1, 2, false).freq_hz, 0.0);
    let mut p = ChannelPlan::default();
    p.set_channel(3, 450e6);
    assert_eq!(
        grant_from_lcn(Proto::DmrCapPlus, &p, 3, 1, 2, true, false, false, 1).freq_hz,
        450e6
    );
}

#[test]
fn access_rules() {
    let mut a = AccessList::default();
    let r = a.import_csv("Kind,From,To,Action,Priority,Record,Label\nTG,100,199,Allow,2,yes,Fire\nTG,150,150,Deny,0,no,\"Ops, closed\"\nUnit,5000,5000,Deny,,,Bad radio\nTG,x,,,,,\n");
    assert_eq!((r.taken, r.skipped), (3, 1));
    assert!(a.decide(120, 1).allow);
    assert_eq!(a.decide(120, 1).priority, 2);
    assert_eq!(a.decide(150, 1).reason, "talkgroup denied: Ops, closed");
    assert_eq!(a.decide(120, 5000).reason, "unit denied: Bad radio");
    let mut b = AccessList::default();
    b.import_csv(&a.export_csv());
    assert_eq!(b.rules, a.rules);
    let mut rr = AccessList::default();
    rr.import_csv("Decimal,Mode,Alpha Tag\n10,D,One\n11,DE,Two\n");
    assert!(rr.decide(10, -1).allow);
    assert!(!rr.decide(11, -1).allow);
    a.allow_by_default = false;
    assert!(!a.decide(5, 1).allow);
}

#[test]
fn follows_a_call_and_ends_on_hang() {
    let mut p = TrunkPool::default();
    let (c, _cs) = fake("ctl", 851e6, 2.4e6, 0);
    let (v, vs) = fake("voice", 0.0, 0.0, 0);
    p.add_device(c);
    p.add_device(v);
    assert_eq!(p.control_device(), Some(0));
    p.on_grant(&grant(100, 855e6), 1.0);
    assert_eq!(vs.lock().unwrap().tuned, 855e6);
    assert_eq!(p.now_talking().len(), 1);
    assert!(matches!(p.take_events()[0], PoolEvent::CallStart(_)));
    vs.lock().unwrap().hearing = true;
    p.tick(1.2);
    assert_eq!(p.now_talking()[0].state, CallState::Active);
    assert!(p.status_line(1.2).starts_with("Following 1 call"));
    vs.lock().unwrap().hearing = false;
    p.tick(2.0);
    assert_eq!(p.now_talking()[0].state, CallState::Hold);
    p.tick(3.5);
    assert!(p.now_talking().is_empty());
    assert_eq!(p.calls()[0].end_reason, "hang time over");
    assert_eq!(vs.lock().unwrap().tuned, 0.0, "released");
    // A late grant in the cooldown does not open the call again.
    p.on_grant(&grant(100, 855e6), 4.0);
    assert!(p.now_talking().is_empty());
    assert_eq!(p.stats().followed, 1);
    let ev = p.take_events();
    assert!(matches!(&ev[0], PoolEvent::CallEnd(r) if r.tg == 100));
}

#[test]
fn encrypted_denied_busy_and_preempt() {
    let mut p = TrunkPool::default();
    let (c, _) = fake("ctl", 851e6, 0.0, 0);
    let (v, vs) = fake("voice", 0.0, 0.0, 0);
    p.add_device(c);
    p.add_device(v);
    p.access.rules.push(AccessRule {
        lo: 7,
        hi: 7,
        allow: false,
        ..Default::default()
    });
    p.access.rules.push(AccessRule {
        lo: 1,
        hi: 1,
        priority: 1,
        ..Default::default()
    });
    p.access.rules.push(AccessRule {
        lo: 2,
        hi: 2,
        priority: 5,
        ..Default::default()
    });
    let mut e = grant(3, 852e6);
    e.encrypted = true;
    p.on_grant(&e, 0.0);
    assert_eq!(p.stats().encrypted, 1);
    assert_eq!(vs.lock().unwrap().tunes, 0);
    p.on_grant(&grant(7, 852e6), 0.0);
    assert_eq!(p.stats().missed_denied, 1);
    p.on_grant(&grant(2, 853e6), 0.0);
    assert_eq!(vs.lock().unwrap().tuned, 853e6);
    p.on_grant(&grant(9, 854e6), 0.1);
    assert_eq!(p.stats().missed_busy, 1);
    assert_eq!(
        p.calls().last().unwrap().note,
        "busy: every voice radio is on a call"
    );
    p.on_grant(&grant(1, 855e6), 0.2);
    assert_eq!(p.stats().preempted, 1);
    assert_eq!(vs.lock().unwrap().tuned, 855e6);
    assert_eq!(p.now_talking()[0].tg, 1);
}

#[test]
fn no_signal_backoff_and_encrypted_heard() {
    let mut p = TrunkPool::default();
    let (c, _) = fake("ctl", 851e6, 0.0, 0);
    let (v, vs) = fake("voice", 0.0, 0.0, 0);
    p.add_device(c);
    p.add_device(v);
    p.on_grant(&grant(5, 852e6), 0.0);
    p.tick(3.5);
    assert_eq!(p.stats().missed_no_signal, 1);
    assert!(p.calls()[0].missed);
    p.on_grant(&grant(5, 852e6), 4.0);
    assert_eq!(vs.lock().unwrap().tunes, 1, "the talkgroup waits");
    p.on_grant(&grant(5, 852e6), 10.0);
    assert_eq!(vs.lock().unwrap().tunes, 2);
    vs.lock().unwrap().encrypted = true;
    p.tick(10.1);
    assert!(p.now_talking().is_empty());
    assert!(p.calls().last().unwrap().encrypted);
}

#[test]
fn single_radio_slices_and_outside() {
    let mut p = TrunkPool::default();
    let (c, cs) = fake("one", 851e6, 2.4e6, 2);
    p.add_device(c);
    p.set_control_channel(851.1e6);
    p.on_grant(&grant(1, 851.5e6), 0.0);
    p.on_grant(&grant(2, 850.5e6), 0.0);
    assert_eq!(p.now_talking().len(), 2);
    assert_eq!(p.device(0).slices, 2);
    p.on_grant(&grant(3, 851.6e6), 0.0);
    assert_eq!(
        p.calls().last().unwrap().note,
        "busy: every voice slot is in use"
    );
    p.on_grant(&grant(4, 860e6), 0.0);
    assert!(
        p.calls()
            .last()
            .unwrap()
            .note
            .starts_with("outside the capture")
    );
    assert!(p.status_line(0.0).starts_with("Control channel only"));
    assert_eq!(p.stats().missed_outside, 1);
    p.tick(1.0);
    p.tick(5.0);
    assert!(
        p.now_talking().is_empty(),
        "the slices end at the hang time"
    );
    assert!(cs.lock().unwrap().slices.iter().all(|b| !b));
    p.on_grant(
        &GrantEvent {
            channel: 77,
            ..grant(5, 0.0)
        },
        6.0,
    );
    assert!(p.messages.last().unwrap().contains("channel 77"));
}

#[test]
fn device_loss_and_promotion() {
    let mut p = TrunkPool::default();
    let (c, cs) = fake("ctl", 851e6, 0.0, 0);
    let (v, vs) = fake("voice", 0.0, 0.0, 0);
    let (w, _ws) = fake("spare", 0.0, 0.0, 0);
    p.add_device(c);
    p.add_device(v);
    p.add_device(w);
    p.set_control_channel(851e6);
    p.on_grant(&grant(1, 852e6), 0.0);
    assert_eq!(p.device(1).tg, 1);
    vs.lock().unwrap().present = false;
    p.tick(0.5);
    assert_eq!(p.stats().device_lost, 1);
    assert_eq!(p.device(1).role, Role::Lost);
    assert!(p.now_talking().is_empty());
    cs.lock().unwrap().present = false;
    p.tick(1.0);
    assert_eq!(p.control_device(), Some(2));
    assert!(
        p.messages
            .iter()
            .any(|m| m.contains("spare now on the control channel"))
    );
    assert!(p.call_log_csv().lines().count() >= 2);
    p.clear();
    assert!(p.calls().is_empty());
}

#[test]
fn site_duplicates_are_one_call() {
    let mut p = TrunkPool::default();
    let (c, _) = fake("ctl", 851e6, 0.0, 0);
    let (v, _) = fake("v1", 0.0, 0.0, 0);
    let (w, ws) = fake("v2", 0.0, 0.0, 0);
    p.add_device(c);
    p.add_device(v);
    p.add_device(w);
    p.on_grant(
        &GrantEvent {
            site: 1,
            quality_db: 10.0,
            ..grant(1, 852e6)
        },
        0.0,
    );
    p.on_grant(
        &GrantEvent {
            site: 2,
            quality_db: 11.0,
            ..grant(1, 853e6)
        },
        0.1,
    );
    assert_eq!(p.now_talking().len(), 1);
    assert_eq!(p.stats().duplicates, 1);
    assert_eq!(ws.lock().unwrap().tunes, 0);
}

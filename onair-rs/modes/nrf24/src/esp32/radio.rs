// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ESP32 radio as a device (port of `core/src/esp32/esp32_radio.cpp`):
//! an ESP32 board (with an nRF24L01+ module, optionally a CC1101) on a
//! serial port. Receive: nRF24 packets, BLE advertising, IEEE 802.15.4,
//! WiFi (observation only), CC1101 packets. Transmit: nRF24 packets, only
//! after `set_tx_enable(true)` (the user's Arm). Never any WiFi transmit.
//! `connect` starts a reader thread; every call may come from the window.

use super::state::State;
use super::wire::{self, Parser};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::Duration;

/// The byte link to the board.
pub trait Port: Send {
    fn write(&mut self, data: &[u8]) -> std::io::Result<()>;
    /// Waits up to `timeout`; Ok(0) = nothing came. An error ends the link.
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize>;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nrf24Params {
    /// 0..125: 2400 + N MHz.
    pub channel: u8,
    /// 250, 1000, 2000.
    pub rate_kbps: u32,
    /// 3..5.
    pub addr_width: u8,
    pub address: [u8; 5],
    /// 0 (off), 8, 16.
    pub crc_bits: u8,
    pub auto_ack: bool,
    pub retry_delay: u8,
    pub retry_count: u8,
    /// 0 = dynamic, 1..32 static.
    pub payload_len: u8,
    /// 0..3 = -18, -12, -6, 0 dBm.
    pub power: u8,
    pub promiscuous: bool,
}

impl Default for Nrf24Params {
    fn default() -> Self {
        Nrf24Params {
            channel: 2,
            rate_kbps: 1000,
            addr_width: 5,
            address: [0xE7; 5],
            crc_bits: 16,
            auto_ack: true,
            retry_delay: 0,
            retry_count: 3,
            payload_len: 0,
            power: 3,
            promiscuous: false,
        }
    }
}

impl Nrf24Params {
    /// The CONFIG payload (radio byte first).
    pub fn bytes(&self) -> Vec<u8> {
        let rate = match self.rate_kbps {
            250 => 0,
            2000 => 2,
            _ => 1,
        };
        let crc = match self.crc_bits {
            0 => 0,
            8 => 1,
            _ => 2,
        };
        let mut v = vec![
            wire::RADIO_NRF24,
            self.channel.min(125),
            rate,
            self.addr_width.clamp(3, 5),
        ];
        v.extend_from_slice(&self.address);
        v.extend_from_slice(&[
            crc,
            u8::from(self.auto_ack),
            self.retry_delay.min(15),
            self.retry_count.min(15),
            self.payload_len.min(32),
            self.power.min(3),
            u8::from(self.promiscuous),
        ]);
        v
    }
}

/// BLE: scan advertising (or advertise), channels 37..39 as bits 0..2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BleParams {
    pub advertise: bool,
    pub channel_mask: u8,
    pub active_scan: bool,
    pub power: u8,
}

impl Default for BleParams {
    fn default() -> Self {
        BleParams {
            advertise: false,
            channel_mask: 7,
            active_scan: false,
            power: 4,
        }
    }
}

/// WiFi observation: `scan` (active scan) or listen; channel 0 = hop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WifiParams {
    pub scan: bool,
    pub channel: u8,
    pub hop_ms: u16,
}

impl Default for WifiParams {
    fn default() -> Self {
        WifiParams {
            scan: false,
            channel: 0,
            hop_ms: 250,
        }
    }
}

/// The note that goes with the Arm switch.
pub const TX_WARNING: &str = "Transmitting needs a licence or an allowed band where you are; the Arm switch is your decision, nothing here blocks it.";

#[derive(Default)]
struct Wait {
    seq: u8,
    kind: u8,
    reply: Option<Vec<u8>>,
}

struct Shared {
    state: Mutex<State>,
    wait: Mutex<Wait>,
    cv: Condvar,
    port: Mutex<Option<Box<dyn Port>>>,
    run: AtomicBool,
    seq: Mutex<u8>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn now_unix() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

/// The ESP32 radio.
pub struct Radio {
    sh: Arc<Shared>,
    th: Option<std::thread::JoinHandle<()>>,
}

impl Default for Radio {
    fn default() -> Self {
        Self::new()
    }
}

impl Radio {
    pub fn new() -> Self {
        Radio {
            sh: Arc::new(Shared {
                state: Mutex::new(State::default()),
                wait: Mutex::new(Wait::default()),
                cv: Condvar::new(),
                port: Mutex::new(None),
                run: AtomicBool::new(false),
                seq: Mutex::new(0),
            }),
            th: None,
        }
    }

    /// A copy of what was heard.
    pub fn snapshot(&self) -> State {
        lock(&self.sh.state).clone()
    }

    /// Change the lists (for example to clear them).
    pub fn with_state<R>(&self, f: impl FnOnce(&mut State) -> R) -> R {
        f(&mut lock(&self.sh.state))
    }

    pub fn connected(&self) -> bool {
        lock(&self.sh.state).info.connected
    }

    /// The reader thread. It holds the port only for one short read, so
    /// that the writers get it between the reads.
    fn reader(sh: Arc<Shared>) {
        let mut p = Parser::default();
        let mut buf = [0u8; 256];
        while sh.run.load(Ordering::SeqCst) {
            let r = match lock(&sh.port).as_mut() {
                Some(port) => port.read(&mut buf, Duration::from_millis(20)),
                None => Ok(0),
            };
            if r.as_ref().is_ok_and(|n| *n == 0) {
                std::thread::sleep(Duration::from_millis(2));
            }
            let n = match r {
                Ok(n) => n,
                Err(_) => {
                    let mut st = lock(&sh.state);
                    st.info.connected = false;
                    st.note("serial port closed".into());
                    sh.run.store(false, Ordering::SeqCst);
                    break;
                }
            };
            for f in p.feed(&buf[..n]) {
                if f.kind == wire::HELLO_ACK || f.kind == wire::ACK {
                    let mut w = lock(&sh.wait);
                    if f.kind == w.kind && f.seq == w.seq {
                        w.reply = Some(f.payload);
                        sh.cv.notify_all();
                    }
                    continue;
                }
                lock(&sh.state).on_frame(f.kind, &f.payload, now_unix());
            }
            lock(&sh.state).host_bad = p.bad;
        }
    }

    fn write_frame(&self, kind: u8, payload: &[u8], seq: u8) -> Result<(), String> {
        let f = wire::encode(kind, seq, payload).ok_or("payload too long")?;
        let mut slot = lock(&self.sh.port);
        let p = slot.as_mut().ok_or("not connected")?;
        p.write(&f)
            .map_err(|e| format!("write to the serial port failed: {e}"))
    }

    fn next_seq(&self) -> u8 {
        let mut s = lock(&self.sh.seq);
        *s = if *s == 255 { 1 } else { *s + 1 };
        *s
    }

    /// Send a request and wait for its reply (`expect`); the reply payload.
    fn request(
        &self,
        kind: u8,
        payload: &[u8],
        expect: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, String> {
        let seq = self.next_seq();
        *lock(&self.sh.wait) = Wait {
            seq,
            kind: expect,
            reply: None,
        };
        self.write_frame(kind, payload, seq)?;
        let w = lock(&self.sh.wait);
        let (mut w, _) = self
            .sh
            .cv
            .wait_timeout_while(w, timeout, |w| w.reply.is_none())
            .unwrap_or_else(|e| e.into_inner());
        w.reply
            .take()
            .ok_or_else(|| "no answer from the device".to_string())
    }

    fn ack_ok(&self, kind: u8, payload: &[u8]) -> Result<(), String> {
        if !self.sh.run.load(Ordering::SeqCst) {
            return Err("not connected".into());
        }
        let r = self.request(kind, payload, wire::ACK, Duration::from_millis(1500))?;
        match r.get(1).copied().unwrap_or(0) {
            0 => Ok(()),
            s => Err(wire::status_text(s).into()),
        }
    }

    /// Take the link and do the HELLO handshake. Transmit is off after this.
    pub fn connect(&mut self, port: Box<dyn Port>, port_name: &str) -> Result<(), String> {
        self.disconnect();
        *lock(&self.sh.port) = Some(port);
        self.sh.run.store(true, Ordering::SeqCst);
        let sh = self.sh.clone();
        self.th = Some(
            std::thread::Builder::new()
                .name("esp32-radio".into())
                .spawn(move || Radio::reader(sh))
                .map_err(|e| e.to_string())?,
        );
        // A board that has just reset may need a moment: try twice.
        let mut r = Err(String::new());
        for _ in 0..2 {
            r = self.request(
                wire::HELLO,
                &[wire::PROTO_VERSION],
                wire::HELLO_ACK,
                Duration::from_millis(1200),
            );
            if r.is_ok() {
                break;
            }
        }
        let d = match r {
            Ok(d) if d.len() >= 6 && d[0] == wire::PROTO_VERSION => d,
            Ok(d) if d.len() >= 6 => {
                self.disconnect();
                return Err(format!(
                    "the firmware speaks protocol version {}, this program needs {}",
                    d[0],
                    wire::PROTO_VERSION
                ));
            }
            Ok(_) => {
                self.disconnect();
                return Err("unexpected answer".into());
            }
            Err(e) => {
                self.disconnect();
                return Err(e);
            }
        };
        let mut st = lock(&self.sh.state);
        let nl = usize::from(d[5]).min(d.len() - 6);
        st.info = super::state::DeviceInfo {
            connected: true,
            proto_version: d[0],
            fw_major: d[1],
            fw_minor: d[2],
            chip: d[3],
            radios: d[4],
            name: crate::proto::printable(&d[6..6 + nl]),
        };
        let note = format!("connected: {} on {port_name}", st.info.name);
        st.note(note);
        Ok(())
    }

    pub fn disconnect(&mut self) {
        if self.sh.run.load(Ordering::SeqCst) {
            let seq = self.next_seq();
            let _ = self.write_frame(wire::STOP, &[], seq);
        }
        self.sh.run.store(false, Ordering::SeqCst);
        if let Some(t) = self.th.take() {
            let _ = t.join();
        }
        *lock(&self.sh.port) = None;
        lock(&self.sh.state).info.connected = false;
    }

    pub fn configure_nrf24(&self, p: &Nrf24Params) -> Result<(), String> {
        self.ack_ok(wire::CONFIG, &p.bytes())
    }

    pub fn configure_ble(&self, p: &BleParams) -> Result<(), String> {
        self.ack_ok(
            wire::CONFIG,
            &[
                wire::RADIO_BLE,
                u8::from(p.advertise),
                p.channel_mask & 7,
                u8::from(p.active_scan),
                p.power.min(7),
            ],
        )
    }

    pub fn configure_wifi(&self, p: &WifiParams) -> Result<(), String> {
        let h = p.hop_ms.to_le_bytes();
        self.ack_ok(
            wire::CONFIG,
            &[
                wire::RADIO_WIFI,
                u8::from(p.scan),
                p.channel.min(14),
                h[0],
                h[1],
            ],
        )
    }

    pub fn configure_ieee802154(&self, channel: u8, promiscuous: bool) -> Result<(), String> {
        self.ack_ok(
            wire::CONFIG,
            &[
                wire::RADIO_IEEE802154,
                channel.clamp(11, 26),
                u8::from(promiscuous),
            ],
        )
    }

    /// Receive on one radio.
    pub fn start(&self, radio: u8) -> Result<(), String> {
        self.ack_ok(wire::START, &[radio])
    }

    /// Everything off.
    pub fn stop(&self) -> Result<(), String> {
        self.ack_ok(wire::STOP, &[])
    }

    /// The Arm switch: the transmit gate of this session.
    pub fn set_tx_enable(&self, on: bool) -> Result<(), String> {
        self.ack_ok(wire::TX_ENABLE, &[u8::from(on)])
    }

    /// Send one nRF24 packet (refused by the device until Arm).
    pub fn send_nrf24(&self, data: &[u8], no_ack: bool) -> Result<(), String> {
        if data.len() > 32 {
            return Err("an nRF24 packet holds at most 32 bytes".into());
        }
        lock(&self.sh.state).tx_result = None;
        let mut v = vec![wire::RADIO_NRF24, u8::from(no_ack), data.len() as u8];
        v.extend_from_slice(data);
        self.ack_ok(wire::TX, &v)
    }
}

impl Drop for Radio {
    fn drop(&mut self) {
        self.disconnect();
    }
}

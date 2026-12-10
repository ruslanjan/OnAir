// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The byte link to a rig or rotator: a TCP connection or a serial port,
//! with timeouts. [`Port`] adds the buffer for reading up to a terminator.

use rusty_air_sdr_core::{Error, Result};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::{Duration, Instant};

/// A link: bytes out, bytes in with a timeout.
pub trait Link: Send {
    fn send(&mut self, data: &[u8]) -> std::io::Result<()>;
    /// Waits up to `timeout` for bytes; Ok(0) = nothing came.
    fn recv(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize>;
}

impl Link for TcpStream {
    fn send(&mut self, data: &[u8]) -> std::io::Result<()> {
        self.write_all(data)
    }
    fn recv(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
        self.set_read_timeout(Some(timeout.max(Duration::from_millis(1))))?;
        match self.read(buf) {
            Ok(0) => Err(std::io::Error::new(
                std::io::ErrorKind::ConnectionAborted,
                "the other side closed the connection",
            )),
            Ok(n) => Ok(n),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                Ok(0)
            }
            Err(e) => Err(e),
        }
    }
}

/// Connects with a 3 s timeout (no Nagle: commands are small).
pub fn tcp(host: &str, port: u16) -> Result<TcpStream> {
    let addrs: Vec<_> = (host, port)
        .to_socket_addrs()
        .map_err(|e| Error::Device(format!("cannot find {host}: {e}")))?
        .collect();
    let mut last = None;
    for a in addrs {
        match TcpStream::connect_timeout(&a, Duration::from_secs(3)) {
            Ok(s) => {
                let _ = s.set_nodelay(true);
                s.set_write_timeout(Some(Duration::from_secs(2)))?;
                return Ok(s);
            }
            Err(e) => last = Some(e),
        }
    }
    Err(Error::Device(format!(
        "cannot connect to {host}:{port}: {}",
        last.map_or_else(|| "no address".to_owned(), |e| e.to_string())
    )))
}

#[cfg(feature = "serial")]
struct Serial(Box<dyn serialport::SerialPort>);

#[cfg(feature = "serial")]
impl Link for Serial {
    fn send(&mut self, data: &[u8]) -> std::io::Result<()> {
        self.0.write_all(data)?;
        self.0.flush()
    }
    fn recv(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
        self.0.set_timeout(timeout.max(Duration::from_millis(1)))?;
        match self.0.read(buf) {
            Ok(n) => Ok(n),
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(e),
        }
    }
}

/// Opens a serial port, 8N1, no flow control. RTS and DTR are set low:
/// many rig interfaces key the transmitter on them.
pub fn serial(path: &str, baud: u32) -> Result<Box<dyn Link>> {
    #[cfg(feature = "serial")]
    {
        let mut p = serialport::new(path, baud)
            .timeout(Duration::from_millis(100))
            .open()
            .map_err(|e| {
                Error::Device(format!(
                    "cannot open the serial port {path}: {e} (is another program using it?)"
                ))
            })?;
        let _ = p.write_request_to_send(false);
        let _ = p.write_data_terminal_ready(false);
        Ok(Box::new(Serial(p)))
    }
    #[cfg(not(feature = "serial"))]
    {
        let _ = baud;
        Err(Error::Unsupported(format!(
            "this build has no serial ports ({path})"
        )))
    }
}

/// The serial ports of this computer (names), empty when they cannot be read.
pub fn serial_ports() -> Vec<String> {
    #[cfg(feature = "serial")]
    {
        serialport::available_ports()
            .map(|v| v.into_iter().map(|p| p.port_name).collect())
            .unwrap_or_default()
    }
    #[cfg(not(feature = "serial"))]
    {
        Vec::new()
    }
}

/// A link with a read buffer.
pub struct Port {
    link: Box<dyn Link>,
    buf: Vec<u8>,
    pub timeout: Duration,
}

impl Port {
    pub fn new(link: Box<dyn Link>, timeout: Duration) -> Port {
        Port {
            link,
            buf: Vec::new(),
            timeout,
        }
    }

    pub fn send(&mut self, data: &[u8]) -> Result<()> {
        self.link
            .send(data)
            .map_err(|e| Error::Device(format!("the rig link failed: {e}")))
    }

    /// Forgets what came in and was not read (old replies, broadcasts).
    pub fn drain(&mut self) -> Result<()> {
        self.buf.clear();
        let mut b = [0u8; 256];
        while self.recv(&mut b, Duration::from_millis(1))? > 0 {}
        Ok(())
    }

    fn recv(&mut self, b: &mut [u8], t: Duration) -> Result<usize> {
        self.link
            .recv(b, t)
            .map_err(|e| Error::Device(format!("the rig link failed: {e}")))
    }

    /// The bytes up to and with `term` (any of the terminators), within the timeout.
    pub fn read_until(&mut self, terms: &[u8]) -> Result<Vec<u8>> {
        let deadline = Instant::now() + self.timeout;
        loop {
            if let Some(i) = self.buf.iter().position(|b| terms.contains(b)) {
                return Ok(self.buf.drain(..=i).collect());
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(Error::Device(
                    "no answer from the rig (check the cable, the baud rate and the address)"
                        .into(),
                ));
            }
            let mut b = [0u8; 512];
            let n = self.recv(&mut b, left.min(Duration::from_millis(100)))?;
            self.buf.extend_from_slice(&b[..n]);
        }
    }

    /// One text line (the terminator and white space removed).
    pub fn line(&mut self) -> Result<String> {
        let b = self.read_until(b"\n\r")?;
        Ok(String::from_utf8_lossy(&b).trim().to_owned())
    }

    /// The next non-empty line.
    pub fn text_line(&mut self) -> Result<String> {
        loop {
            let l = self.line()?;
            if !l.is_empty() {
                return Ok(l);
            }
        }
    }
}

/// Fakes for the tests: an in-memory device that answers each write.
#[cfg(test)]
pub mod fake {
    use super::*;
    use std::sync::{Arc, Mutex};

    pub type Answer = Box<dyn FnMut(&[u8]) -> Vec<u8> + Send>;

    /// A serial device: `answer` gets each write and returns the reply bytes.
    pub struct FakeSerial {
        pub answer: Answer,
        pending: Vec<u8>,
        pub written: Arc<Mutex<Vec<Vec<u8>>>>,
    }

    impl FakeSerial {
        pub fn new(answer: Answer) -> (FakeSerial, Arc<Mutex<Vec<Vec<u8>>>>) {
            let w: Arc<Mutex<Vec<Vec<u8>>>> = Default::default();
            (
                FakeSerial {
                    answer,
                    pending: Vec::new(),
                    written: Arc::clone(&w),
                },
                w,
            )
        }
    }

    impl Link for FakeSerial {
        fn send(&mut self, data: &[u8]) -> std::io::Result<()> {
            self.written.lock().unwrap().push(data.to_vec());
            let r = (self.answer)(data);
            self.pending.extend(r);
            Ok(())
        }
        fn recv(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
            if self.pending.is_empty() {
                std::thread::sleep(timeout.min(Duration::from_millis(2)));
                return Ok(0);
            }
            let n = buf.len().min(self.pending.len());
            buf[..n].copy_from_slice(&self.pending[..n]);
            self.pending.drain(..n);
            Ok(n)
        }
    }

    /// A loopback text server: each received line goes to `answer`; the
    /// reply is written back. Returns the port.
    pub fn line_server(mut answer: impl FnMut(&str) -> String + Send + 'static) -> u16 {
        let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        std::thread::spawn(move || {
            for s in l.incoming() {
                let Ok(mut s) = s else { return };
                let mut line = Vec::new();
                let mut b = [0u8; 256];
                'conn: while let Ok(n) = s.read(&mut b) {
                    if n == 0 {
                        break;
                    }
                    for &c in &b[..n] {
                        if c != b'\n' && c != b'\r' {
                            line.push(c);
                            continue;
                        }
                        let t = String::from_utf8_lossy(&line).trim().to_owned();
                        line.clear();
                        if !t.is_empty() && s.write_all(answer(&t).as_bytes()).is_err() {
                            break 'conn;
                        }
                    }
                }
            }
        });
        port
    }
}

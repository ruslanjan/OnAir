# rusty-air-sdr-remote

Network services of RustyAirSDR: the remote-control API and its web page, the WebSocket stream, the MCP server, the rtl_tcp share
server, the data feeds, MQTT, PSK Reporter and the Wireshark output. The `rustyairsdr-server` binary is a headless engine with these
services. Platform package `net` (see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md)).

## Safety rules

* Every service is off until the user turns it on (`NetSettings::default()` has all services off).
* Every listener binds to 127.0.0.1 unless the user selects LAN. The API and the MCP port on the LAN need a token of 16 characters
  or more. A foreign `Origin` or a non-loopback `Host` on a loopback connection is refused (DNS rebinding).
* Nothing goes to the internet unless the user turns on that output (APRS-IS, PSK Reporter, MQTT to a remote broker, UDP feeds to a
  remote address).
* The servers never block the engine thread or the UI thread. The owner publishes snapshots and decodes to the `Bridge`; network
  threads read the last published state. All queues are bounded, and drops are counted.
* There is no MCP tool for files, programs, settings, keys or transmitting.

## Modules

| Module | What it does | C++ source |
|---|---|---|
| `bridge` | The link between the engine owner and the servers: snapshots, controls, the message ring, audio listeners, JSON answers | `server/server_host.cpp`, `core/src/net/remote_json.cpp` |
| `policy` | Routes, tokens, rate limit, message lines, metrics text, rigctl commands | `core/src/net/api_policy.cpp` |
| `net` | Small blocking TCP server (thread per client, client limit) and HTTP/1.1 request reader | `core/src/net/api_servers.cpp` |
| `api` | HTTP API `/api/v1/...`, `/events`, WebSocket `/api/v1/ws` (telemetry, spectrum, events, audio), static files under `/app/`, `/mcp` | `core/src/net/remote_api.cpp`, `core/src/engine/http_web.cpp` |
| `mcp` | MCP server (JSON-RPC 2.0) over stdio and streamable HTTP: tools, the guide, activity log, rate limit | `core/src/mcp/` |
| `share` | rtl_tcp share server: an IQ tap gives 8-bit IQ to clients; client commands only when allowed | `core/src/net/share_server.cpp` |
| `feeds`, `feeds_fmt` | SBS-1 (30003), Beast (30005), KISS TCP (8001), AIS / ACARS / GNSS / BLE / LoRa UDP, APRS-IS | `core/src/net/feeds.cpp`, `feeds_fmt.cpp`, `feed_targets.cpp` |
| `mqtt` | MQTT 3.1.1 client (own encoder, no library): topic templates, QoS 0 and 1, rate limit | `core/src/integrations/mqtt.cpp` |
| `pskreporter` | PSK Reporter IPFIX encoder, batcher and UDP sender; spots from decodes with a `call` field | `core/src/net/pskreporter.cpp` |
| `wirecap` | pcap / pcapng files and a live capture port (127.0.0.1) with GSMTAP, radiotap, LoRaTap and user link types | `core/src/wirecap/` |
| `services` | `NetSettings` (serde JSON) and `NetServices`: all services in one object; applies only the changed parts | `server/server_config.cpp` |
| `bin/rusty-air-sdr-server.rs` (binary `rustyairsdr-server`) | The headless server | `server/main.cpp` |

`assets/index.html` is the page of C++ `server/web_ui.h` (served at `/`). The browser app in `web/rusty-air-sdr-app` is static: run
`rustyairsdr-server --api --app-root ../web/rusty-air-sdr-app` to serve it under `/app/`. This crate does not change `web/`.

## rustyairsdr-server

```
rustyairsdr-server --api                                  # API and web page on http://127.0.0.1:8785/
rustyairsdr-server --api --lan --new-token                # on the LAN with a new token (printed)
rustyairsdr-server --api --device 1 --mode ais --freq 162 --autostart
rustyairsdr-server --mcp-stdio                            # MCP for an AI assistant (stdin / stdout)
rustyairsdr-server --mcp-http --mcp-token <16+ chars>     # MCP on http://127.0.0.1:8786/mcp
rustyairsdr-server --share-rtltcp 1234                    # rtl_tcp share server on 127.0.0.1:1234
rustyairsdr-server --config server.json                   # settings file; --write-config writes one
```

The default ports are not the ports of OnAir SDR, so both programs can run at the same time: API and web page 8785
(OnAir SDR: 8765), MCP 8786 (8766), Wireshark live capture 47390 (47290). The OnAir extcap program connects to 47290 by
default: start it with `--port 47390` to read from RustyAirSDR.

`--device` takes a number from `--list-devices`, `test`, `rtl_tcp:HOST:PORT`, a driver key with arguments (`hackrf:serial=...`)
or an IQ file. The settings file holds `net` (all `NetSettings`: api, mcp, share, feeds, mqtt, wire, psk), `device`, `mode`,
`freq_mhz`, `autostart` and `app_root`. The file holds tokens and passwords as plain text: keep it private.

### The token and the network

The token goes in the header `Authorization: Bearer <token>` and nowhere else. A request with `?token=` in its address is
refused (400): an address is kept in the browser history, in copied links and in the logs of proxies. If you used such an
address before, make a new token (`--new-token`).

- A program: `curl -H "Authorization: Bearer <token>" http://host:8785/api/v1/status`.
- The web page: open `http://host:8785/#token=<token>` (the part after `#` is never sent over the network; the page takes
  it and removes it from the address bar), or open `http://host:8785/` and type the token when the page asks. The page keeps
  the token for that browser tab only. The page itself is a static file and needs no token.
- A WebSocket from a browser cannot set a header: the page offers the subprotocols `rusty_air_sdr.v1` and
  `rusty_air_sdr.bearer.<the bytes of the token in hexadecimal>`. Other clients send the header.

The server speaks plain HTTP: it has no TLS. On 127.0.0.1 that is safe. With `--lan`, everyone on that network segment who
can see the traffic can read the token and the data. Use `--lan` as it is only on a network that you trust (a home LAN, a
VPN such as WireGuard or Tailscale, an SSH tunnel: `ssh -L 8785:127.0.0.1:8785 host`). For any other network, do not use
`--lan`: keep the server on 127.0.0.1 and put a TLS reverse proxy on the same computer in front of it. The profile:

- start the server with `--token <token> --token-local` (the proxy connects from 127.0.0.1, so without `--token-local` its
  requests would need no token);
- the proxy ends TLS with a real certificate and sends to `127.0.0.1:8785`;
- the proxy sets `Host` to `127.0.0.1:8785`, and `Origin` (when the request has one) to `http://127.0.0.1:8785`: the server
  refuses a loopback connection with another Host name and a request whose Origin is not its Host. Because the proxy then
  hides the real Origin from the server, the proxy itself must refuse a request whose Origin is not its own public address;
- the proxy passes `Authorization`, `Upgrade`, `Connection` and `Sec-WebSocket-*` unchanged, and does not log
  `Authorization` or `Sec-WebSocket-Protocol`.

For example with Caddy (a sketch: check it against your version of Caddy, it is not run by the tests of this repository):

```
radio.example.org {
    @foreign {
        header Origin *
        not header Origin https://radio.example.org
    }
    respond @foreign 403
    reverse_proxy 127.0.0.1:8785 {
        header_up Host 127.0.0.1:8785
        header_up Origin http://127.0.0.1:8785
    }
}
```

Extra endpoints: `GET /api/v1/x/server`, `POST /api/v1/x/demod` (only `auto`), `POST /api/v1/x/autostart`,
`POST /api/v1/x/param` (`{"key":..., "value":...}`: a receiver setting).

## App panel

`crates/rusty-air-sdr-app/src/panels/net.rs` adds the panel "Network services" (`net_services`, menu Network). The user edits the settings
and clicks Apply. The panel shows the state of each service and the MCP activity log, and copies the Claude Code and Claude Desktop
set-up text. The panel runs the controls of network clients through the app (tune, mode, start, stop, gain, volume, settings);
the app keeps its own source. The settings are saved with the panel (JSON).

## Tests

`cargo test -p rusty-air-sdr-remote` (45 tests, about 3 s; loopback only, no internet):

* API on a loopback port: routes, methods, tokens, LAN token rule, rate limit, Origin and Host checks, static files and path
  escapes, `/events`, `/metrics`, controls reach the bridge.
* WebSocket: the RFC 6455 handshake vector, subscribe, binary spectrum, events, audio, ping, close, unmasked frame (1002).
* MCP: initialize and version choice, tools/list, tool calls, errors, rate limit, result size limit, stdio transport, HTTP.
* Feeds: SBS, Beast and KISS / AX.25 frames against the C++ `tests/net/test_feeds.cpp` vectors; NMEA checksums; ACARS JSON;
  TCP servers and UDP targets on loopback.
* MQTT: variable length integers, packets, topic templates, a client against a fake broker on loopback.
* PSK Reporter: the checks of C++ `tests/net/test_pskreporter.cpp` (templates, records, 300 spots over several packets, batcher,
  validators, five bands), off by default, sends only through the test sender.
* rtl_tcp share: 8-bit conversion, the header, data to a client, commands refused unless allowed.
* Wireshark: pcap and pcapng headers and records read back, GSMTAP, radiotap, LoRaTap, files per mode, live port.
* Services: all off by default and on loopback, JSON round trip, start and stop of listeners, `/mcp` gate, LAN error.
* rustyairsdr-server: `--device` texts, extra endpoints.

## Not ported

* TLS (`tls_conn.cpp`, `--tls-cert`, `--tls-key`). Use a reverse proxy for HTTPS. `rustls` can be added later.
* RustyAirSDR Web host features of `server/main.cpp`: web rooms, the directory (`--directory-*`), app sessions and `--app-password`
  (`server/app/`), web decoders (`server/web/`), `results/web_options*`, `results/web_schema*`.
* Monitor demodulator choice (`x/demod` usb / lsb / nfm / am): the Rust engine plays the audio of the mode.
* IQ recording through the API (`/recording/start`): `Ep::RecordStart` answers "not available"; the `audio` package owns recording.
* Rotator, memories, sessions, scheduler and TX endpoints answer "not available" (other packages own them).
* Uploads and clients: WSPRnet, SondeHub and sonde upload, SatNOGS, APRS gate rules (`aprs_gate.cpp`, the APRS-IS feed exists),
  Chromecast / cast, FeliNet, KiwiSDR list, HTTP/2 client, TS-2000 CAT server (`cat_ts2000.cpp`),
  network radios (`netradio.cpp`, `nettuner.cpp`: package `sdr`).
* Integrations: chat bots and commands (`integrations.cpp`, `commands.cpp`), message archive (`msg_archive.cpp`).
* `--accept-codec-notice`, `--list-audio`, `--audio-iq` of the C++ server.

## LAN swarm

`src/swarm/` is the port of `core/src/net/swarm*.cpp` (the window is `crates/rusty-air-sdr-app/src/panels/swarm/`, menu
Network > LAN swarm). The wire formats are the same as in the C++ program, so both programs see each other. The
swarm is off at each start, uses the local subnet only (multicast TTL 1, private addresses), and carries no IQ and
no audio. Control needs a one-time pairing; the command whitelist has no transmit, key, settings or token command.
See `docs/LAN-SWARM.md` of the repository for the protocol and the threat model.

Differences from C++: discovery also works on Windows (the `if-addrs` and `socket2` crates); the random numbers come
from the operating system (`getrandom`); `set_gain` and `set_rate` work in the app; all network work of the window
runs on worker threads. Not done (as in C++): the node's own scan (`scan_slice` answers "this node cannot scan
yet"), pooled tracks on the map, a QR code of the pairing code. Memory sync adds the memories that a node lacks; it
does not change the name or notes of a memory that is on both nodes.

## Dependencies

Only workspace crates (`serde`, `serde_json`, `crossbeam-channel`, `clap`, `log`, `env_logger`) and `rust/rusty_air_sdr_net` (HTTP head,
WebSocket frames, SHA-1 and base64). All are MIT or Apache-2.0, or GPL-3.0-or-later (RustyAirSDR's own).

Licence: GPL-3.0-or-later. Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

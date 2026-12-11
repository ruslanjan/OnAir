# rusty-air-sdr-mode-zigbee

OnAir modes on IEEE 802.15.4 and other low-power IoT radios. Receive only; nothing is decrypted beyond what the C++ app does.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

### `zigbee` - Zigbee / 802.15.4 (core/src/zigbee)

One 802.15.4 channel at 4 Msps: the 2.4 GHz O-QPSK PHY (2 Mchip/s half-sine, 16 x 32-chip sequences, 250 kbit/s), or the
sub-GHz BPSK PHY (868.3 MHz 300 kchip/s, 906 - 924 MHz 600 kchip/s), picked from the tuned frequency or the `phy` setting.
Every frame with a good FCS (with a soft second try over the four least sure symbols) is decoded: MAC header (type, security,
PAN IDs, short / extended addresses, sequence, version), MAC commands, the Zigbee beacon payload, the NWK header (source,
destination, radius, sequence, source IEEE, relays) and the APS header when the NWK payload is clear. Tables: networks, devices
(vendor from the OUI), frame types. Test signal: the C++ generator's schedule (scan, beacon, association, data request + ack,
Device_annce, link status, NWK-encrypted traffic, a second network), plus a BPSK waveform (the C++ has no sub-GHz generator).

### `thread` - Thread (core/src/zigbee, core/src/thread)

The same receiver with the Thread view: Thread beacons (network name, extended PAN ID, version), 6LoWPAN (mesh header,
fragments, IPHC, UDP ports), MLE / CoAP / TMF / Matter (clear message header) where the frame is sent without MAC security.
Encrypted frames show the header, frame counter and key index. Test signal: a new Thread schedule (beacon, MLE discovery,
CoAP TMF, Matter on an unsecured session, link-encrypted data, data request).

### `whart` - WirelessHART (core/src/whart)

A 20 Msps capture at 2440 MHz is split into every 802.15.4 channel it holds whole (17 - 19; any centre and rate work, one
channel of unknown number below 5 Msps), each with its own O-QPSK demodulator, so the hopping does not matter. DLPDUs (DL
specifier, priority, network / join key, ACK, Advertise with ASN, join control and channel map, Keep-Alive, Disconnect, Data
with the network header: TTL, graph, ASN snippet, addresses, proxy and source routes). The MIC is shown, never checked;
payloads stay encrypted. Tables: networks, devices (nickname, EUI-64, role, joined), frames per channel, packet types.
Setting `channels` limits the channels. Test signal: the C++ schedule (14 DLPDUs in 10 ms slots, two networks).
Fixed: the C++ schedule hops over 11 - 25 while its own 20 Msps window at 2440 MHz holds only 17 - 19, so most test frames
were never received; the Rust schedule hops over the channels the receiver listens to.

### `sigfox` - Sigfox (core/src/sigfox, core/src/ism/ism_sigfox.cpp)

The 200 kHz macro channel at 400 ksps (the dial at 0 Hz). A ~100 Hz spectrogram over +-98 kHz finds narrow carriers; each
finished carrier is demodulated at 100 and 600 bit/s (fine frequency from the squared signal, symbol timing, drift-corrected
differential bits, both polarities), then preamble, frame type (1 bit error allowed), the rank's convolution code and the CRC.
The three repetitions are merged into one message (one decode per message, the table shows ranks, frequencies and level).
Device ID, counter, payload or single bit, downlink request, authentication code (shown, never checked). Waterfall image.
Test signal: the C++ one (four made-up devices, three ranks each, random frequencies within +-80 kHz).

### `sidewalk` - Amazon Sidewalk (core/src/sidewalk)

A 2 Msps capture at 915 MHz: every 200 kHz grid channel inside 45 % of the rate (nine here) is mixed to 0 Hz and averaged to
200 kHz; every 0.25 s each channel is searched for 50 kbit/s GFSK frames (preamble + sync 0x904E, PHR, PN9 de-whitening with
both seeds, FCS with four CCITT variants). Link Layer beacons (gateway and PAN IDs, cloud and load state, hop seed and
sequence) and message headers (source, destination, sequence, payload length; payloads encrypted). The hop channel shuffler
is ported for the test signal. Tables: gateways, devices, frames per channel. Streaming here (the C++ re-mixed its whole
buffer every 0.25 s).

### `flipper_chat` - Flipper Zero Sub-GHz chat (core/src/esubghz)

The chat channel at 200 ksps: an energy detector marks each burst, which is FM demodulated, corrected for its carrier offset,
bit-timed on the preamble and searched for the sync word 0x464C (both polarities), length and CRC-16. Packets within 0.5 s
are joined into a message; with the `password` (key = SHA-256) or `key` (64 hex digits) setting, AES-256-GCM messages are
decrypted (as the Flipper app does) with the replay guard; plain lines are shown as text. One decode per message, the chat as
text and a table. Test signal: the C++ conversation (two Flippers, plain and encrypted lines with the password "onair", one
of three packets).

### `lora_raw` - LoRa (raw) (core/src/loraraw)

Plain LoRa at 1.2 Msps (the channel at 0 Hz): one channel filter per bandwidth searched (125 / 250 / 500 kHz or 62.5 kHz when
set), a demodulator per spreading factor (SF7 - SF12, or SF5 - SF12 when set), sync words 0x12 (or 0x12 / 0x34 / 0x2B), LDRO
automatic or set. The LoRa PHY is the mesh crate's (`rusty-air-sdr-mode-mesh::phy`, after gr-lora_sdr). Each frame with a good CRC
(or none) is one decode: bytes as hex and text, SF, bandwidth, coding rate, sync word, SNR, level, offset; a frame locked by two
settings is reported once. Test signal: the C++ schedule of nine frames.

### `lr_fhss` - LR-FHSS (core/src/lrfhss)

LoRaWAN LR-FHSS uplinks at 2 Msps (4096 samples a symbol; 0.5 and 1 Msps work too): carriers found by a per-symbol FFT against a
per-bin noise floor, the header (sync word in both polarities, tail-biting Viterbi, CRC-8) gives the hop sequence, every payload
fragment is cut at its known carrier, one inter-hop gap fitted to all fragments, Viterbi and CRC-16, then the LoRaWAN header
(the mesh crate's parser) and the data-rate label (EU868 DR8 - DR11, US915 DR5 / DR6). Header replicas are merged, each packet
decodes once. Framing, codes and hop generator follow Semtech's sx126x driver (The Clear BSD License, Copyright Semtech
Corporation 2021). Test signal: the C++ four LoRaWAN uplinks with three headers each.

### `wisun` - Wi-SUN FAN (core/src/wisun)

802.15.4g SUN FSK at 20 Msps around 921.5 MHz (2 Msps and up work, with fewer channels): a polyphase filter bank of ~300 kHz
bins, a burst detector per bin, then every band-plan channel of the bin at each FSK mode it carries (50 kbit/s h 1, 100 and
150 kbit/s h 0.5): FM discriminator, preamble + SFD search at eight phases, decision-directed slicing, PN9, FCS (CRC-32 with a
14-bit syndrome search over the weakest bits, or CRC-16), then the MAC header and Wi-SUN IEs with rust/rusty_air_sdr_wisun. Band plans
of all regions (auto from the frequency or set). One decode per frame; tables of frames, PANs, nodes (role, vendor, EAPOL
state, schedule) and links (acks with RSL). Secured frames stay encrypted. Test signal: the C++ 16-frame FAN network.

## Tests (`cargo test --release -p rusty-air-sdr-mode-zigbee`)

* Zigbee O-QPSK: all 12 frames at 30 dB; all but at most one at 4 dB SNR (in 2 MHz) with a +60 kHz offset and a +40 ppm clock
  error; a 5 Msps input with -40 kHz offset.
* BPSK 868 / 915: 4 frames at 10 dB (in the chip rate) with a 2 / -4 kHz offset.
* Thread: all 6 frames at 8 dB, +25 kHz, network name, MLE port, encrypted flag, networks table.
* WirelessHART: all 14 DLPDUs at 6 dB SNR (in 2 MHz) with +30 kHz and +30 ppm, at 20 Msps over three channels; a 4 Msps
  single-channel capture at 10 dB.
* Sigfox: the public example frame parses; all four devices with all three ranks at 14 dB in 100 Hz with -1.5 kHz and
  15 Hz/s drift (100 bit/s), and at 600 bit/s at 1.024 Msps; noise alone gives nothing.
* Sidewalk: every PHY variant (4 FCS conventions, 2 whitening seeds) round-trips; beacon and data frame at 12 dB (in
  200 kHz) with +3 kHz over a 2 Msps capture; a 1.2 Msps capture with the centre unknown.
* Flipper chat: AES-256-GCM matches NIST test case 16; two passes of the conversation (12 lines, decrypted) at 12 dB (in
  100 kHz) with +8 kHz offset; without a key at 1 Msps and -10 kHz the encrypted lines show as not readable.
* LoRa (raw): the whole nine-frame schedule found by the automatic search at 0 dB SNR (in 125 kHz) with +5 kHz and 20 ppm;
  SF9 / 125 kHz with sync word 0x34 at -8 dB; a sync word not searched gives nothing.
* LR-FHSS: header and payload round trip for all four coding rates with symbol errors; hop positions in range for every
  sequence; all four uplinks at 10 dB (in 488 Hz) with +1.2 kHz and 10 ppm at 0.5 Msps; at 6 dB with two noise seeds (5 dB
  fails sometimes); CR 2/3 at 2 Msps with -3 kHz.
* Wi-SUN: the builder's frames parse; all 16 frames at 20 dB (in 400 kHz) at 4 Msps, at 16 dB at 20 Msps over the whole ANZ
  band with +4 kHz and 30 ppm, at 18 dB with two noise seeds (the meter's frames then at 10 dB), at least 9 at 12 dB; a bad
  FCS gives nothing.
* Blocks of 1, 37 and 4096 samples give the same decodes; empty, NaN, huge and random input and 20 000 random PSDUs do not panic.

## Not ported

* LoRa (raw): implicit-header frames (the mesh crate's `Params` has no implicit header mode: wanted change below), the
  frequency-domain channeliser for three bandwidths (the time-domain one is used), the Signal Lab search and the wideband survey
  (loraraw_lab.cpp, loraraw_survey.cpp), the channel offset setting (the engine tunes the channel).
* LR-FHSS: input rates other than 0.5 / 1 / 2 Msps (the C++ resamples; the engine always delivers 2 Msps), the signal offset
  and the level history plot.
* Wi-SUN: decryption with a user-imported key (the C++ key store; AES-CCM*), the coded (FEC) PHY (counted only, as in the
  C++), 200 / 300 kbit/s modes of 600 kHz channels (the C++ skips them too), the pcap wire tap, the hop chart, the packets per
  second plot, saving and loading results.
* Flipper chat: sending lines (the transmitter): the Rust receiver API has no transmit path.
* Zigbee / Thread: the key store and decryption of the C++ (link keys, ZigBeeAlliance09, install codes), the PCAP writer, the wire
  tap, the topology map, the results file, the channel scan (the engine tunes one channel at a time).

## Wanted changes outside this crate

* `rusty-air-sdr-mode-mesh::phy::Params`: an implicit-header mode (fixed length, coding rate and CRC flag) so LoRa (raw) can decode
  implicit-header frames as the C++ does.
* THIRD_PARTY.md / REUSE.toml: add `rusty-air-sdr/modes/zigbee/src/lrfhss/proto.rs` to the Semtech sx126x_driver (LR-FHSS) row
  (The Clear BSD License, Copyright Semtech Corporation 2021), next to core/src/lrfhss/lrfhss_proto.cpp.

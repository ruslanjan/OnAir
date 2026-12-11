# rusty-air-sdr-mode-mesh

LoRa modes: **Meshtastic** (`meshtastic`), **MeshCore** (`meshcore`), **LoRa APRS** (`lora_aprs`), **MeshCom** (`meshcom`) and
**LoRaWAN** (`lorawan`). Port of `core/src/mesh/` (the C++ ran all five in one "Mesh (LoRa)" receiver; here each C++ row is its
own mode on the same code).

## How it works

* `phy/`: the LoRa physical layer, a port of `mesh_lora_code.cpp` and `mesh_lora_demod.cpp`: whitening, Hamming 4/5 - 4/8,
  diagonal interleaving, Gray mapping, header checksum, payload CRC; a channelizer (mixer + two FIR stages down to >= 2 x
  bandwidth); the demodulator (preamble search on de-chirped FFTs, sync word check, SFD alignment, fractional carrier / timing
  estimates, windowed-sinc symbol extraction, timing loop for clock drift, soft-decision Hamming decoding with a CRC list search,
  a second pass with the measured drift when the CRC fails). SF5 - SF12, any bandwidth the sample rate allows (62.5 kHz to
  812.5 kHz here), explicit or implicit header (`Params::implicit_len`: fixed length, coding rate and CRC flag, as
  ExpressLRS uses), CRC. The modulator of the test signal.
* `proto.rs`: the packet layers on `rust/rusty_air_sdr_mesh` (Meshtastic header / Data / ports, MeshCore header / payloads, LoRaWAN
  MAC headers, LoRa APRS TNC2, MeshCom frames) and `rust/rusty_air_sdr_ax25` (APRS information field), plus the key-dependent parts the
  C++ kept: Meshtastic AES-CTR with the public default key on every preset channel name and user keys (RustCrypto `aes` + `ctr`),
  MeshCore AES-128-ECB + HMAC-SHA256 group channels (Public, user channels, `#hashtag` channels) and Ed25519 advert signatures
  (`ed25519-dalek`). Packet builders for the test signal.
* `presets.rs`: Meshtastic regions / presets / slot frequencies (djb2 slot hash, LORA_24 wide bandwidths), the MeshCore
  community presets, LoRa APRS, MeshCom and LoRaWAN (EU868 / US915) plans.
* `directory.rs`: the MeshCore directory of public hashtag channels (3824 entries, from `meshcore_channels_data.cpp`,
  CC0-1.0 catalog); setting `directory` tries all of them.
* `rx.rs`: the receiver. Every setting of the mode's plan whose frequency fits the band gets a channel and a demodulator
  (one per frequency / bandwidth / SF; the coding rate comes from the frame header). Nothing fits: the primary setting is taken
  at the tuned frequency. Input is processed in fixed 4096-sample blocks (block-size independent).
* Output: one `Decode` per packet with a good CRC that parses (type, sender, text / detail, radio fields, `Decode::at` for
  positions: Meshtastic Position / NodeInfo, MeshCore adverts, APRS and MeshCom positions); `TableOut` `<id>_nodes` (nodes,
  stations or LoRaWAN devices: name, hardware, role, position, battery, SNR, packets, hops) and `<id>_messages`.
* Settings: Meshtastic region / preset / all presets / channels (`name=base64key; ...`); MeshCore region / preset / channels
  (`#tag; name=secret`) / directory; LoRa APRS and MeshCom preset; LoRaWAN region.

| mode | rate | default | plan |
|---|---|---|---|
| meshtastic | 2 MHz | 869.525 MHz | region preset slot (LongFast EU_868); optionally all presets; LORA_24 (812.5 kHz) |
| meshcore | 2 MHz | 869.618 MHz | every preset of the region inside the band (EU: SF7 / SF8 62.5 kHz, 869.525 SF11 250 kHz, 869.432 SF7); 2.4 GHz preset |
| lora_aprs | 500 kHz | 433.775 MHz | EU / PL / UK / 915 presets inside the band |
| meshcom | 1 MHz | 433.175 MHz | the MeshCom presets inside the band |
| lorawan | 1 MHz | 868.3 MHz | EU868 868.1 / 868.3 / 868.5 SF7 - SF12 (+ SF7 250 kHz), or US915 channels in the band |

## Tests (`cargo test --release -p rusty-air-sdr-mode-mesh`, about 7 s)

Generator (white noise at the stated SNR in the LoRa bandwidth, deterministic xorshift PRNG) through the receiver:

* Meshtastic LongFast: the whole scene (NodeInfo, text, position, device and environment telemetry, a direct message) at 0 dB;
  at **-15 dB** with a 9 kHz carrier offset and a 40 ppm clock error. Node and message tables, positions.
* MeshCore SF8 4/8 62.5 kHz: adverts (signature checked), Public channel texts (one relayed) at **-5 dB**, -2 kHz, -25 ppm
  (the probe decoded 3 of 4 at -10 dB, none at -15 dB).
* LoRa APRS SF12: positions, message, status at **-15 dB**.
* MeshCom SF11 4/6: position with battery, texts at **-10 dB**, +3 kHz, 20 ppm.
* LoRaWAN: three channels, SF7 / 8 / 9 / 10 / 12, data, join request, LinkCheckReq, DevStatusAns at **-5 dB**.
* Blocks of 1, 37 and 4096 samples give identical decodes; 2.4 GHz LoRa (Meshtastic LORA_24 812.5 kHz) decodes; the hashtag
  directory decrypts; every parameter round-trips; NaN / infinite / huge / empty input and pure noise give no panic and no decode.
* Unit tests: Hamming, whitening, CRC, sync symbols, encode / decode round trip for SF5 - SF12, CR 4/5 - 4/8, LDRO; implicit header
  round trip; clean frames through the demodulator with offsets (also implicit-header SF6 - SF9 at 500 kHz); crypto known answers (FIPS 180-2, RFC 4231, FIPS 197, RFC 8032); Meshtastic slot
  frequencies (869.525 / 906.875 MHz); packet round trips of all protocols.

## Changes from the C++ (bugs fixed)

* Frames whose CRC failed are counted in the status but never decoded (the C++ still parsed them and listed them with a
  "CRC error" note, which could create nodes from damaged bytes).
* The preamble search sums its three spectra afresh each window instead of keeping a running sum, which a NaN or overflow
  could poison for good; input is sanitised (non-finite -> 0, clipped at 1e4).

## Not ported

* Direct messages with the user's own private key: Meshtastic PKI (X25519 + AES-CCM) and MeshCore end-to-end DMs
  (`mesh_dm.cpp`, the voice-key store). These packets show as "encrypted (direct)".
* Sample-jump recovery after RTL-SDR sample drops (`recoverJumps`), the satellite Doppler loop (`cfoTrack`, used by the LoRa
  satellite mode), the FFT channel bank (`FdChannelizer`, a speed-up for many channels).
* All protocols in one receiver at once and the custom LoRa setting (the "LoRa (raw)" mode covers plain LoRa); the 1625 kHz
  2.4 GHz presets (ShortTurbo / LongTurbo on LORA_24) need more than the 2 MHz sample rate.
* Transmit and device roles: `mesh_tx.cpp`, `meshcore_tx.cpp`, the MeshCore companion node (`meshcore_node.cpp`), the LoRaWAN
  UDP packet forwarder (`lorawan_fwd.cpp`).
* Meshtastic channel URL import (`mesh_channel_url.cpp`), MeshCore preset download (api.meshcore.nz JSON), watch list alerts,
  report / results files, topology / census / coverage maps, feeds and automation events, the telemetry history table.
* SF5 / SF6 follow the SX126x layout as in the C++, not checked against a real radio.

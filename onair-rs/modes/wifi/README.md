<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# onair-mode-wifi

OnAir's 2.4/5/6 GHz wireless-network modes, ported from the C++ folders `core/src/wifi`, `core/src/espnow`, `core/src/ble`,
`core/src/bletrk`, `core/src/btc` and `core/src/auracast`. All of them only receive. They never transmit, associate, connect or pair, and
nothing protected is decrypted. Each mode has a test-signal generator, and every test is deterministic (fixed PRNG seeds).

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

Third-party code: `src/btc/proto.rs` (access-code and FHS handling) follows libbtbb (GPL-2.0-or-later), which is credited in that file.

| C++ row | id | input |
|---|---|---|
| Wi-Fi networks | `wi_fi_networks` | 20 Msps, one 20 MHz channel (2.4, 5 or 6 GHz) |
| ESP-NOW | `esp_now` | 20 Msps, one 2.4 GHz channel |
| Bluetooth LE | `bluetooth_le` | 4 Msps, one advertising channel |
| BLE tracker detector | `ble_tracker_detector` | 4 Msps, one advertising channel |
| Bluetooth Classic | `bluetooth_classic` | 20 Msps, the 1 MHz channels around the centre |
| Auracast | `auracast` | 16 Msps, the 2 MHz BLE channels in the window (7 at 2440 MHz) |

## Modes

* **Wi-Fi networks**: DSSS (1 and 2 Mbit/s, long and short preamble; Barker despreading, the PLCP header CRC-16) and OFDM (legacy 6 to
  12 Mbit/s, BPSK and QPSK; Schmidl-Cox and LTF timing, CFO, pilot tracking, Viterbi decoding). It uses the 802.11 OFDM pieces from
  `modes/halow` (convolutional code, Viterbi, scrambler, pilots, FFT). Only frames that pass the FCS are used. Beacons, probe responses
  and FILS discovery frames build the access-point table: SSID, BSSID with its vendor, channel and band, security (open, WEP, WPA, WPA2,
  WPA3, OWE), rates, 802.11n/ac/ax/be capabilities, country, neighbour reports, and the 6 GHz short SSID. Client devices are shown with
  hashed tags, along with their probe requests, a deauthentication-flood alarm and the EAPOL handshake count. Tables:
  `wifi_networks`, `wifi_clients` and `wifi_stats`.
* **ESP-NOW**: Espressif action frames (vendor-specific category, OUI 18:FE:34, type 4) received over the same DSSS and OFDM receiver.
  Shown per frame: sender and destination, version, payload (as text when it is printable), and whether the frame is protected. Only a
  protected frame's header is shown. Tables: `espnow_devices` and `espnow_stats`. Setting: `show_bad_fcs`.
* **Bluetooth LE**: the LE 1M demodulator. It filters at 650 kHz, runs a discriminator, and searches for the access address on all four
  sample phases. It fits a three-term bit model on the preamble, decodes the PDU with a 4-state Viterbi, then checks whitening and
  CRC-24. All advertising PDU types and advertising data are decoded (names, manufacturers, iBeacon, Eddystone, exposure notification).
  A CONNECT_IND is shown as a request only. Tables: `ble_devices` and `ble_stats`.
* **BLE tracker detector**: recognises Apple Find My, Tile, Chipolo, Samsung SmartTag and Google tags from the public structure of their
  advertisements. It follows them across address rotations and raises an alert for a tag that stays nearby. Identifiers are kept in
  memory for a short window only, and key bytes are never read.
* **Bluetooth Classic**: finds bursts by FFT channel energy and skips wideband (Wi-Fi) bursts. Each channel is mixed to 4 Msps and
  demodulated by discriminator. The receiver searches for the 64-bit sync word (LAP, BCH parity), then decodes the FHS packet (FEC 2/3,
  HEC, CRC): BD_ADDR with its vendor, class of device and clock. Tables: `btc_devices` and `btc_stats`.
* **Auracast**: a channelizer (mix, 33-tap low-pass filter, decimation to 4 Msps) feeds the BLE demodulator on every channel in the
  window. It searches for the advertising access address and for the periodic-train access addresses taken from SyncInfo. From the
  AUX_ADV_IND announcements it reads the Broadcast ID, the public-announcement features, the broadcast name and program/language
  metadata. From the AUX_SYNC_IND periodic train it reads the BASE (codec, sampling rate, frame duration, octets, BIS, presentation delay,
  program, language) and the BIGInfo (33 octets, or 57 when encrypted). Each broadcast's audio status says why there is no sound. Tables:
  `auracast_broadcasts` and `auracast_stats`.

Change to the shared BLE demodulator compared with the C++: an access-address match with 2 to 8 bit errors is sliced again against the
current running mean. The C++ slices each bit when it arrives, so the early bits of a packet that follows silence used a mean that still
held the noise. This lost about 25 % of the packets at 40 dB with a 150 kHz offset. With the change, all of them are found
(`auracast::tests::access_address_after_noise`).

## Tests

`cargo test --release -p onair-mode-wifi`: 38 tests, about 6 s. Clippy is clean with `-D warnings`. SNR is C/N in the stated bandwidth
of the generator: the channel for Wi-Fi and ESP-NOW, 1 MHz for BLE, BTC and Auracast.

* Wi-Fi:
  * DSSS 1 Mbit/s at 30 dB (clean).
  * DSSS at 12 dB with ±50 kHz (offset estimate within 15 kHz).
  * DSSS at 20 dB with 25 ppm and +20 kHz.
  * DSSS 2 Mbit/s, long and short preamble, at 18 dB with +30 kHz and -20 ppm.
  * OFDM scenes at 28 dB on 5 GHz channels 36, 100 and 149, and on 6 GHz channels 2, 37 and 229.
  * OFDM on 5G-44 and 6G-21:
    * +100 kHz at 25 dB, -120 kHz at 22 dB, and 14 dB.
    * 40 ppm with +20 kHz at 25 dB.
    * A start in the middle of a frame, at 25 dB with +60 kHz and -30 ppm.
  * Block sizes 1, 37 and 4096 give equal decodes. Noise, NaN and empty input give no decodes.
* ESP-NOW:
  * Scene at 25 dB: 5 devices, each rate seen at least 5 times, the encrypted device shown as encrypted.
  * Every payload size from 0 to 1470, each decoded at least once and at no less than 90 % of the clean count:
    * 1 Mbit/s at 8 dB, ±100 kHz, ±25 ppm.
    * 2 Mbit/s long and short preamble at 15 dB, +40/+30 kHz, ±20 ppm.
    * OFDM 6 Mbit/s at 20 dB, +50 kHz, +10 ppm.
    * OFDM 12 Mbit/s at 22 dB, -50 kHz, -10 ppm.
  * Block sizes and bad input.
* Bluetooth LE:
  * Full schedule at 15 dB.
  * 12 dB with ±50 kHz and ±40 ppm: at least 70 % of the packets sent.
  * Block sizes at 20 dB. Noise, NaN and empty input give no decodes.
* Tracker detector:
  * All trackers found once, at 24 dB and at 23 dB with +40 kHz.
  * The follow alert.
  * Block sizes and bad input.
* Bluetooth Classic:
  * Clean scene at 30 dB: 5 LAPs and 2 FHS, including at radio offsets of ±50 kHz and +100 kHz.
  * 16 dB: all LAPs. 10 dB: at least one LAP, none wrong.
  * Wi-Fi bursts at 12 dB are counted and skipped.
  * Packets cut to 40 % give nothing wrong. A neighbour 30 dB louder is still heard.
  * Block sizes. Noise and zeros give no decodes.
* Auracast:
  * Two broadcasters at 30 dB, one of them encrypted (57-octet BIGInfo): every announcement and periodic packet, and the BASE round trip.
  * Decode rate (of 20 announcements and 20 periodic packets):
    * 100 % at 30 dB with +150 kHz/+30 ppm and -150 kHz/-50 ppm.
    * At least 85 % at 12 dB.
    * At least 80 % at 12 dB with +100 kHz/20 ppm (centre 2436 MHz) and -150 kHz/-50 ppm (centre 2444 MHz).
    * At least 85 % at 8 Msps, 14 dB, +50 kHz.
  * Block sizes. Noise, NaN, huge, zero and empty input give no decodes, and decoding works again after retuning.

## Not ported

* Wi-Fi:
  * Splitting a wide capture into several channels, scan hopping, and the regulatory-domain channel lists.
  * CCK (5.5 and 11 Mbit/s DSSS), and OFDM above 12 Mbit/s (16/64-QAM), HT, VHT and HE data. Beacons are sent at the basic rates, so
    the access-point table does not depend on them.
  * Saving and loading results, the wire capture, and wall-clock times (signal time is shown).
* ESP-NOW:
  * CCMP decryption with a user key. The generator's protected frame carries stand-in bytes, not real CCMP.
  * Re-centring off-channel.
* Bluetooth LE: LE 2M and LE Coded PHYs, and following connections (as in the C++, which receives advertising only).
* Bluetooth Classic: fixed at 20 Msps. The C++ also ran at 4, 8 and 10 Msps.
* Auracast:
  * Following the BIG (BIS timing, CSA#2 channel selection, BIS access addresses), ISOAL reassembly and LC3 audio (needs liblc3).
  * Broadcast Code entry and decryption of encrypted BIGs.
  * The LE 2M path and the BIG Control PDUs.
  * The receiver accepts only rates that are a multiple of 4 MHz, 8 MHz or more. The C++ resampled from any rate of 8 MHz or more.

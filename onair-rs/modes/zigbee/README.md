# onair-mode-zigbee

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

## Tests (`cargo test --release -p onair-mode-zigbee`)

* Zigbee O-QPSK: all 12 frames at 30 dB; all but at most one at 4 dB SNR (in 2 MHz) with a +60 kHz offset and a +40 ppm clock
  error; a 5 Msps input with -40 kHz offset.
* BPSK 868 / 915: 4 frames at 10 dB (in the chip rate) with a 2 / -4 kHz offset.
* Thread: all 6 frames at 8 dB, +25 kHz, network name, MLE port, encrypted flag, networks table.
* Blocks of 1, 37 and 4096 samples give the same decodes; empty, NaN, huge and random input and 20 000 random PSDUs do not panic.

## Not ported

* Zigbee / Thread: the key store and decryption of the C++ (link keys, ZigBeeAlliance09, install codes), the PCAP writer, the wire
  tap, the topology map, the results file, the channel scan (the engine tunes one channel at a time).

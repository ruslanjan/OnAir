# TETRA receiver sensitivity

How much of a weak TETRA downlink the receiver (`modes/dmr/src/tetra`) decodes, and what was done to make
it decode more. The numbers are from the example `tetra_sens`:

```text
cargo run --profile ci -p rusty-air-sdr-mode-dmr --example tetra_sens -- --secs 60 --from -2 --to 14 \
    --channels awgn,offset,tu50,ht200,tu5
```

**Measured on the generated test signal, not off the air.** The test cell (`tetra/signal.rs`) goes through
a channel model and white noise into the receiver. The SNR is the signal power over the noise power in
25 kHz, as in [PERFORMANCE.md](PERFORMANCE.md); with fading it is the mean.

Every signalling block counts (CRC good, as a share of the blocks of the same signal without noise).
[PERFORMANCE.md](PERFORMANCE.md) counts the different messages of the test signal instead; a cell repeats
its broadcast messages every second, so that number stays good while most blocks are already lost.

## The SNR where half of the signalling blocks decode

| Channel | Before, dB | Now, dB | Gain, dB |
|---|---:|---:|---:|
| White noise only (`awgn`) | 5.1 | 2.2 | 2.9 |
| Carrier 1.5 kHz off, sample clock 30 ppm off (`offset`) | 5.2 | 2.4 | 2.8 |
| Rayleigh fading, one path, 18.5 Hz Doppler: 50 km/h at 400 MHz (`tu50`) | 7.2 | 4.2 | 3.0 |
| Rayleigh fading, two paths 14 us apart, 74 Hz Doppler: 200 km/h (`ht200`) | 8.5 | 5.7 | 2.8 |
| Rayleigh fading, one path, 2 Hz Doppler: walking (`tu5`) | 7.1 | 4.1 | 3.0 |

"Before" is the receiver at commit ba9d1664 (differential detection, one Viterbi pass), 60 s of signal per
point, the same signal and noise for both.

The sweep of [PERFORMANCE.md](PERFORMANCE.md) (`perf_curves --modes tetra --cpu-budget 30 --mode-secs 900`,
240 s of signal, half of the 5 different messages): 2.5 dB before, 0.3 dB now.

## Blocks decoded and access assignments read, %

| SNR, dB | Blocks before | Blocks now | Access assignment before | Access assignment now |
|---:|---:|---:|---:|---:|
| White noise | | | | |
| 1 | 0 | 2 | 0 | 38 |
| 2 | 0 | 39 | 34 | 70 |
| 3 | 1 | 93 | 50 | 89 |
| 4 | 11 | 100 | 72 | 98 |
| 5 | 48 | 100 | 86 | 100 |
| 6 | 84 | 100 | 94 | 100 |
| 7 | 98 | 100 | 98 | 100 |
| Fading, 50 km/h | | | | |
| 0 | 2 | 13 | 25 | 27 |
| 4 | 23 | 48 | 52 | 60 |
| 8 | 56 | 75 | 75 | 80 |
| 12 | 80 | 91 | 88 | 90 |
| Fading, two paths, 200 km/h | | | | |
| 0 | 0 | 3 | 22 | 25 |
| 4 | 10 | 32 | 49 | 55 |
| 8 | 45 | 73 | 73 | 80 |
| 12 | 81 | 93 | 89 | 91 |

The access assignment column is the share of the traffic timeslot's slots whose access assignment was read
as traffic. Slots of the other timeslots read as traffic by mistake: 44 in 60 s at 2 dB with the algebraic
decoder on the same soft bits, 19 with the soft decoder.

## What the receiver does now

1. **Coherent detection** (`coherent.rs`). The phase of the carrier is measured over a sliding window (from
   the fourth power of the symbols, then from the symbols with their decided phases taken off) and the
   soft bits come from a forward and backward pass over the trellis of the differential code. The
   one-symbol differential detector is kept as a second try: it needs no reference and holds where the
   phase turns too fast for one.
2. **Iterative decoding** (`turbo.rs`). A block that both plain tries lose goes round between the symbol
   detector and a soft-output decoder of the convolutional code, up to 8 times. The differential
   modulation acts as an inner code, so each round tells the other decoder more. This is the largest
   single gain: with a perfect phase reference one pass decodes half of the full-slot blocks at 3.8 dB,
   8 rounds at 1.9 dB.
3. **Fine frequency estimate** (`demod.rs`). The first estimate (fourth power of the differential) is tens
   of Hz off near the decoding limit, which no phase reference window survives. With the slot timing
   known, the rest is measured from the symbols themselves to about 1 Hz.
4. **Slot timing from the neighbours** (`demod.rs`). The timing of a slot is taken from the training
   sequence scores of the 13 slots around it instead of its own alone.
5. **Burst type from all known symbols** (`demod.rs`, `Coherent::evidence`): the likelihood of the slot
   under each burst type, with the frequency correction field of the synchronisation burst counted.
6. **Soft decoding of the access assignment** (`aach.rs`): all 16384 code words are compared, and the best
   is taken when its probability is at least 0.98.
7. The SNR that the receiver shows is now the symbol power over the noise against the phase reference,
   from every slot, not only from the slots with a strong training sequence.

## Limits

- The first synchronisation needs one synchronisation burst (BSCH) with a good CRC. Its block is short,
  the iteration wins less on it, and half of them decode at about 1.6 dB. Below that the receiver may
  wait many seconds for the first one; after it the cell is known and the other blocks decode.
- Processor time on this machine (one core, 72 kHz input): 5 % of real time before, 7 % now on a good
  signal, about 16 % on a signal at the decoding limit, where most blocks go through the iteration.
- No off-air recording was used: none is in the repository. A recording of a real cell would show
  what adjacent carriers, the radio's filters and real multipath add.
- Speech frames (traffic channel) use the coherent soft bits but not the iteration.

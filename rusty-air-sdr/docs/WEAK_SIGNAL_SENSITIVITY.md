# Sensitivity of the JT65, JT9, WSPR, Q65 and FST4 decoders

Measured with the example `wsjt_sens` of `rusty-air-sdr-mode-wsjt`: one generated transmission per
slot at a random frequency and start offset, white Gaussian noise, SNR in 2500 Hz as WSJT-X states it.
**Generated signals, not off the air**: no fading, no drift, no other stations. The 50 % points are
read between whole-dB steps of 40 to 60 slots each, so they are good to about half a dB.

```text
cd rusty-air-sdr
cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes jt65,jt9,wspr,q65,fst4 --snr -32:-22:1 --trials 40
cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes fst4 --noise-only 1 --trials 300
cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes jt9 --wav 130418_1742.wav
```

| Mode | 50 % of transmissions decoded, dB | WSJT-X user guide, dB | False decodes in noise alone |
|---|---:|---:|---|
| JT65A | -24.3 | -25 | 0 in 100 slots |
| JT9 | -26.1 | -27 | 0 in 100 slots |
| WSPR | -29.8 | "as low as -31" | 0 in 60 slots |
| Q65-60A | -27.4 | | 0 in 100 slots |
| FST4-60 | -26.4 (was about -25.7) | | 0 in 300 slots |
| FST4-15 | -19.2 | | |
| FST4W-120 | -29.9 | | |

All five decode every transmission from 0 to +60 dB. Before this work JT65 decoded 1 in 8 at +40 dB
and none at +60 dB, with false decodes: with almost no noise the sync search scored the keying
sidebands and the data tones of a strong signal above its sync tone (see `sync_scan` in
`modes/wsjt/src/dsp/mod.rs`).

## The performance report gave nothing for these modes

`docs/PERFORMANCE.md` listed WSPR, JT9, Q65 and FST4 as "no decodes" and JT65 as "unstable". That was
the measurement: the test signal of a slot mode starts where the computer's clock is in the slot,
and the sweep tool told the receivers to count their slots from sample 0. A receiver now takes the
time of its first sample (`set_param("stream_utc", seconds)`), and the tool gives it.

## Recordings

The sample files of WSJT-X (<https://sourceforge.net/projects/wsjt/files/samples/>), decoded with
`--wav`:

| File | Mode | Decodes |
|---|---|---:|
| JT9/130418_1742.wav | JT9 | 5 |
| WSPR/150426_0918.wav | WSPR | 7 |
| Q65/60A_EME_6m/210106_1621.wav | Q65-60A | 4 |
| FST4+FST4W/210115_0058.wav | FST4-60 | 2 |
| FST4+FST4W/201230_0300.wav | FST4W-1800 | 1 ("DL0HOT JO60 30", as WSJT-X; it reports -44 dB) |
| FST4+FST4W/210203_0600.wav | holds WSPR, no FST4 | 0 as FST4/FST4W |
| JT65/JT65B/000000_0001.wav to 0003 | JT65B | 0 |

The JT65B files hold one EME signal near 1300 Hz at about -25 dB; the sync is found and the
Reed-Solomon decoder fails. WSJT-X uses these files to show message averaging over several periods,
which this decoder does not have.

## FST4: the decoder that has no CRC left to check it

FST4 and FST4W try three decoders on each candidate: belief propagation and ordered statistics on the
LDPC code, each followed by the CRC-24, and last `LdpcTab::osd_crc`, ordered statistics on the code
and the CRC together. Every codeword of the last one has a good CRC by construction, so nothing
independent checks it. What stands in for the CRC, and what was measured (FST4-60):

- **Fit.** The codeword is taken alone when it is nearer than the second nearest by a margin over
  0.055 (of the summed reliability of the bits) and its own distance is under 0.115. On noise, with
  the sync and SNR limits of the candidates switched off, 38 400 tries gave a largest margin of 0.044;
  the tail falls tenfold every 0.009, so the rule passes noise about once in a million tries. The
  CRC-24 of the other two decoders passes noise 1.5 times in a million tries (25 codewords each).
  The first version of the rule (margin 0.04) passed once in those 38 400 tries.
- **Agreement.** With a margin over 0.02 it is taken when another bit metric of the same candidate
  (1, 2, 4 or 8 symbols combined) led to the same codeword. In 9600 noise candidates no two metrics
  ever agreed on a codeword.
- **Balance.** A codeword must have between 80 and 160 ones of 240 (all three decoders), and the last
  decoder is not tried on soft bits more lopsided than that. The steady tones of other 4-FSK modes
  give soft bits of one sign, and the all-zero word is a codeword with a good CRC: with the candidate
  limits off, the WSPR and JT4 recordings below each had it accepted, and only the message unpacking
  stopped it.
- **Candidate limits.** At least 14 of 40 sync symbols right and a measured Es/N0 of -0.5 dB.

The stricter rules cost nothing measurable: 53, 35, 21 and 4 of 60 decoded at -25 to -28 dB before
and after. Wrong decodes after the change:

| Input | Slots | Wrong decodes |
|---|---:|---:|
| Noise alone | 300 | 0 |
| Generated FST4 at -28 to 0 dB | 420 | 0 |
| WSJT-X recordings of JT9, WSPR, Q65, JT65B, FT8 and JT4, read as FST4-15/30/60/120 and FST4W-120 | 40 | 0 |
| The FST4 recording `210115_0058.wav` with white noise added, 24 levels | 288 | 0 |

In the last row the two stations of the recording fade out as they should: N5TM (-9 dB in the
recording) decodes in 12 of 12 slots with noise at the recording's own level, 6 of 12 at 4 dB more
and none at 8 dB more; K9KFR decodes down to 28 dB more (10 of 12). The recording
`210115_0058.wav` holds two strong signals.

### A weak FST4W signal off the air

`201230_0300.wav` is 30 minutes of the 2200 m band with one FST4W-1800 signal that WSJT-X reports at
-44 dB. It showed two faults that no generated signal could, because the generator shared them:

- FST4W carried the 50-bit message of WSPR. The real mode sends the first 50 bits of the "WSPR type" of the
  77-bit message family, another packing. The signal was found (38 of 40 sync symbols) and its codeword passed
  the CRC, and then the text came out as nothing. `msg77::wspr50` now packs and reads all three types.
- The noise of that band is static crashes: 94 % of the power sits in the 10 % of samples above 3 standard
  deviations of the quiet part. Without limiting them the signal is not found at all. `dsp::limit_impulses` holds
  such samples at 3 standard deviations before FST4 and FST4W decode, and leaves steady noise alone (it acts
  when over 10 % of the power is out there; steady noise has 3 %).

With both, the file decodes as WSJT-X shows it. The decode rates and the false-decode counts above are the
same after the change. The SNR shown is -35 dB, not -44: it is measured after the limiter, which removes most
of the noise power.

## Not done

- FST4 is still 1.5 to 3 dB from what its authors state. The sync is found at -27 dB; the loss is in
  the bit metrics and the LDPC stage.
- Averaging over periods (JT65, Q65, JT4) and a-priori decoding.
- JT4 and FT2 were only measured: with the sweep tool fixed they have curves in `docs/PERFORMANCE.md`
  (JT4 -23.8 dB per station against the guide's -23, FT2 -12.9 dB).

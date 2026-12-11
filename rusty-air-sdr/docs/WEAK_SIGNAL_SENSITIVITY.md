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
| JT65/JT65B/000000_0001.wav to 0003 | JT65B | 0 |

The JT65B files hold one EME signal near 1300 Hz at about -25 dB; the sync is found and the
Reed-Solomon decoder fails. WSJT-X uses these files to show message averaging over several periods,
which this decoder does not have.

## Not done

- FST4 is still 1.5 to 3 dB from what its authors state. The sync is found at -27 dB; the loss is in
  the bit metrics and the LDPC stage.
- Averaging over periods (JT65, Q65, JT4) and a-priori decoding.
- JT4 and FT2 were only measured: with the sweep tool fixed they have curves in `docs/PERFORMANCE.md`
  (JT4 -23.8 dB per station against the guide's -23, FT2 -12.9 dB).

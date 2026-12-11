# APRS receiver sensitivity

How weak a 1200 baud AFSK packet (APRS, AX.25 on FM) the receiver in
`crates/rusty-air-sdr-modes/src/aprs` still decodes, before and after the
work of December 2026, and how it was measured.

## Method

`crates/rusty-air-sdr-modes/examples/aprs_sens.rs` makes frames, each a new
one (random callsign, position and comment, 32 flags of preamble), puts them
on an FM carrier with gaps without a carrier between them, adds white noise
and counts the frames that come out right. A frame that comes out and was not
sent is a false one.

```text
cargo run --profile ci -p rusty-air-sdr-modes --no-default-features --example aprs_sens -- --snr 3:8:0.5 --frames 2000
```

The ratio is the carrier power over the noise power in 12.5 kHz, as in
[PERFORMANCE.md](PERFORMANCE.md). All of it is a generated signal in white
noise: no fading, no neighbour channel, no radio. The one exception is the
last row of the table.

## Result

The ratio at which half of the frames decode, dB:

| Signal | Before | Now | Gain |
|---|---|---|---|
| 3 kHz deviation, both tones alike | 7.5 | 4.3 | 3.2 |
| 2200 Hz tone 6 dB up (pre-emphasis) | 7.8 | 4.4 | 3.4 |
| 2200 Hz tone 6 dB down | 7.8 | 4.7 | 3.1 |
| 2 kHz deviation | 7.7 | 3.7 | 4.0 |
| 4 kHz deviation | 6.9 | 4.9 | 2.0 |
| 5 kHz deviation | 6.4 | 4.9 | 1.4 |
| carrier 1 kHz off | 7.6 | 4.3 | 3.3 |
| carrier 2.5 kHz off | 9.0 | 4.3 | 4.7 |
| a real packet with noise added (below) | 11.0 | 9.0 | 2.1 |

2000 frames a point for the first row (9 in 10 frames at 5.1 dB, 99 in 100 at
5.9 dB), 600 for the others.

The real packet is one second of the WA8LMF TNC test CD (receiver audio, one
packet, its 2200 Hz tone 9 dB under the 1200 Hz one), put on an FM carrier and
received 300 times at each ratio with new noise. It is one packet, and the
recording has noise of its own, so the row shows that the gain is there on a
real transmitter's audio, not how big it is in general. A whole track of that
CD or a recording off the air has not been tried.

The same signal with the project's sweep (`perf_curves`, the five frames of
the test signal): 7.6 dB before, 4.4 dB now. The margin readout uses 4 dB
(8 before).

## What changed

Near the threshold of an FM receiver the frames are lost to clicks: the noise
turns the phase once around while the signal is momentarily weak.

- **Weighted discriminator.** Each discriminator sample is weighted with the
  power of the signal at that moment, so the moments that make clicks count
  little.
- **Narrower channel filters, three of them.** 3 kHz deviation with a 2.2 kHz
  tone does not need the 13 kHz that the receiver had. A soft filter of 6 kHz
  is the best for 2 to 3.5 kHz of deviation, and it fails at 5 kHz, so filters
  of 9 and 13 kHz run beside it.
- **Carrier offset.** A narrow filter must be centred. The offset is measured
  on each 20 ms (the spectrum of FM is symmetric about the carrier) and taken
  out of a copy that is 60 ms late, so the first frame of a transmission is
  already centred. Up to 3.5 kHz is followed; the status line shows it.
- **Tone correlators of 1 ms.** The tones are 1000 Hz apart: over 1 ms they do
  not leak into each other, over one bit (0.83 ms) they did.

## False frames

A damaged frame passes the 16-bit FCS of AX.25 once in 65536, in any
receiver. More slicers on one signal mean more damaged frames to try, so the
receiver is careful about which ones it believes (`accept.rs`):

- a slicer counts the decisions of a frame in which the tones were nearly
  alike; a frame with more than one in ten of them counts only when a second
  slicer gives the same frame (this keeps 98.6 to 100 % of the right frames);
- one transmission is one frame: of different frames that end within 60 ms
  the one that the most slicers give is taken.

Measured:

| Test | Before | Now |
|---|---|---|
| white noise only, 2 hours | 0 frames | 0 frames |
| frames near the threshold (8 to 93 % decode) | 1 false in 100,000 | 3 false in 120,000 |
| the same, counted per frame that was lost | 1 in 46,000 | 1 in 21,000 |
| stronger frames (99 % and more decode) | 0 false in 24,000 | 0 false in 36,000 |
| badly damaged frames with a bad FCS that are let through to the FCS, per 3000 frames at the threshold | 5068 | 4836 |

Each receiver was tried around its own threshold (7 to 8.5 dB before, 3.5 to
5 dB now), in runs of 6000 frames a point with different seeds. All four
false frames were a real station's frame with a few wrong characters.

The last row says that both receivers should give a false frame about once
in 40,000 frames that arrive at their threshold, and the count for the new
one (3 in 120,000) is that. With one and three events the two receivers
cannot be told apart, but the new one is not shown to be as good either: per
lost frame it may be up to about twice as likely to give a false frame. In
use the frames that the old receiver lost between 4.3 and 7.5 dB are now
mostly decoded, and a decoded frame leaves nothing to get wrong.

## Processor time

`aprs_sens --bench 1800 --snr 6` receives half an hour of frames in noise and
gives the time it took. On one core of a 2.3 GHz Xeon (cloud machine, three
runs each):

| | Before | Now |
|---|---|---|
| share of one core at 48 kHz | 1.2 % | 3.7 % |
| times faster than real time | 84 | 27 |

Three times the work: four channel filters instead of one and five tone
correlators instead of two. The cost does not depend on the signal (the same
at 6 and at 20 dB). A core five to ten times slower (a small single-board
computer) would spend 20 to 40 % of itself on it; that has not been measured
on such a machine. If it matters there, the tone correlators (most of the
cost) can be made running sums.

## Not done

- A whole track of the TNC test CD, or a recording off the air (144.800 MHz
  in Europe, 144.390 MHz in North America).
- Repairing a frame by flipping its least certain bits. It would gain under
  1 dB and every flip tried is one more chance of a false frame.
- 9600 baud packet has its own receiver and is as it was.

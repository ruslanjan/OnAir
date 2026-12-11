# PSK31 receiver: how weak a signal it prints

Measured with the generator of the mode and white noise, not off the air:

    cargo run --profile ci -p rusty-air-sdr-mode-cw --example psk_sens -- --mode QPSK31 --snr 3:17:1 --trials 3

One signal sends random five-character words. A word counts when it is printed whole. The SNR is the power of the
unmodulated carrier over the noise in the baud rate (31.25 Hz for PSK31); in 2500 Hz the number is 19 dB lower for
PSK31, 16 dB for PSK63, 13 dB for PSK125 and 10 dB for PSK250.

| Modulation | 50 % of the words, before | after | 90 % of the words, before | after |
|---|---|---|---|---|
| BPSK31  |  6.7 dB | 5.8 dB |  8.4 dB | 7.9 dB |
| BPSK63  |  7.0 dB | 6.1 dB |  8.7 dB | 8.3 dB |
| BPSK125 |  6.8 dB | 5.8 dB |  8.6 dB | 7.7 dB |
| BPSK250 |  7.2 dB | 6.3 dB |  9.2 dB | 8.7 dB |
| QPSK31  | 12.0 dB | 6.4 dB | 13.6 dB | 7.5 dB |
| QPSK63  | 11.9 dB | 6.4 dB | 13.7 dB | 7.8 dB |
| QPSK125 | 12.2 dB | 6.5 dB | 13.9 dB | 7.8 dB |

"Before" is the receiver of December 2026 before this work, with the same signals and noise.

## What limited it

The detector was not the limit. With the carrier detect (DCD) held open by hand, BPSK31 printed half of the words at
5.7 dB and QPSK31 at 6.3 dB: for BPSK, which has no error correction, that is where one bit in a hundred is wrong and
close to what a differential detector can do. The DCD was the limit. It opened when a ten-symbol average of the phase
error was small. For QPSK that average is only small above about 11 dB, 5 dB over what the Viterbi decoder needs.

Now the DCD has a second, slow way to open (an average over about 64 symbols):

* BPSK: the doubled phase step, which adds up for a signal and averages out in noise.
* QPSK: how well the best path of the Viterbi decoder fits the symbols, against how well it fits noise.

A signal that opened the DCD the quick way and that the slow detector has not seen closes as before, so strong signals
and noise behave as they did. The Viterbi decoder also gets a value for each of the four phase steps in place of one
value per bit (the mapping of QPSK31 is not a Gray code, so the two bits cannot be weighed apart), weighted with the
strength of the symbols, and the frequency loop keeps working while the DCD is open.

## Wrong characters

| | before | after |
|---|---|---|
| A decoder put on noise alone, BPSK31, characters a minute | 1.0 | 1.0 |
| the same, QPSK31 | 1.0 | 1.1 |
| Strong signal (12 dB and more), wrong characters a minute, BPSK31 | 0.3 | 0.3 |
| BPSK31 at 7 dB: words right / wrong characters a minute | 60 % / 36 | 79 % / 24 |
| BPSK31 at 5 dB | 6 % / 53 | 24 % / 73 |

BPSK has no error correction, so a signal near the limit prints some wrong letters among the right ones; below about
6 dB the receiver now prints more of both. Without a signal nothing changed: the receiver starts no decoder on white
noise, and a decoder that the user puts on an empty frequency prints about one character a minute.

## With a drifting carrier and a wrong clock

20 Hz a minute of drift and 300 ppm of clock error: BPSK31 half of the words at 6.3 dB (7.1 before), QPSK31 at 7.0 dB
(12.2 before).

## The curve in PERFORMANCE.md

The test signal of the mode (`psk31` in [PERFORMANCE.md](PERFORMANCE.md)) is four stations of 14 to 20 dB with noise of
their own, and a decode there is a whole line. That is why its curve falls slowly: the stations drop out one after
the other. The receiver itself goes from nothing to everything within about 3 dB.

## On recordings

The samples of the [Signal Identification Wiki](https://www.sigidwiki.com/wiki/PSK31) (MP3; not in the repository),
with `modes/cw/examples/psk_file.rs`:

    ffmpeg -i QPSK31.mp3 -ac 1 -ar 12000 -f f32le QPSK31.f32
    cargo run --profile ci -p rusty-air-sdr-mode-cw --example psk_file -- QPSK31.f32 --mode QPSK31 --noise 3:24:3

* **QPSK was the wrong way round.** The QPSK31, QPSK63 and QPSK125 samples printed only nonsense, and printed
  "The quick brown fox jumps over the lazy dog" once their spectrum was mirrored. A quarter turn and three quarters
  of a turn were swapped (in the C++ program this is a port of, too); the test signal had the same swap, so every
  test passed. Now the three samples print as they are. A QPSK signal on the lower sideband still needs the other
  sense, which the receiver does not try.
* BPSK31, BPSK63, BPSK125 and BPSK250 samples print whole, before and after.
* "Multiple BPSK-31", about twenty stations off the air in 50 s: the same text before and after on the strong
  stations, a few more words on the weak ones.

With white noise added (dB against the mean power of the recording; the old receiver got the QPSK sample mirrored so
that it could decode it at all):

| Recording | Added noise | Words before | after |
|---|---|---|---|
| QPSK31 sample | 9 dB | 67 % | 100 % |
| | 12 dB | 4 % | 100 % |
| | 15 dB | 0 % | 98 % |
| | 18 dB | 0 % | 46 % |
| BPSK31 sample | 15 dB | 91 % | 91 % |
| | 18 dB | 31 % | 56 % |
| Multiple BPSK-31 | 0 dB | 37 % | 38 % |
| | 6 dB | 20 % | 22 % |
| | 9 dB | 11 % | 13 % |

On the off-air recording the other characters printed (wrong letters, and right ones in words that are not whole)
rose by a tenth to a fifth with the noise added.

## Not done

* The off-air recording is 50 s of strong and medium stations. A long recording of weak ones, and any off-air QPSK,
  are not tested.
* Starting a decoder: the spectrum search needs a peak 5 dB over the median, which is about where BPSK31 stops
  printing anyway. A further gain would need both a better search and error correction that BPSK31 does not have.

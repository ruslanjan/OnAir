# Troubleshooting

This page is for RustyAirSDR, the Rust port in `rusty-air-sdr`. Report a problem
that is not here at <https://github.com/ruslanjan/RustyAirSDR/issues>.
"Copy diagnostics" in the Source section of the left panel copies the data
that a report needs.

## The radio is not found

- Make sure that no other program uses the radio. Only one program can open
  an RTL-SDR.
- Windows: the RTL-SDR needs the WinUSB driver (Zadig). Linux: the user needs
  access to the USB device (the udev rules of `rtl-sdr`), and the kernel DVB
  driver must not hold the dongle.
- Select the radio in Source > Radio, then push "Refresh".

## There is no sound

- Tick "Hear this channel" in the Listen section.
- Look at the Mute button and the volume in the top bar.
- A red message at the right of the status bar tells you when the audio
  device did not open. Select another device in Radio > Audio output.

## The spectrum shows a spike at the centre

Set "DC spike" in Gain > Corrections to "Remove". If the signal that you want
is at the centre, tune the radio some kilohertz beside it and click the
signal in the spectrum.

## A mirror image of each signal

Tick "IQ correction" in Gain > Corrections.

## The mode says "searching"

- Make sure that the frequency in the top bar is that of the signal. Type a
  frequency: double-click the readout, type the MHz, push Enter.
- Look at the ADC level. If it is red, decrease the gain. If it is near zero,
  increase the gain or select "Radio AGC".
- Use the Identify button above the spectrum and click the signal.

## MP3 is not in the list of audio formats

MP3 recording needs the LAME library (`libmp3lame`). Install it with the
package manager of the system, then start RustyAirSDR again.

## The computer is slow

- View > Power and system > Low power draws the screen less often.
- Use a lower sample rate (Tuner > RATE) and a smaller FFT size.
- Close the receivers that you do not use (the row at the bottom).

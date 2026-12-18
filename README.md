# AKAI EIE Pro on Linux

A Linux driver for the AKAI Professional EIE Pro USB audio and MIDI
interface (USB `09e8:0010`):

- **Audio:** 4 inputs and 4 outputs, 24 bit, at 44.1, 48, 88.2 and 96 kHz.
- **MIDI:** the MIDI IN and MIDI OUT ports.
- **Works as a normal sound card:** tested with ALSA programs and PipeWire.
- **Handles the device's quirks:** it survives sleep, unplugging and rate
  changes, and restarts its streams by itself if the device stops.

Unofficial; not affiliated with or endorsed by AKAI Professional or inMusic.
AKAI and EIE Pro are their trademarks, used here only to name the device.

## Install

Needs DKMS and the headers for the running kernel
(`sudo apt install dkms linux-headers-$(uname -r)` on Debian and Ubuntu).

```sh
sudo ./install.sh      # rebuilt automatically for new kernels
sudo ./uninstall.sh
```

The card appears as `EIEPro` when the device is connected.

## Do not

- **Do not run `lsusb -v`** on this device. The status request it sends makes
  the device stop responding until it is switched off and on. Plain `lsusb`
  is safe.
- Do not send it vendor requests other than the ones the driver uses: AKAI's
  updater rewrites the firmware with one of them.

## Tested

Firmware 1.04, one unit, Ubuntu 24.04 (kernel 6.8), with loop cables from
each output to its input and from MIDI OUT to MIDI IN: all channels at all
rates without discontinuities, MIDI returned byte for byte (also across rate
changes), periods down to 32 frames, PipeWire, system sleep, USB reset and
unplugging during playback.

## Latency

Beyond the ALSA buffer (at least 10 ms), the driver adds 21 ms of round-trip
latency by default: it keeps 4 blocks of 5 ms queued for the device. On a
system that runs audio with real-time priority you can try fewer:

```sh
echo 2 | sudo tee /sys/module/snd_akai_eie_pro/parameters/play_queue   # 11 ms
```

It applies from the next stream start. If you hear dropouts, go back to 4.
To keep a setting, add `options snd-akai-eie-pro play_queue=2` to a file in
`/etc/modprobe.d/`. `modinfo snd-akai-eie-pro` lists the other parameters.

## On the device

- MONITOR MIX sends the inputs straight to outputs 1/2; turn it fully to OUT
  to hear only the computer.
- MASTER sets outputs 1/2 only; outputs 3/4 are always at full level.

## Problems

Counters are in `/proc/asound/EIEPro/eie_stats`, and kernel messages start
with `snd-akai-eie-pro`. Please include both in a bug report.

## Origin and licence

The audio transport started from
[mmm444/eie-pro-linux](https://github.com/mmm444/eie-pro-linux) by Michal
Rydlo, by way of a copy enhanced by Jakob. The protocol details follow the
macOS driver project
[akai-eie-pro-mac](https://github.com/ewan-m/akai-eie-pro-mac).

GPL-2.0 (see `LICENSE`), no warranty.

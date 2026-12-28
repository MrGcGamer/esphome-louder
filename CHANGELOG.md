# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/2.0.0/).

## Unreleased

### Added

- ESPHome config for the Louder-ESP32 (classic ESP32, TAS5805M in PBTL true mono), built on Sonocotta's
  Sendspin packages, so it plays from Music Assistant.
- Bluetooth A2DP playback through PxPert/a2dp_sink.
- `led_visualizer` speaker component: taps the audio on its way to the DAC and drives VU meter and spectrum
  effects on the LED strip for every source.
- LED Count setting: sets the strip length without a rebuild (the device restarts to apply it).
- Beat Color effect: the whole strip changes colour on each beat, detected from sharp rises across the whole
  spectrum of the playing audio, so kicks, snares and hi-hats all count, and techno whose bassline fills the
  gaps between kicks still registers. A Beat Threshold setting sets how big a jump counts, and Beat Max Rate
  how many colour changes a minute it may make at most.
- VU Meter Range and VU Meter Release settings: how many dB the bar spans, and how long a full bar takes to
  empty.
- VU Meter colours: the light's colour sets the centre of the bar (orange while it is white), and a VU Meter Color
  Range setting how far round the colour wheel the bar runs from there.
- VU Meter Cover Colors switch: colours the bar from the cover art of what Music Assistant plays, its main colour at
  the centre and its accent colour at the ends. Without a cover, or with a colourless one, the bar keeps the colours set
  by hand.
- VU Meter Offset setting: moves the meter's centre round a strip laid in a loop, in half-LED steps so the
  centre can sit between two LEDs.
- Last Audio Warning, CPU Load Core 0, CPU Load Core 1 and Busiest Tasks sensors, to find out from Home Assistant's
  history what happened when the sound stuttered.
- Bluetooth turns itself off once Music Assistant has been connected for 30 s, unless it is playing, which frees its
  memory. After two minutes without Music Assistant or Wi-Fi, the speaker restarts with Bluetooth on. A Keep Bluetooth On
  switch turns this off, and a Bluetooth sensor shows whether it is on.
- Bluetooth pairing needs a PIN, and only works in the first two minutes after the power comes on; after that the speaker
  is hidden. Each speaker's own config has to set its PIN, as the substitution `bluetooth_pin`. Paired phones still connect at any time, also those paired before there was
  a PIN: a Forget Bluetooth Devices button removes them all.

### Changed

- No OTA password by default. The OTA block has the id `ota_esphome`, so your own config can extend it with a
  password or with encryption.
- Sonocotta's packages follow their `main` branch instead of a pinned commit, so their fixes arrive with every
  build.
- The config fetches `led_visualizer` from this repo on GitHub, so it can be stored on an ESPHome server as a single
  file.
- VU Meter runs from orange at the centre through purple to blue, instead of green to red.
- The light effects take less CPU time: the VU meter works from a short loudness history in internal memory, and the audio
  is only copied to external memory, which is slow, while Spectrum or Beat Color runs. Those two use an FFT of half the
  size.
- Flash and external memory run at 80 MHz instead of 40. If the speaker says "PSRAM chip not found", its module can't
  keep up: remove `flash_frequency`.

### Removed

- Infrared receiver, which nothing used, to free internal memory.
- Bluetooth switch: Bluetooth now looks after itself.

### Fixed

- Over Bluetooth, the phone alone sets the volume: the player's volume in Home Assistant no longer caps it.
- The amplifier's equalizer and mono mix are set at startup again: it ignores them until it has been sent sound, and the
  silent one meant for that was never played.
- The device no longer reboots every 15 minutes without Wi-Fi, which cut off Bluetooth.
- Music from Music Assistant breaking up, for up to 20 s: decoding FLAC took nearly all the internal memory. Its buffers
  are now in external memory.
- VU Meter flickered: it snapped to every peak and then collapsed, losing most of its length in a fifth of a
  second, the LED at its tip blinked, and it fell faster or slower as frames were skipped. It now falls at a
  steady rate in time, and the tip LED dims instead of blinking.
- Stray LEDs flashing for a moment on every effect: the strip now runs from an SPI port (new
  `spi_clockless_led_strip` light), which sends each frame in one go. The old driver had to refill a small buffer
  during each frame, and sent old data again when Wi-Fi or Bluetooth made it late.
- VU Meter and Spectrum froze lit when playback paused or a source went idle; they now fall to zero.
- The effects ran on for up to 2 s after the sound stopped, following audio still in the buffers after the DAC was
  switched off.
- The device no longer reboots every 15 minutes when no Home Assistant is connected.
- LED colours had red and green swapped: the strip takes its colours in RGB order, not GRB.
- Audio played at a third of its speed: the visualizer now hands the stream format on to the I2S speaker.
- Choppy Bluetooth: the audio chain runs at 44.1 kHz, so phone audio is no longer resampled.
- Short Bluetooth stalls: the media input buffer holds 1 s instead of 100 ms, so bursts aren't dropped.
- Sendspin playback stalling: the I2S buffer holds 500 ms instead of 100 ms, so the DAC no longer runs dry.

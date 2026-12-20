# GRAIN

A granular synth and Repeater for the CrossPad: one sample -- a WAV off the
card, a take from the inputs, or the built-in demo -- sliced across the pads
and played as clouds of up to 32 grains or as rhythmic repeats with curves,
through filter, crush, delay and reverb. The one app of the `grain` firmware
kit.

- **SAMPLE:** trim handles S / E, slices EQ16 / EQ8 / AUTO (onsets) between
  them; tap a slice or turn to pick it, hold + turn moves its edge. LOAD opens
  the card's file browser (the highlighted WAV plays while you browse), REC IN
  records 4 s from the inputs, KEYS plays the selected slice chromatically.
- **GRAIN:** position, size, density, spray, scan, pitch, reverse, spread;
  fine, pitch random, attack, release and the window (HANN, TRI, SOFT, PERC).
- **REPEAT:** rate 1/4..1/64, ramp, repeats (up to infinite), order, step
  (x1..x16, then a key every 2 / 3 / 4 / 8 bars), gate, probability, scan per
  repeat; SIZE, PITCH, FX SEND and VOLUME curves (LIN / EXP / STEP,
  scale-quantised pitch) and eight presets.
- **FX:** filter (LP / BP / HP), bit crush, tempo-synced ping-pong delay,
  reverb; FX CURVE picks what the Repeater's FX curve drives.
- **LATCH** (its button or an encoder click) cycles OFF, LATCH (pads toggle),
  FOLLOW (one pad at a time, the Repeater goes on in its rhythm) and FREE (each
  hit cuts the one before and starts over; the last one keeps sounding).
  A double click is FREEZE. Hold + turn the encoder for the BPM.
- **REC** writes the output to `/sdcard/REC/GRAIN_nnn.wav`. The patch and the
  sample's path are kept in `/sdcard/crosspad/grain/state.bin`. The power
  button goes back to the main firmware.

The engine (`GrainModel`, `GrainSample`, `GrainEngine`) has no platform code.
Host test, from `tests/`:

```
c++ -std=c++17 -O2 -I../src -I<crosspad-core>/include ../src/GrainModel.cpp \
    ../src/GrainSample.cpp ../src/GrainEngine.cpp <crosspad-core>/src/audio/WavLayout.cpp \
    test_engine.cpp -o test_engine && ./test_engine [out.wav]
```

## Changelog

- **0.2.0**: LATCH has three modes
- **0.1.1**: LOAD auditions samples while browsing
- **0.1.0**: first version: granular synth and Repeater

# resync_pps

Measures a rolling-shutter camera's clock against GPS time from video of the
PPS-locked strobe. Each sensor row is read at a slightly different instant, so
the 1 kHz strobe shows up as horizontal bands; their position gives the phase
of every frame to well under a microsecond, and the dim 10 % duty band marks
the start of each GPS second.

Developed on an Insta360 X6 (3840 × 3840 per lens, 50 fps): line time
3.9956 µs, readout 15.343 ms, timing residual ~0.5 µs RMS.

## Input

Frames extracted from a recording, one JPEG per frame, named by the camera
timestamp in nanoseconds:

```
<recording>/cam_front/front_<timestamp_ns>.jpg
<recording>/cam_back/back_<timestamp_ns>.jpg
```

## What it computes

1. Row brightness profile per frame (column average, divided by a moving average).
2. Stripe period in rows → line time and readout time.
3. Lock-in phase per frame → GPS time of row 0 modulo the strobe period.
4. Phase unwrapped across frames and fitted against camera time → clock drift (ppm).
5. PPS marker band → which millisecond of the GPS second each frame belongs to.
6. New timestamps (GPS time, modulo 1 s) for any row, e.g. the centre row.

## Build

Needs CMake ≥ 3.20 and a C++17 compiler. raylib, Dear ImGui and rlImGui are
fetched by CMake.

```sh
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## Use

```sh
# GUI: drop a recording folder onto the window, or pass it as an argument
build/resync_pps <recording_dir>

# command line: summary, per-frame CSV, optionally write retimed frames
build/resync_pps_cli <recording_dir>/cam_front analysis_front.csv [--write]
```

`--write` copies the frames to `<cam_dir>_resync/` named by the corrected
(centre-row) timestamps.

## Known limitations

- The clock model is one straight line per recording. Camera clocks drift
  several ppm while warming up, so recordings longer than a few minutes need a
  piecewise model; the phase re-unwrap against the global line can then insert
  a false 1 ms step.
- Frames whose PPS band is not detected still bias the phase by a few µs;
  excluding that whole frame class (same frame number modulo the frame rate)
  avoids it.

#pragma once
// Strobe / rolling-shutter analysis.
//
// The strobe is locked to GPS PPS: pulses start at every full millisecond (for 1 kHz),
// the regular pulse has duty `duty`, the pulse starting at the PPS edge has duty `ppsDuty`
// (dim stripe = seconds marker). With a rolling shutter each image row is exposed at a
// different time, so the strobe shows up as horizontal stripes. From the stripes:
//   - stripe period T [rows per strobe period]  -> line time L = P / T
//   - stripe phase in each frame                 -> GPS time of row 0 modulo P
//   - dim stripe                                 -> which period starts the GPS second
//
// Timing model (fitted against frame index, not the camera timestamp - the camera
// re-adjusts its timestamps once per second by up to tens of microseconds):
//   GPS(frame i, row r) = G0 + i * Pf + r * L     (mid-exposure, modulo 1 s)
#include "frame_set.hpp"

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

struct AnalysisParams {
    double strobeHz   = 1000.0;  // strobe frequency, locked to PPS
    double duty       = 0.50;    // duty cycle of regular pulses
    double ppsDuty    = 0.10;    // duty cycle of the pulse starting at the PPS edge
    int    col0 = 600,  col1 = 3240;  // columns averaged into the row profile
    int    row0 = 300,  row1 = 3540;  // rows used for period / phase estimation
    int    highpassRows = 501;   // moving-average window used to flatten scene brightness
    double periodMinRows = 80.0, periodMaxRows = 450.0;  // stripe period search range
    double markerDimRatio      = 0.4;  // stripe contrast below this (vs median contrast) -> PPS marker
    double markerNeighborRatio = 0.7;  // ...while both neighbours are brighter than this
    int    markerEdgeRows      = 80;   // ignore stripes this close to the top/bottom edge
};

struct FrameResult {
    int64_t timestampNs = 0;
    double  amplitude   = 0;      // stripe modulation depth (lock-in amplitude)
    double  peakRow     = 0;      // row of a stripe centre, in [0, T)
    bool    marker      = false;  // frame contains the PPS stripe
    double  markerRow   = 0;      // row of the PPS stripe centre
    double  row0ModP    = 0;      // GPS time of row 0 modulo strobe period [s], unwrapped
    double  residual    = 0;      // row0ModP minus linear model [s]
    double  gpsRow0Frac = 0;      // GPS time-of-second of row 0 (mid-exposure) [s]
    double  timestampError = 0;   // camera timestamp minus model (mean removed) [s]
};

struct AnalysisResult {
    bool        ok = false;
    std::string message;
    int         width = 0, height = 0;

    double periodRows   = 0;   // stripe period T
    double lineTime     = 0;   // [s]
    double readoutTime  = 0;   // height * lineTime [s]
    double framePeriodGps = 0; // Pf [s]
    double framePeriodNominal = 0; // median camera timestamp step [s]
    double driftPpm     = 0;   // camera oscillator vs GPS
    double gps0Frac     = 0;   // G0: GPS time-of-second of row 0 in frame 0 [s]
    double residualRms  = 0, residualMax = 0;   // [s]
    int    markersAgree = 0;   // marker frames that point at the same millisecond as G0
    double timestampErrorRms = 0, timestampErrorMax = 0; // [s]
    std::vector<int> markerFrames;
    std::vector<FrameResult> frames;
};

struct AnalysisProgress {
    std::atomic<int>  done{0};
    std::atomic<int>  total{0};
    std::atomic<bool> cancel{false};
};

// Row profile = mean grey level of each row over [col0, col1).
// Decodes all frames in parallel. Fills width/height. Returns false on decode errors or cancel.
bool ComputeRowProfiles(const FrameSet& set, const AnalysisParams& p,
                        std::vector<std::vector<float>>& profiles, int& width, int& height,
                        AnalysisProgress& progress, std::string& error);

// Runs the full timing fit on precomputed row profiles.
AnalysisResult AnalyzeProfiles(const FrameSet& set, const std::vector<std::vector<float>>& profiles,
                               int width, int height, const AnalysisParams& p);

// Brightness of each row after flattening (profile / moving average - 1).
std::vector<double> HighpassProfile(const std::vector<float>& profile, int window);

bool ExportCsv(const std::string& path, const AnalysisResult& r, std::string& error);

// New, corrected frame timestamps: GPS time (mid-exposure of `refRow`) expressed on the camera's
// time axis. The strobe only gives the time modulo 1 s, so the whole seconds come from the camera
// timestamp (nearest) plus `wholeSecondsOffset`.
struct Retiming {
    double               refRow = 0;
    std::vector<int64_t> newTimestampNs;
    std::vector<int64_t> correctionNs;     // new - old, per frame
    int64_t              correctionFirstNs = 0;  // correction of frame 0
    int64_t              correctionMinNs = 0, correctionMaxNs = 0;
    double               correctionMeanNs = 0;
};
Retiming ComputeRetiming(const FrameSet& set, const AnalysisResult& r, double refRow, int wholeSecondsOffset);

// Writes <outDir>/<prefix>_<new_ns>.jpg (hard links, copies if linking fails) and
// <outDir>/timestamps.csv with old/new timestamps. Returns the number of frames written.
int WriteRetimedFrames(const FrameSet& set, const Retiming& t, const std::string& outDir, std::string& error);

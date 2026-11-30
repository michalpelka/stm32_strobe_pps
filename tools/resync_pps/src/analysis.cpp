#include "analysis.hpp"
#include "image_io.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <numeric>
#include <thread>

namespace {

constexpr double kTwoPi = 6.283185307179586;

double PosMod(double a, double m) {
    double r = std::fmod(a, m);
    return r < 0 ? r + m : r;
}

double Median(std::vector<double> v) {
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

// Lock-in at period T over rows [r0, r1): returns complex sum of x[r] * exp(+i 2pi r / T).
std::complex<double> LockIn(const std::vector<double>& x, int r0, int r1, double T) {
    const double w = kTwoPi / T;
    // Rotating phasor instead of cos/sin per row; renormalised periodically.
    std::complex<double> rot(std::cos(w), std::sin(w));
    std::complex<double> ph(std::cos(w * r0), std::sin(w * r0));
    std::complex<double> acc(0, 0);
    for (int r = r0; r < r1; ++r) {
        acc += x[r] * ph;
        ph *= rot;
        if (((r - r0) & 255) == 255) ph /= std::abs(ph);
    }
    return acc;
}

struct LineFit { double a = 0, b = 0; };  // y = a + b * x

LineFit FitLine(const std::vector<double>& x, const std::vector<double>& y, const std::vector<bool>& use) {
    double n = 0, sx = 0, sy = 0;
    for (size_t i = 0; i < x.size(); ++i) if (use[i]) { n += 1; sx += x[i]; sy += y[i]; }
    if (n < 2) return {};
    const double mx = sx / n, my = sy / n;
    double sxx = 0, sxy = 0;
    for (size_t i = 0; i < x.size(); ++i) if (use[i]) {
        sxx += (x[i] - mx) * (x[i] - mx);
        sxy += (x[i] - mx) * (y[i] - my);
    }
    LineFit f;
    f.b = sxx > 0 ? sxy / sxx : 0;
    f.a = my - f.b * mx;
    return f;
}

}  // namespace

std::vector<double> HighpassProfile(const std::vector<float>& profile, int window) {
    const int n = static_cast<int>(profile.size());
    std::vector<double> prefix(n + 1, 0.0);
    for (int i = 0; i < n; ++i) prefix[i + 1] = prefix[i] + profile[i];
    const int half = std::max(1, window / 2);
    std::vector<double> x(n);
    for (int i = 0; i < n; ++i) {
        const int a = std::max(0, i - half), b = std::min(n, i + half + 1);
        const double mean = (prefix[b] - prefix[a]) / (b - a);
        x[i] = profile[i] / std::max(mean, 1.0) - 1.0;
    }
    return x;
}

bool ComputeRowProfiles(const FrameSet& set, const AnalysisParams& p,
                        std::vector<std::vector<float>>& profiles, int& width, int& height,
                        AnalysisProgress& progress, std::string& error) {
    const int count = static_cast<int>(set.frames.size());
    profiles.assign(count, {});
    progress.total = count;
    progress.done = 0;
    std::atomic<int> next{0};
    std::atomic<bool> failed{false};
    std::mutex errMutex;
    int w0 = 0, h0 = 0;

    auto worker = [&]() {
        ImageBuffer img;
        std::string err;
        for (int i = next++; i < count && !failed && !progress.cancel; i = next++) {
            if (!LoadImageFile(set.frames[i].path, 1, img, err)) {
                std::lock_guard<std::mutex> lock(errMutex);
                error = err;
                failed = true;
                return;
            }
            {
                std::lock_guard<std::mutex> lock(errMutex);
                if (w0 == 0) { w0 = img.width; h0 = img.height; }
                else if (img.width != w0 || img.height != h0) {
                    error = "Frame size differs: " + set.frames[i].path;
                    failed = true;
                    return;
                }
            }
            const int c0 = std::clamp(p.col0, 0, img.width - 1);
            const int c1 = std::clamp(p.col1, c0 + 1, img.width);
            std::vector<float> prof(img.height);
            for (int y = 0; y < img.height; ++y) {
                const uint8_t* row = &img.pixels[static_cast<size_t>(y) * img.width];
                uint32_t s = 0;
                for (int x = c0; x < c1; ++x) s += row[x];
                prof[y] = static_cast<float>(s) / static_cast<float>(c1 - c0);
            }
            profiles[i] = std::move(prof);
            ++progress.done;
        }
    };

    const unsigned nThreads = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < nThreads; ++t) pool.emplace_back(worker);
    for (auto& t : pool) t.join();

    if (progress.cancel && !failed) { error = "Cancelled"; return false; }
    width = w0;
    height = h0;
    return !failed;
}

AnalysisResult AnalyzeProfiles(const FrameSet& set, const std::vector<std::vector<float>>& profiles,
                               int width, int height, const AnalysisParams& p) {
    AnalysisResult R;
    R.width = width;
    R.height = height;
    const int count = static_cast<int>(profiles.size());
    if (count < 3 || height < 64) { R.message = "Not enough frames"; return R; }

    const int r0 = std::clamp(p.row0, 0, height - 2);
    const int r1 = std::clamp(p.row1, r0 + 2, height);
    const int nRows = r1 - r0;

    std::vector<std::vector<double>> X(count);
    for (int i = 0; i < count; ++i) X[i] = HighpassProfile(profiles[i], p.highpassRows);

    // --- 1. Stripe period: maximise summed lock-in amplitude over a subset of frames.
    std::vector<int> subset;
    const int stride = std::max(1, count / 40);
    for (int i = 0; i < count; i += stride) subset.push_back(i);
    auto score = [&](double T) {
        double s = 0;
        for (int i : subset) s += std::abs(LockIn(X[i], r0, r1, T));
        return s;
    };
    double bestT = p.periodMinRows, bestS = -1;
    for (double T = p.periodMinRows; T <= p.periodMaxRows; T += T * T / (4.0 * nRows)) {
        const double s = score(T);
        if (s > bestS) { bestS = s; bestT = T; }
    }
    const double coarseStep = bestT * bestT / (4.0 * nRows);
    for (int pass = 0; pass < 3; ++pass) {
        const double span = coarseStep * std::pow(0.1, pass) * 2.0;
        const double lo = bestT - span, hi = bestT + span;
        for (int k = 0; k <= 100; ++k) {
            const double T = lo + (hi - lo) * k / 100.0;
            const double s = score(T);
            if (s > bestS) { bestS = s; bestT = T; }
        }
    }
    const double T = bestT;
    const double P = 1.0 / p.strobeHz;
    const double L = P / T;
    const double center = 0.5 * p.duty * P;  // pulse centre after its start
    R.periodRows = T;
    R.lineTime = L;
    R.readoutTime = L * height;

    // --- 2. Phase and PPS marker per frame.
    R.frames.resize(count);
    for (int i = 0; i < count; ++i) {
        FrameResult& f = R.frames[i];
        f.timestampNs = set.frames[i].timestampNs;
        const auto c = LockIn(X[i], r0, r1, T);
        f.amplitude = 2.0 * std::abs(c) / nRows;
        f.peakRow = PosMod(std::arg(c) / (kTwoPi / T), T);

        // Stripe contrast at each stripe centre: stripe mean minus the mean of the two
        // neighbouring troughs. Contrast (not absolute brightness) keeps the dim PPS stripe
        // detectable when ambient light lowers the modulation depth.
        std::vector<double> rows, vals;
        const int halfWin = std::max(2, static_cast<int>(T * 0.08));
        auto meanAt = [&](double centre) {
            const int qi = static_cast<int>(centre);
            double s = 0; int n = 0;
            for (int r = qi - halfWin; r <= qi + halfWin; ++r)
                if (r >= 0 && r < height) { s += X[i][r]; ++n; }
            return n ? s / n : 0.0;
        };
        for (double q = f.peakRow; q < height; q += T) {
            if (q < p.markerEdgeRows || q > height - p.markerEdgeRows) continue;
            const double trough = 0.5 * (meanAt(std::max(q - 0.5 * T, 0.0)) +
                                         meanAt(std::min(q + 0.5 * T, height - 1.0)));
            rows.push_back(q);
            vals.push_back(meanAt(q) - trough);
        }
        if (vals.size() >= 3) {
            const double med = Median(vals);
            size_t j = std::min_element(vals.begin(), vals.end()) - vals.begin();
            // At the top/bottom edge only one neighbour exists; require each existing one to be bright.
            const bool prevOk = j == 0 || vals[j - 1] / med > p.markerNeighborRatio;
            const bool nextOk = j + 1 == vals.size() || vals[j + 1] / med > p.markerNeighborRatio;
            if (med > 0 && vals[j] / med < p.markerDimRatio && prevOk && nextOk) {
                f.marker = true;
                f.markerRow = rows[j];
                R.markerFrames.push_back(i);
            }
        }
    }

    // The PPS stripe is exposed in a single frame only, so markers in adjacent frames are
    // scene artefacts (occlusion, lighting change): drop such runs.
    {
        std::vector<int> kept;
        for (size_t k = 0; k < R.markerFrames.size(); ++k) {
            const int i = R.markerFrames[k];
            const bool prevAdj = k > 0 && R.markerFrames[k - 1] == i - 1;
            const bool nextAdj = k + 1 < R.markerFrames.size() && R.markerFrames[k + 1] == i + 1;
            if (prevAdj || nextAdj) R.frames[i].marker = false;
            else kept.push_back(i);
        }
        R.markerFrames.swap(kept);
    }

    // --- 3. Frame numbers from camera timestamps (handles dropped frames).
    std::vector<double> steps;
    for (int i = 1; i < count; ++i)
        steps.push_back((set.frames[i].timestampNs - set.frames[i - 1].timestampNs) * 1e-9);
    const double Pf0 = Median(steps);
    R.framePeriodNominal = Pf0;
    std::vector<double> n(count);
    const int64_t ts0 = set.frames[0].timestampNs;
    for (int i = 0; i < count; ++i)
        n[i] = std::round((set.frames[i].timestampNs - ts0) * 1e-9 / Pf0);

    // --- 4. Unwrap GPS(row 0) mod P into a continuous time, frame by frame.
    std::vector<double> y(count);
    for (int i = 0; i < count; ++i) {
        const double raw = PosMod(center - R.frames[i].peakRow * L, P);
        if (i == 0) { y[i] = raw; continue; }
        const double target = y[i - 1] + (n[i] - n[i - 1]) * Pf0;
        y[i] = raw + P * std::round((target - raw) / P);
    }

    // --- 5. Linear fit y = G + n * Pf on frames without the (phase-biasing) PPS stripe.
    std::vector<bool> use(count);
    for (int i = 0; i < count; ++i) use[i] = !R.frames[i].marker;
    LineFit fit = FitLine(n, y, use);
    for (int pass = 0; pass < 2; ++pass) {  // re-unwrap against the fitted line, refit
        for (int i = 0; i < count; ++i) {
            const double pred = fit.a + fit.b * n[i];
            y[i] = y[i] + P * std::round((pred - y[i]) / P);
        }
        fit = FitLine(n, y, use);
    }
    R.framePeriodGps = fit.b;
    R.driftPpm = (Pf0 / fit.b - 1.0) * 1e6;  // camera clock rate error vs GPS
    double ss = 0; int nu = 0;
    for (int i = 0; i < count; ++i) {
        FrameResult& f = R.frames[i];
        f.row0ModP = y[i];
        f.residual = y[i] - (fit.a + fit.b * n[i]);
        if (use[i]) { ss += f.residual * f.residual; ++nu; R.residualMax = std::max(R.residualMax, std::abs(f.residual)); }
    }
    R.residualRms = nu ? std::sqrt(ss / nu) : 0;

    // --- 6. Absolute time-of-second from the PPS stripe.
    // The dim stripe's pulse starts at the full GPS second, and its grid centre is at +center.
    if (!R.markerFrames.empty()) {
        std::vector<double> g0s;
        for (int i : R.markerFrames) {
            const double frac  = PosMod(center - R.frames[i].markerRow * L, 1.0);  // GPS(row0) mod 1 s
            const double model = fit.a + fit.b * n[i];
            // frac - model = whole strobe periods + small marker phase bias; keep only the periods.
            const double k = std::round((frac - model) / P);
            g0s.push_back(PosMod(fit.a + k * P, 1.0));  // GPS(row0) of frame n=0, mod 1 s
        }
        // Pick the candidate most markers agree with (same millisecond), average those.
        auto dist = [](double a, double b) { return std::abs(PosMod(a - b + 0.5, 1.0) - 0.5); };
        size_t best = 0; int bestVotes = -1;
        for (size_t a = 0; a < g0s.size(); ++a) {
            int votes = 0;
            for (double g : g0s) votes += dist(g, g0s[a]) < 0.5 * P;
            if (votes > bestVotes) { bestVotes = votes; best = a; }
        }
        double acc = 0;
        for (double g : g0s)
            if (dist(g, g0s[best]) < 0.5 * P) acc += PosMod(g - g0s[best] + 0.5, 1.0) - 0.5;
        R.gps0Frac = PosMod(g0s[best] + acc / bestVotes, 1.0);
        R.markersAgree = bestVotes;
    }
    for (int i = 0; i < count; ++i)
        R.frames[i].gpsRow0Frac = PosMod(R.gps0Frac + fit.b * n[i], 1.0);

    // --- 7. Camera timestamp error vs the uniform frame grid.
    std::vector<double> tsRel(count);
    for (int i = 0; i < count; ++i) tsRel[i] = (set.frames[i].timestampNs - ts0) * 1e-9;
    std::vector<bool> all(count, true);
    const LineFit tfit = FitLine(n, tsRel, all);
    double se = 0;
    for (int i = 0; i < count; ++i) {
        const double e = tsRel[i] - (tfit.a + tfit.b * n[i]);
        R.frames[i].timestampError = e;
        se += e * e;
        R.timestampErrorMax = std::max(R.timestampErrorMax, std::abs(e));
    }
    R.timestampErrorRms = std::sqrt(se / count);

    R.ok = true;
    char buf[256];
    std::snprintf(buf, sizeof buf, "%d frames, %zu PPS markers%s", count, R.markerFrames.size(),
                  R.markerFrames.empty() ? " (time-of-second unknown)" : "");
    R.message = buf;
    return R;
}

bool ExportCsv(const std::string& path, const AnalysisResult& r, std::string& error) {
    std::ofstream out(path);
    if (!out) { error = "Cannot write " + path; return false; }
    char buf[512];
    std::snprintf(buf, sizeof buf,
                  "# resync_pps\n# stripe_period_rows=%.4f line_time_us=%.5f readout_ms=%.4f\n"
                  "# frame_period_gps_us=%.4f drift_ppm=%.3f residual_rms_us=%.3f\n"
                  "# gps_s(frame,row) = gps_row0_frac_s + row * line_time  (mid-exposure, modulo 1 s)\n",
                  r.periodRows, r.lineTime * 1e6, r.readoutTime * 1e3, r.framePeriodGps * 1e6, r.driftPpm,
                  r.residualRms * 1e6);
    out << buf;
    out << "frame,timestamp_ns,marker,gps_row0_frac_s,gps_center_row_frac_s,residual_us,timestamp_error_us,amplitude\n";
    for (size_t i = 0; i < r.frames.size(); ++i) {
        const FrameResult& f = r.frames[i];
        const double center = std::fmod(f.gpsRow0Frac + 0.5 * r.height * r.lineTime, 1.0);
        std::snprintf(buf, sizeof buf, "%zu,%lld,%d,%.9f,%.9f,%.3f,%.3f,%.4f\n", i,
                      static_cast<long long>(f.timestampNs), f.marker ? 1 : 0, f.gpsRow0Frac, center,
                      f.residual * 1e6, f.timestampError * 1e6, f.amplitude);
        out << buf;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
Retiming ComputeRetiming(const FrameSet& set, const AnalysisResult& r, double refRow, int wholeSecondsOffset) {
    Retiming t;
    t.refRow = refRow;
    const size_t count = std::min(set.frames.size(), r.frames.size());
    t.newTimestampNs.resize(count);
    t.correctionNs.resize(count);
    constexpr int64_t kSecond = 1000000000LL;
    int64_t prev = 0;
    double sum = 0;
    for (size_t i = 0; i < count; ++i) {
        const int64_t ts = set.frames[i].timestampNs;
        const double gpsFrac = PosMod(r.frames[i].gpsRow0Frac + refRow * r.lineTime, 1.0);
        const int64_t gpsFracNs = static_cast<int64_t>(std::llround(gpsFrac * 1e9)) % kSecond;
        const int64_t tsFracNs = ((ts % kSecond) + kSecond) % kSecond;
        int64_t corr = gpsFracNs - tsFracNs;  // correct modulo 1 s
        if (i == 0) {
            // Nearest whole second: correction in [-0.5 s, 0.5 s), then the user's offset.
            if (corr >= kSecond / 2) corr -= kSecond;
            if (corr < -kSecond / 2) corr += kSecond;
            corr += static_cast<int64_t>(wholeSecondsOffset) * kSecond;
        } else {
            // Stay on the same whole second as the previous frame.
            corr += kSecond * static_cast<int64_t>(std::llround(static_cast<double>(prev - corr) / kSecond));
        }
        prev = corr;
        t.correctionNs[i] = corr;
        t.newTimestampNs[i] = ts + corr;
        sum += static_cast<double>(corr);
    }
    if (count) {
        t.correctionFirstNs = t.correctionNs[0];
        t.correctionMinNs = *std::min_element(t.correctionNs.begin(), t.correctionNs.end());
        t.correctionMaxNs = *std::max_element(t.correctionNs.begin(), t.correctionNs.end());
        t.correctionMeanNs = sum / count;
    }
    return t;
}

int WriteRetimedFrames(const FrameSet& set, const Retiming& t, const std::string& outDir, std::string& error) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(outDir, ec);
    if (ec) { error = "Cannot create " + outDir + ": " + ec.message(); return 0; }

    std::ofstream csv(fs::path(outDir) / "timestamps.csv");
    if (!csv) { error = "Cannot write timestamps.csv in " + outDir; return 0; }
    char line[256];
    std::snprintf(line, sizeof line, "# reference row %.1f (mid-exposure)\nframe,old_timestamp_ns,new_timestamp_ns,correction_ns\n", t.refRow);
    csv << line;

    int written = 0;
    for (size_t i = 0; i < t.newTimestampNs.size(); ++i) {
        const fs::path src = set.frames[i].path;
        std::string stem = src.stem().string();
        const auto us = stem.rfind('_');
        const std::string prefix = us == std::string::npos ? stem : stem.substr(0, us);
        const fs::path dst = fs::path(outDir) / (prefix + "_" + std::to_string(t.newTimestampNs[i]) + src.extension().string());
        fs::remove(dst, ec);
        fs::create_hard_link(src, dst, ec);
        if (ec) {
            ec.clear();
            fs::copy_file(src, dst, fs::copy_options::overwrite_existing, ec);
            if (ec) { error = "Cannot write " + dst.string() + ": " + ec.message(); return written; }
        }
        std::snprintf(line, sizeof line, "%zu,%lld,%lld,%lld\n", i, static_cast<long long>(set.frames[i].timestampNs),
                      static_cast<long long>(t.newTimestampNs[i]), static_cast<long long>(t.correctionNs[i]));
        csv << line;
        ++written;
    }
    return written;
}

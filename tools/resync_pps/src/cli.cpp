// resync_pps_cli <cam_dir> [out.csv] [--write] - runs the analysis without the UI and prints a summary.
// --write: creates <cam_dir>_resync/ with frames renamed to the new timestamps (centre row).
#include "analysis.hpp"
#include "frame_set.hpp"

#include <cstdio>
#include <string>

int main(int argc, char** argv) {
    std::vector<std::string> args;
    bool write = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--write") write = true;
        else args.push_back(argv[i]);
    }
    if (args.empty()) {
        std::fprintf(stderr, "usage: %s <cam_dir> [out.csv] [--write]\n", argv[0]);
        return 2;
    }
    AnalysisParams params;
    FrameSet set;
    std::string error;
    if (!LoadFrameSet(args[0], set, error)) { std::fprintf(stderr, "%s\n", error.c_str()); return 1; }

    AnalysisProgress progress;
    std::vector<std::vector<float>> profiles;
    int w = 0, h = 0;
    if (!ComputeRowProfiles(set, params, profiles, w, h, progress, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    const AnalysisResult r = AnalyzeProfiles(set, profiles, w, h, params);
    if (!r.ok) { std::fprintf(stderr, "%s\n", r.message.c_str()); return 1; }

    std::printf("%s\n", r.message.c_str());
    std::printf("image              %d x %d\n", r.width, r.height);
    std::printf("stripe period      %.3f rows\n", r.periodRows);
    std::printf("line time          %.4f us\n", r.lineTime * 1e6);
    std::printf("readout            %.3f ms\n", r.readoutTime * 1e3);
    std::printf("frame period       camera %.3f us, GPS %.4f us\n", r.framePeriodNominal * 1e6, r.framePeriodGps * 1e6);
    std::printf("clock drift        %+.3f ppm\n", r.driftPpm);
    std::printf("phase residual     RMS %.3f us, max %.3f us\n", r.residualRms * 1e6, r.residualMax * 1e6);
    std::printf("timestamp error    RMS %.2f us, max %.2f us\n", r.timestampErrorRms * 1e6, r.timestampErrorMax * 1e6);
    std::printf("marker frames     ");
    for (int i : r.markerFrames) std::printf(" %d", i);
    std::printf("\n");
    if (!r.markerFrames.empty())
        std::printf("GPS row0 frame0    %.9f s (mod 1 s), markers agree %d/%zu\n", r.gps0Frac, r.markersAgree, r.markerFrames.size());
    if (!r.markerFrames.empty()) {
        const Retiming t = ComputeRetiming(set, r, 0.5 * r.height, 0);
        std::printf("CORRECTION         %+.6f ms (centre row; frame 0), range %+.6f .. %+.6f ms\n",
                    t.correctionFirstNs * 1e-6, t.correctionMinNs * 1e-6, t.correctionMaxNs * 1e-6);
    }

    if (args.size() > 1) {
        if (!ExportCsv(args[1], r, error)) { std::fprintf(stderr, "%s\n", error.c_str()); return 1; }
        std::printf("saved %s\n", args[1].c_str());
    }
    if (write) {
        if (r.markerFrames.empty()) { std::fprintf(stderr, "no PPS marker, cannot retime\n"); return 1; }
        std::string dir = args[0];
        while (dir.size() > 1 && dir.back() == '/') dir.pop_back();
        const Retiming t = ComputeRetiming(set, r, 0.5 * r.height, 0);
        const int n = WriteRetimedFrames(set, t, dir + "_resync", error);
        if (!error.empty()) { std::fprintf(stderr, "%s\n", error.c_str()); return 1; }
        std::printf("wrote %d frames to %s_resync\n", n, dir.c_str());
    }
    return 0;
}

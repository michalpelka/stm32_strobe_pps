// resync_pps - camera-to-PPS synchronization using a PPS-locked strobe and the rolling shutter.
// Input: frames extracted from an Insta360 recording: <recording>/cam_*/<name>_<timestamp_ns>.jpg
//
// Usage: resync_pps [recording_dir] [--screenshot out.png]
//   A recording folder can also be dropped onto the window. With a folder argument the first
//   camera is analysed right away; --screenshot saves the window once results are shown and exits.
#include "raylib.h"
#include "imgui.h"
#include "imgui_internal.h"  // DockBuilder
#include "rlImGui.h"

#include "analysis.hpp"
#include "frame_set.hpp"
#include "image_io.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

// ---------------------------------------------------------------------------------------------
// Background job: list frames -> row profiles -> fit
// ---------------------------------------------------------------------------------------------
struct Job {
    std::thread       thread;
    AnalysisProgress  progress;
    std::atomic<bool> finished{false};
    // Outputs (read by the UI only after `finished`)
    bool                            ok = false;
    std::string                     error;
    FrameSet                        frames;
    std::vector<std::vector<float>> profiles;
    int                             width = 0, height = 0;
    AnalysisResult                  result;

    ~Job() {
        progress.cancel = true;
        if (thread.joinable()) thread.join();
    }
};

static std::unique_ptr<Job> StartJob(const std::string& camDir, const AnalysisParams& params) {
    auto job = std::make_unique<Job>();
    Job* j = job.get();
    j->thread = std::thread([j, camDir, params]() {
        if (LoadFrameSet(camDir, j->frames, j->error) &&
            ComputeRowProfiles(j->frames, params, j->profiles, j->width, j->height, j->progress, j->error)) {
            j->result = AnalyzeProfiles(j->frames, j->profiles, j->width, j->height, params);
            j->ok = j->result.ok;
            if (!j->ok) j->error = j->result.message;
        }
        j->finished = true;
    });
    return job;
}

// ---------------------------------------------------------------------------------------------
// Application state
// ---------------------------------------------------------------------------------------------
struct Preview {
    Texture2D texture{};
    int       frame = -1;
    int       scale = 4;  // display downscale factor
    std::string error;
};

struct AppState {
    char recordingDir[1024] = "";
    std::vector<std::string> cameraDirs;
    int  cameraIndex = 0;

    AnalysisParams params;
    std::unique_ptr<Job> job;      // running or finished job
    bool hasData = false;          // job finished successfully

    int  frameIndex = 0;
    bool showStripes = true;
    bool showRowRange = false;
    Preview preview;

    // New timestamps
    int refRowMode = 1;         // 0 first row, 1 centre row, 2 last row, 3 custom
    int refRowCustom = 1920;
    int wholeSeconds = 0;       // extra whole seconds (not measurable with the strobe)

    std::string status;
};

static void RefreshCameras(AppState& s) {
    s.cameraDirs = ListCameraDirs(s.recordingDir);
    s.cameraIndex = 0;
    for (int i = 0; i < static_cast<int>(s.cameraDirs.size()); ++i)  // prefer the front lens
        if (fs::path(s.cameraDirs[i]).filename() == "cam_front") s.cameraIndex = i;
}

static std::string CameraName(const std::string& dir) { return fs::path(dir).filename().string(); }

// ---------------------------------------------------------------------------------------------
// Preview texture
// ---------------------------------------------------------------------------------------------
static void UpdatePreview(AppState& s) {
    if (!s.hasData) return;
    const auto& frames = s.job->frames.frames;
    if (frames.empty()) return;
    s.frameIndex = std::clamp(s.frameIndex, 0, static_cast<int>(frames.size()) - 1);
    if (s.preview.frame == s.frameIndex) return;

    ImageBuffer img;
    if (!LoadImageFile(frames[s.frameIndex].path, 3, img, s.preview.error)) return;
    s.preview.error.clear();
    s.preview.scale = std::max(1, img.width / 1024);
    ImageBuffer small = Downscale(img, s.preview.scale);

    Image rl{};
    rl.data = small.pixels.data();
    rl.width = small.width;
    rl.height = small.height;
    rl.mipmaps = 1;
    rl.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8;
    if (s.preview.texture.id != 0 && s.preview.texture.width == rl.width && s.preview.texture.height == rl.height) {
        UpdateTexture(s.preview.texture, rl.data);
    } else {
        if (s.preview.texture.id != 0) UnloadTexture(s.preview.texture);
        s.preview.texture = LoadTextureFromImage(rl);
        SetTextureFilter(s.preview.texture, TEXTURE_FILTER_BILINEAR);
    }
    s.preview.frame = s.frameIndex;
}

// ---------------------------------------------------------------------------------------------
// Panels
// ---------------------------------------------------------------------------------------------
static void DrawRecordingPanel(AppState& s) {
    ImGui::Begin("Recording");

    ImGui::TextDisabled("Folder with cam_front / cam_back (drop it on the window)");
    ImGui::SetNextItemWidth(-80);
    if (ImGui::InputText("##dir", s.recordingDir, sizeof(s.recordingDir))) RefreshCameras(s);
    ImGui::SameLine();
    if (ImGui::Button("Rescan")) RefreshCameras(s);

    if (s.cameraDirs.empty()) {
        ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "No cam_* folders found");
    } else {
        const std::string current = CameraName(s.cameraDirs[s.cameraIndex]);
        if (ImGui::BeginCombo("camera", current.c_str())) {
            for (int i = 0; i < static_cast<int>(s.cameraDirs.size()); ++i)
                if (ImGui::Selectable(CameraName(s.cameraDirs[i]).c_str(), i == s.cameraIndex)) s.cameraIndex = i;
            ImGui::EndCombo();
        }
    }

    ImGui::SeparatorText("Strobe");
    AnalysisParams& p = s.params;
    ImGui::InputDouble("frequency [Hz]", &p.strobeHz, 1.0, 100.0, "%.3f");
    float duty = static_cast<float>(p.duty), ppsDuty = static_cast<float>(p.ppsDuty);
    if (ImGui::SliderFloat("duty", &duty, 0.01f, 0.99f, "%.2f")) p.duty = duty;
    if (ImGui::SliderFloat("PPS pulse duty", &ppsDuty, 0.01f, 0.99f, "%.2f")) p.ppsDuty = ppsDuty;

    if (ImGui::CollapsingHeader("Advanced")) {
        ImGui::DragIntRange2("columns", &p.col0, &p.col1, 4, 0, 16384);
        ImGui::DragIntRange2("rows (fit)", &p.row0, &p.row1, 4, 0, 16384);
        ImGui::DragInt("high-pass window [rows]", &p.highpassRows, 2, 11, 4001);
        float tmin = static_cast<float>(p.periodMinRows), tmax = static_cast<float>(p.periodMaxRows);
        if (ImGui::DragFloatRange2("stripe period search [rows]", &tmin, &tmax, 1, 4, 5000, "%.0f")) {
            p.periodMinRows = tmin;
            p.periodMaxRows = tmax;
        }
        float dim = static_cast<float>(p.markerDimRatio), nb = static_cast<float>(p.markerNeighborRatio);
        if (ImGui::SliderFloat("marker: max brightness", &dim, 0.05f, 0.95f, "%.2f")) p.markerDimRatio = dim;
        if (ImGui::SliderFloat("marker: neighbour min", &nb, 0.05f, 0.95f, "%.2f")) p.markerNeighborRatio = nb;
        ImGui::DragInt("marker: edge margin [rows]", &p.markerEdgeRows, 2, 0, 4000);
    }

    ImGui::Separator();
    const bool running = s.job && !s.job->finished;
    ImGui::BeginDisabled(running || s.cameraDirs.empty());
    if (ImGui::Button("Analyze", ImVec2(120, 0))) {
        s.job.reset();
        s.hasData = false;
        s.preview.frame = -1;
        s.job = StartJob(s.cameraDirs[s.cameraIndex], s.params);
        s.status = "Decoding frames...";
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!s.hasData || running);
    if (ImGui::Button("Refit", ImVec2(120, 0))) {
        // Profiles are kept; only the fit runs again (strobe / fit / marker parameters).
        s.job->result = AnalyzeProfiles(s.job->frames, s.job->profiles, s.job->width, s.job->height, s.params);
        s.status = s.job->result.message;
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Re-run the fit on cached row profiles.\nColumn range changes need Analyze.");
    ImGui::EndDisabled();

    if (running) {
        const int done = s.job->progress.done, total = std::max(1, s.job->progress.total.load());
        char label[64];
        std::snprintf(label, sizeof label, "%d / %d frames", done, total);
        ImGui::ProgressBar(static_cast<float>(done) / total, ImVec2(-80, 0), label);
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) s.job->progress.cancel = true;
    }
    if (!s.status.empty()) ImGui::TextWrapped("%s", s.status.c_str());

    ImGui::BeginDisabled(!s.hasData);
    if (ImGui::Button("Export CSV")) {
        const std::string cam = CameraName(s.cameraDirs[s.cameraIndex]);
        const std::string out = (fs::path(s.recordingDir) / ("resync_" + cam + ".csv")).string();
        std::string err;
        s.status = ExportCsv(out, s.job->result, err) ? "Saved " + out : err;
    }
    ImGui::EndDisabled();
    ImGui::End();
}

static void ResultRow(const char* name, const char* fmt, double v, const char* help = nullptr) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(name);
    if (help && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", help);
    ImGui::TableNextColumn();
    ImGui::Text(fmt, v);
}

static double ReferenceRow(const AppState& s, int height) {
    switch (s.refRowMode) {
        case 0: return 0.0;
        case 2: return height - 1.0;
        case 3: return std::clamp(s.refRowCustom, 0, height - 1);
        default: return 0.5 * height;
    }
}

static void DrawNewTimestamps(AppState& s) {
    const AnalysisResult& r = s.job->result;
    ImGui::SeparatorText("New timestamps");
    if (r.markerFrames.empty()) {
        ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "No PPS marker found - time-of-second unknown.");
        return;
    }
    const char* modes[] = {"first row", "centre row", "last row", "custom row"};
    ImGui::SetNextItemWidth(140);
    ImGui::Combo("timestamp = mid-exposure of", &s.refRowMode, modes, IM_ARRAYSIZE(modes));
    if (s.refRowMode == 3) {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(90);
        ImGui::InputInt("##refrow", &s.refRowCustom, 0);
    }
    ImGui::SetNextItemWidth(140);
    ImGui::InputInt("extra whole seconds", &s.wholeSeconds);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The strobe gives the time only modulo 1 s.\n"
                          "Whole seconds are taken from the camera clock (nearest);\n"
                          "add an offset here if the camera clock is off by more than 0.5 s.");

    const Retiming t = ComputeRetiming(s.job->frames, r, ReferenceRow(s, r.height), s.wholeSeconds);

    // Highlighted correction value
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.10f, 0.28f, 0.48f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0.35f, 0.65f, 1.0f, 1.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 2.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
    ImGui::BeginChild("correction", ImVec2(0, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextUnformatted("Correction (new - camera timestamp)");
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.9f);
    ImGui::TextColored(ImVec4(1.0f, 0.88f, 0.35f, 1.0f), "%+.6f ms", t.correctionFirstNs * 1e-6);
    ImGui::PopFont();
    ImGui::TextWrapped("at frame 0; whole recording %+.3f .. %+.3f ms", t.correctionMinNs * 1e-6, t.correctionMaxNs * 1e-6);
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("spread = clock drift (%+.2f ppm) + camera timestamp jumps", r.driftPpm);
    ImGui::PopStyleColor();
    ImGui::EndChild();
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(2);

    if (ImGui::Button("Write new timestamps", ImVec2(-1, 0))) {
        const fs::path cam = s.cameraDirs[s.cameraIndex];
        const std::string outDir = (cam.parent_path() / (cam.filename().string() + "_resync")).string();
        std::string err;
        const int n = WriteRetimedFrames(s.job->frames, t, outDir, err);
        s.status = err.empty() ? "Wrote " + std::to_string(n) + " frames + timestamps.csv to " + outDir : err;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Creates <camera>_resync/ next to the camera folder: the same JPGs (hard links)\n"
                          "named with the new timestamps, plus timestamps.csv (old -> new).\n"
                          "Original files are not touched.");
}

static void DrawResultsPanel(AppState& s) {
    ImGui::Begin("Results");
    if (!s.hasData) {
        ImGui::TextDisabled("Run Analyze to see results.");
        ImGui::End();
        return;
    }
    const AnalysisResult& r = s.job->result;
    if (!r.ok) {
        ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "%s", r.message.c_str());
        ImGui::End();
        return;
    }
    ImGui::TextUnformatted(r.message.c_str());
    if (ImGui::BeginTable("res", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH)) {
        ImGui::TableSetupColumn("quantity", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
        ResultRow("image", "%.0f rows", r.height);
        ResultRow("stripe period", "%.3f rows", r.periodRows, "Rows per strobe period");
        ResultRow("line time", "%.4f us", r.lineTime * 1e6);
        ResultRow("readout (all rows)", "%.3f ms", r.readoutTime * 1e3);
        ResultRow("frame period, camera", "%.3f us", r.framePeriodNominal * 1e6, "Median camera timestamp step");
        ResultRow("frame period, GPS", "%.4f us", r.framePeriodGps * 1e6);
        ResultRow("camera clock drift", "%+.3f ppm", r.driftPpm, "Positive: camera clock runs fast");
        ResultRow("phase residual RMS", "%.3f us", r.residualRms * 1e6, "Frames without the PPS stripe");
        ResultRow("phase residual max", "%.3f us", r.residualMax * 1e6);
        ResultRow("timestamp error RMS", "%.2f us", r.timestampErrorRms * 1e6,
                  "Camera timestamps vs the uniform frame grid");
        ResultRow("timestamp error max", "%.2f us", r.timestampErrorMax * 1e6);
        if (!r.markerFrames.empty()) {
            ResultRow("GPS sec. fraction, frame 0", "%.9f s", r.gps0Frac, "Mid-exposure, modulo 1 s");
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted("PPS markers agree");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Each PPS stripe points at the millisecond where the GPS second starts.\n"
                                  "All of them should point at the same one.");
            ImGui::TableNextColumn();
            const bool allAgree = r.markersAgree == static_cast<int>(r.markerFrames.size());
            ImGui::TextColored(allAgree ? ImVec4(0.4f, 0.9f, 0.5f, 1) : ImVec4(1, 0.5f, 0.3f, 1), "%d / %zu",
                               r.markersAgree, r.markerFrames.size());
        }
        ImGui::EndTable();
    }

    DrawNewTimestamps(s);

    // Per-frame series
    const int n = static_cast<int>(r.frames.size());
    std::vector<float> res(n), tse(n), amp(n);
    for (int i = 0; i < n; ++i) {
        res[i] = r.frames[i].marker ? 0.0f : static_cast<float>(r.frames[i].residual * 1e6);
        tse[i] = static_cast<float>(r.frames[i].timestampError * 1e6);
        amp[i] = static_cast<float>(r.frames[i].amplitude);
    }
    const float w = ImGui::GetContentRegionAvail().x;
    auto plot = [&](const char* title, const std::vector<float>& v, const char* unit) {
        const auto [mn, mx] = std::minmax_element(v.begin(), v.end());
        char overlay[96];
        std::snprintf(overlay, sizeof overlay, "%s  [%.2f .. %.2f %s]", title, *mn, *mx, unit);
        ImGui::PlotLines(("##" + std::string(title)).c_str(), v.data(), n, 0, overlay, *mn, *mx, ImVec2(w, 90));
        if (ImGui::IsItemHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const float t = (ImGui::GetMousePos().x - ImGui::GetItemRectMin().x) / ImGui::GetItemRectSize().x;
            s.frameIndex = std::clamp(static_cast<int>(t * n), 0, n - 1);
        }
    };
    ImGui::SeparatorText("Per frame (click to select)");
    plot("phase residual", res, "us");
    plot("camera timestamp error", tse, "us");
    plot("stripe amplitude", amp, "");
    ImGui::End();
}

static void DrawFramePanel(AppState& s) {
    ImGui::Begin("Frame");
    if (!s.hasData) {
        ImGui::TextDisabled("No frames loaded.");
        ImGui::End();
        return;
    }
    const AnalysisResult& r = s.job->result;
    const int n = static_cast<int>(s.job->frames.frames.size());
    ImGui::SetNextItemWidth(-340);
    ImGui::SliderInt("##frame", &s.frameIndex, 0, n - 1, "frame %d");
    ImGui::SameLine();
    if (ImGui::ArrowButton("##prev", ImGuiDir_Left)) s.frameIndex = std::max(0, s.frameIndex - 1);
    ImGui::SameLine();
    if (ImGui::ArrowButton("##next", ImGuiDir_Right)) s.frameIndex = std::min(n - 1, s.frameIndex + 1);
    ImGui::SameLine();
    if (ImGui::Button("next PPS") && !r.markerFrames.empty()) {
        auto it = std::upper_bound(r.markerFrames.begin(), r.markerFrames.end(), s.frameIndex);
        s.frameIndex = it != r.markerFrames.end() ? *it : r.markerFrames.front();
    }
    ImGui::SameLine();
    ImGui::Checkbox("stripes", &s.showStripes);
    ImGui::SameLine();
    ImGui::Checkbox("fit rows", &s.showRowRange);

    UpdatePreview(s);
    if (!s.preview.error.empty()) ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "%s", s.preview.error.c_str());

    const FrameResult* f = r.ok && s.frameIndex < static_cast<int>(r.frames.size()) ? &r.frames[s.frameIndex] : nullptr;
    if (f) {
        const double center = std::fmod(f->gpsRow0Frac + 0.5 * r.height * r.lineTime, 1.0);
        ImGui::Text("ts %lld ns   GPS row 0: %.7f s   centre row: %.7f s   residual %+.2f us%s",
                    static_cast<long long>(f->timestampNs), f->gpsRow0Frac, center, f->residual * 1e6,
                    f->marker ? "   [PPS]" : "");
    }

    if (s.preview.texture.id == 0) { ImGui::End(); return; }

    // Image + row profile side by side, fitted to the available space.
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float profileW = 140.0f;
    const float side = std::max(64.0f, std::min(avail.x - profileW - 8, avail.y));
    const float scale = side / static_cast<float>(s.preview.texture.height);
    const float imgW = s.preview.texture.width * scale, imgH = side;
    rlImGuiImageSize(&s.preview.texture, static_cast<int>(imgW), static_cast<int>(imgH));
    const ImVec2 p0 = ImGui::GetItemRectMin();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float rowToPx = imgH / static_cast<float>(r.height);

    if (s.showRowRange) {
        dl->AddLine({p0.x, p0.y + s.params.row0 * rowToPx}, {p0.x + imgW, p0.y + s.params.row0 * rowToPx}, IM_COL32(255, 255, 0, 160));
        dl->AddLine({p0.x, p0.y + s.params.row1 * rowToPx}, {p0.x + imgW, p0.y + s.params.row1 * rowToPx}, IM_COL32(255, 255, 0, 160));
    }
    if (f && s.showStripes) {
        for (double q = f->peakRow; q < r.height; q += r.periodRows) {
            const float y = p0.y + static_cast<float>(q) * rowToPx;
            dl->AddLine({p0.x, y}, {p0.x + imgW, y}, IM_COL32(0, 220, 255, 110));
        }
        if (f->marker) {
            const float y = p0.y + static_cast<float>(f->markerRow) * rowToPx;
            dl->AddLine({p0.x, y}, {p0.x + imgW, y}, IM_COL32(255, 60, 60, 255), 2.0f);
            dl->AddText({p0.x + 6, y - 18}, IM_COL32(255, 80, 80, 255), "PPS");
        }
    }

    // Row brightness profile (vertical, aligned with image rows)
    ImGui::SameLine();
    const ImVec2 q0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##profile", ImVec2(profileW, imgH));
    dl->AddRectFilled(q0, {q0.x + profileW, q0.y + imgH}, IM_COL32(30, 32, 38, 255));
    const auto& prof = s.job->profiles[s.frameIndex];
    if (!prof.empty()) {
        const float mx = std::max(1.0f, *std::max_element(prof.begin(), prof.end()));
        const int step = std::max(1, static_cast<int>(prof.size() / std::max(1.0f, imgH)));
        ImVec2 prev{};
        for (size_t row = 0; row < prof.size(); row += step) {
            const ImVec2 pt{q0.x + prof[row] / mx * (profileW - 4) + 2, q0.y + row * rowToPx};
            if (row) dl->AddLine(prev, pt, IM_COL32(220, 220, 230, 255));
            prev = pt;
        }
    }
    if (ImGui::IsItemHovered() || (ImGui::IsMouseHoveringRect(p0, {p0.x + imgW, p0.y + imgH}))) {
        const int row = static_cast<int>((ImGui::GetMousePos().y - p0.y) / rowToPx);
        if (row >= 0 && row < r.height && f) {
            const double t = std::fmod(f->gpsRow0Frac + row * r.lineTime, 1.0);
            ImGui::SetTooltip("row %d\nGPS %.7f s (mid-exposure)\nbrightness %.1f", row, t,
                              row < static_cast<int>(prof.size()) ? prof[row] : 0.0f);
        }
    }
    ImGui::End();
}

static void BuildDefaultLayout(ImGuiID dockspace) {
    ImGui::DockBuilderRemoveNode(dockspace);
    ImGui::DockBuilderAddNode(dockspace, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(dockspace, ImGui::GetMainViewport()->Size);
    ImGuiID left = 0, right = 0;
    ImGui::DockBuilderSplitNode(dockspace, ImGuiDir_Left, 0.32f, &left, &right);
    ImGuiID leftTop = 0, leftBottom = 0;
    ImGui::DockBuilderSplitNode(left, ImGuiDir_Up, 0.45f, &leftTop, &leftBottom);
    ImGui::DockBuilderDockWindow("Recording", leftTop);
    ImGui::DockBuilderDockWindow("Results", leftBottom);
    ImGui::DockBuilderDockWindow("Frame", right);
    ImGui::DockBuilderFinish(dockspace);
}

// ---------------------------------------------------------------------------------------------
int main(int argc, char** argv) {
    AppState s;
    std::string screenshotPath;
    bool autoAnalyze = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--screenshot" && i + 1 < argc) { screenshotPath = argv[++i]; continue; }
        std::snprintf(s.recordingDir, sizeof s.recordingDir, "%s", a.c_str());
        RefreshCameras(s);
        autoAnalyze = !s.cameraDirs.empty();
    }
    int framesSinceResult = -1;

    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
    InitWindow(1500, 950, "resync_pps");
    SetTargetFPS(60);

    rlImGuiSetup(true);
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    // ImGui 1.92 loads glyphs on demand; a Unicode font is enough for µs and non-ASCII paths
    const char* fontPath = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";
    if (FileExists(fontPath)) ImGui::GetIO().FontDefault = ImGui::GetIO().Fonts->AddFontFromFileTTF(fontPath, 16.0f);

    if (autoAnalyze) {
        s.job = StartJob(s.cameraDirs[s.cameraIndex], s.params);
        s.status = "Decoding frames...";
    }

    bool layoutBuilt = false;
    while (!WindowShouldClose()) {
        if (IsFileDropped()) {
            FilePathList dropped = LoadDroppedFiles();
            if (dropped.count > 0) {
                std::string path = dropped.paths[0];
                if (!fs::is_directory(path)) path = fs::path(path).parent_path().string();
                // Dropping a cam_* folder selects its parent recording.
                if (fs::path(path).filename().string().rfind("cam_", 0) == 0) path = fs::path(path).parent_path().string();
                std::snprintf(s.recordingDir, sizeof s.recordingDir, "%s", path.c_str());
                RefreshCameras(s);
            }
            UnloadDroppedFiles(dropped);
        }
        if (s.job && s.job->finished && !s.hasData && s.status.rfind("Decoding", 0) == 0) {
            s.hasData = s.job->ok;
            s.status = s.job->ok ? s.job->result.message : "Error: " + s.job->error;
            s.frameIndex = s.hasData && !s.job->result.markerFrames.empty() ? s.job->result.markerFrames.front() : 0;
            s.preview.frame = -1;
        }

        BeginDrawing();
        ClearBackground(Color{24, 26, 30, 255});
        rlImGuiBegin();
        const ImGuiID dockspace = ImGui::GetID("MainDock");
        if (!layoutBuilt) {
            if (ImGui::DockBuilderGetNode(dockspace) == nullptr || ImGui::DockBuilderGetNode(dockspace)->IsLeafNode())
                BuildDefaultLayout(dockspace);
            layoutBuilt = true;
        }
        ImGui::DockSpaceOverViewport(dockspace, nullptr, ImGuiDockNodeFlags_PassthruCentralNode);
        DrawRecordingPanel(s);
        DrawResultsPanel(s);
        DrawFramePanel(s);
        rlImGuiEnd();
        EndDrawing();

        if (!screenshotPath.empty()) {
            if (s.hasData && framesSinceResult < 0) framesSinceResult = 0;
            if (framesSinceResult >= 0 && ++framesSinceResult == 20) {
                TakeScreenshot(screenshotPath.c_str());
                break;
            }
            if (s.job && s.job->finished && !s.job->ok) break;
        }
    }

    s.job.reset();
    if (s.preview.texture.id != 0) UnloadTexture(s.preview.texture);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}

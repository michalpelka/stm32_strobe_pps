#include "frame_set.hpp"

#include <algorithm>
#include <filesystem>

namespace fs = std::filesystem;

static bool ParseTimestamp(const std::string& stem, int64_t& ns) {
    // "<prefix>_<digits>"
    const auto pos = stem.rfind('_');
    if (pos == std::string::npos || pos + 1 >= stem.size()) return false;
    const std::string digits = stem.substr(pos + 1);
    if (!std::all_of(digits.begin(), digits.end(), ::isdigit)) return false;
    try { ns = std::stoll(digits); } catch (...) { return false; }
    return true;
}

bool LoadFrameSet(const std::string& camDir, FrameSet& out, std::string& error) {
    out = {};
    out.directory = camDir;
    std::error_code ec;
    if (!fs::is_directory(camDir, ec)) { error = "Not a directory: " + camDir; return false; }

    for (const auto& entry : fs::directory_iterator(camDir, ec)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext != ".jpg" && ext != ".jpeg") continue;
        FrameFile f;
        if (!ParseTimestamp(entry.path().stem().string(), f.timestampNs)) continue;
        f.path = entry.path().string();
        out.frames.push_back(std::move(f));
    }
    std::sort(out.frames.begin(), out.frames.end(),
              [](const FrameFile& a, const FrameFile& b) { return a.timestampNs < b.timestampNs; });
    if (out.frames.empty()) { error = "No *_<timestamp_ns>.jpg files in " + camDir; return false; }
    return true;
}

std::vector<std::string> ListCameraDirs(const std::string& recordingDir) {
    std::vector<std::string> dirs;
    std::error_code ec;
    if (!fs::is_directory(recordingDir, ec)) return dirs;
    for (const auto& entry : fs::directory_iterator(recordingDir, ec))
        if (entry.is_directory() && entry.path().filename().string().rfind("cam_", 0) == 0)
            dirs.push_back(entry.path().string());
    std::sort(dirs.begin(), dirs.end());
    return dirs;
}

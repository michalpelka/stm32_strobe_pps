#pragma once
// Discovery of extracted Insta360 frames: <dir>/cam_front/front_<ns>.jpg, <dir>/cam_back/back_<ns>.jpg
#include <cstdint>
#include <string>
#include <vector>

struct FrameFile {
    int64_t     timestampNs = 0;  // camera timestamp encoded in the file name
    std::string path;
};

struct FrameSet {
    std::string            directory;   // e.g. .../VID_..._021/cam_front
    std::vector<FrameFile> frames;      // sorted by timestamp
};

// Lists "<camDir>/*_<ns>.jpg" sorted by timestamp. Returns false and fills `error` on failure.
bool LoadFrameSet(const std::string& camDir, FrameSet& out, std::string& error);

// Subdirectories of `recordingDir` that look like camera folders (cam_*).
std::vector<std::string> ListCameraDirs(const std::string& recordingDir);

#pragma once
#include <cstdint>
#include <string>
#include <vector>

struct ImageBuffer {
    int width = 0, height = 0, channels = 0;
    std::vector<uint8_t> pixels;  // row-major, `channels` bytes per pixel
};

// Decodes a JPEG/PNG file. `channels` = 1 (grey) or 3 (RGB). Thread-safe.
bool LoadImageFile(const std::string& path, int channels, ImageBuffer& out, std::string& error);

// Box-downscales by an integer factor (>= 1).
ImageBuffer Downscale(const ImageBuffer& in, int factor);

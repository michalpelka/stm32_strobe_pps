// Private, static copy of stb_image (raylib ships the header but builds it without JPEG support
// and with non-thread-safe error reporting).
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "external/stb_image.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#include "image_io.hpp"

bool LoadImageFile(const std::string& path, int channels, ImageBuffer& out, std::string& error) {
    int w = 0, h = 0, n = 0;
    unsigned char* data = stbi_load(path.c_str(), &w, &h, &n, channels);
    if (!data) {
        const char* why = stbi_failure_reason();
        error = "Cannot decode " + path + (why ? std::string(": ") + why : std::string());
        return false;
    }
    out.width = w;
    out.height = h;
    out.channels = channels;
    out.pixels.assign(data, data + static_cast<size_t>(w) * h * channels);
    stbi_image_free(data);
    return true;
}

ImageBuffer Downscale(const ImageBuffer& in, int factor) {
    if (factor <= 1) return in;
    ImageBuffer out;
    out.width = in.width / factor;
    out.height = in.height / factor;
    out.channels = in.channels;
    out.pixels.resize(static_cast<size_t>(out.width) * out.height * out.channels);
    const int c = in.channels;
    const int area = factor * factor;
    for (int y = 0; y < out.height; ++y)
        for (int x = 0; x < out.width; ++x)
            for (int k = 0; k < c; ++k) {
                int sum = 0;
                for (int dy = 0; dy < factor; ++dy) {
                    const uint8_t* row = &in.pixels[(static_cast<size_t>(y * factor + dy) * in.width + x * factor) * c];
                    for (int dx = 0; dx < factor; ++dx) sum += row[dx * c + k];
                }
                out.pixels[(static_cast<size_t>(y) * out.width + x) * c + k] = static_cast<uint8_t>(sum / area);
            }
    return out;
}

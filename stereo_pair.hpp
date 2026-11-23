#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

// StereoDepth is configured for RECTIFIED_LEFT alignment, HIGH_ACCURACY and
// left-right consistency checking. A positive disparity is its measured
// horizontal correspondence, not a separately detected corner.
//
// One disparity frame as it arrives from the device:
//   whole-pixel mode: 1 byte per pixel, value = disparity in pixels (0..95)
//   sub-pixel mode:   2 bytes per pixel, little-endian, value = disparity * scale
//                     (scale 8 with the default 3 fractional bits, so 0..760)
// 0 always means "no measurement". With a 7.5 cm baseline and f = 421 px one
// whole pixel is already 32 m, so whole-pixel mode cannot measure anything
// farther than that; sub-pixel mode resolves 1/8 px.
struct DisparityFormat {
    bool subpixel = false;
    double scale = 1;       // raw units per pixel
    uint32_t max_raw = 255; // largest raw value this mode can produce
    size_t bytes_per_pixel() const { return subpixel ? 2 : 1; }
};
inline bool disparity_frame_ok(const DisparityFormat &format, size_t bytes, int width, int height) {
    return width > 0 && height > 0 &&
           bytes == size_t(width) * size_t(height) * format.bytes_per_pixel();
}
// The sub-pixel scale is taken from the device library (largest disparity with
// sub-pixel on, divided by the largest with it off) and must be the documented
// power of two. Any other answer means this library version scales the frame
// differently (2.29 and later can, when extra filters are enabled); the caller
// then stays in whole-pixel mode instead of guessing.
inline bool subpixel_scale_usable(double whole_max, double fine_max, int fractional_bits,
                                  DisparityFormat &format) {
    if (!std::isfinite(whole_max) || !std::isfinite(fine_max) || whole_max < 1 ||
        fractional_bits < 1 || fractional_bits > 5)
        return false;
    const double scale = fine_max / whole_max, expected = double(1 << fractional_bits);
    if (std::abs(scale - expected) > 1e-6 || fine_max > 65535)
        return false;
    format.subpixel = true;
    format.scale = expected;
    format.max_raw = uint32_t(std::lround(fine_max));
    return true;
}
enum class DisparityRead { None, Measured, OutOfRange };
// Disparity in pixels at one image position. OutOfRange (a value the mode
// cannot produce) is treated by the caller as "no measurement" and counted: it
// would mean the frame is not in the format we were told.
inline DisparityRead read_disparity(const DisparityFormat &format, const uint8_t *data, int width,
                                    int height, int col, int row, double &pixels) {
    pixels = 0;
    if (!data || col < 0 || row < 0 || col >= width || row >= height)
        return DisparityRead::None;
    const size_t i = size_t(row) * size_t(width) + size_t(col);
    const uint32_t raw = format.subpixel
        ? uint32_t(data[2 * i]) | (uint32_t(data[2 * i + 1]) << 8)
        : uint32_t(data[i]);
    if (raw == 0)
        return DisparityRead::None;
    if (raw > format.max_raw)
        return DisparityRead::OutOfRange;
    pixels = raw / format.scale;
    return DisparityRead::Measured;
}
inline bool dense_stereo_right(double left_x, double left_y, double disparity,
                               int width, int height, double &right_x) {
    if (!std::isfinite(left_x) || !std::isfinite(left_y) || !std::isfinite(disparity) ||
        width <= 0 || height <= 0 || left_x < 0 || left_x >= width ||
        left_y < 0 || left_y >= height || disparity <= 0) return false;
    const double candidate = left_x-disparity;
    if (!std::isfinite(candidate) || candidate < 0 || candidate >= width || candidate >= left_x)
        return false;
    right_x = candidate;
    return true;
}

// Keep the existing pixel tolerances. Dense disparity alone does not ensure
// that the selected sparse corners have a positive, finite stereo depth.
inline bool stereo_pair_error(double left_x, double left_y, double disparity,
                              double right_x, double right_y, double &error) {
    if (!std::isfinite(left_x) || !std::isfinite(left_y) || !std::isfinite(disparity) ||
        !std::isfinite(right_x) || !std::isfinite(right_y) || disparity <= 0 ||
        right_x >= left_x)
        return false;
    const double dx = left_x - disparity - right_x, dy = left_y - right_y;
    error = dx * dx + dy * dy;
    return std::abs(dy) <= 1 && std::abs(dx) <= 2 && std::isfinite(error);
}

// A corner becomes a stereo observation only with a measured disparity of at
// least min_disparity_px whose right position is inside the image. Every other
// tracked corner is still sent as a left-only corner (see select_left_only).
inline bool stereo_observation(double left_x, double left_y, double disparity_px,
                               double min_disparity_px, int width, int height, double &right_x) {
    return std::isfinite(disparity_px) && std::isfinite(min_disparity_px) &&
           min_disparity_px > 0 && disparity_px >= min_disparity_px &&
           dense_stereo_right(left_x, left_y, disparity_px, width, height, right_x);
}
// Which corners WITH depth go into a packet when there are more than `limit`:
// the lowest ids, i.e. the longest-tracked ones, so the chosen set changes only
// when a chosen corner is lost. Returned sorted; all of them if they fit.
inline std::vector<uint32_t> select_with_depth(std::vector<uint32_t> ids, size_t limit) {
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    if (ids.size() > limit)
        ids.resize(limit);
    return ids;
}
// Which left-only corners go into a packet that already holds `with_depth`
// stereo corners: at most `limit` of them and never more than the packet
// capacity. Lowest ids first: an id belongs to one corner for as long as the
// camera tracks it, so a chosen corner normally stays chosen and VINS sees one
// unbroken track instead of a different subset every frame.
inline std::vector<uint32_t> select_left_only(std::vector<uint32_t> ids, size_t with_depth,
                                              size_t limit, size_t capacity) {
    const size_t room = with_depth >= capacity ? 0 : capacity - with_depth;
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    if (ids.size() > std::min(limit, room))
        ids.resize(std::min(limit, room));
    return ids;
}

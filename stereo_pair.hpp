#pragma once
#include <cmath>

// StereoDepth is configured for RECTIFIED_LEFT alignment, integer disparity,
// HIGH_ACCURACY and left-right consistency checking. A positive disparity is
// its measured horizontal correspondence, not a separately detected corner.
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

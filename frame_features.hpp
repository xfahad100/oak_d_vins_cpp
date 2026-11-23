#pragma once
// Turns one synchronized frame (tracked left corners + the disparity image)
// into the feature packet sent to VINS. Kept apart from the camera code so it
// can be tested without a camera (tests/test_frame_features.cpp).
#include "navbridge/wire.hpp"
#include "stereo_pair.hpp"
#include <map>

struct Corner {
    uint32_t id;
    double x, y; // pixels in the rectified left image
};
struct FrameGeometry {
    int width = 640, height = 400;
    double f = 0, cx = 0, cy = 0, baseline = 0; // rectified focal length and centre (px), baseline (m)
};
struct FrameOptions {
    double min_disparity_px = 0.5; // below this a corner is too far for a stereo observation
    size_t left_only_max = 40;     // corners without depth added per frame; 0 = none (previous behaviour)
};
using TrackMap = std::map<uint32_t, std::array<double, 2>>; // id -> normalized x,y
struct FrameResult {
    navbridge::Features features; // stats.stereo and stats.disparity are filled in here
    TrackMap left, right;         // this frame's positions, for the next frame's velocities
    uint32_t survived = 0;        // corners that were also in the previous frame
    uint32_t left_only = 0;       // corners sent without depth
    uint32_t disparity_range = 0; // disparity values the configured format cannot produce
};

inline FrameResult build_features(const std::vector<Corner> &corners, const uint8_t *disparity,
                                  const DisparityFormat &format, const FrameGeometry &g,
                                  const FrameOptions &options, const TrackMap &previous_left,
                                  const TrackMap &previous_right, bool velocities, double dt) {
    using navbridge::Feature;
    FrameResult out;
    std::map<uint32_t, Feature> left_only;
    // Right correspondences come from LR-checked dense stereo. A second
    // independently detected corner is not required. A corner without a usable
    // disparity (too far, no match, occluded) is still sent, as a left-only
    // corner: VINS keeps tracking it in the left image.
    for (const auto &a : corners) {
        const double x = a.x, y = a.y;
        if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x >= g.width ||
            y >= g.height)
            continue;
        const int col = std::min(g.width - 1, int(std::round(x))),
                  row = std::min(g.height - 1, int(std::round(y)));
        double disp = 0;
        const auto measured = read_disparity(format, disparity, g.width, g.height, col, row, disp);
        if (measured == DisparityRead::OutOfRange)
            ++out.disparity_range;
        const std::array<double, 2> normalized{{(x - g.cx) / g.f, (y - g.cy) / g.f}};
        if (!out.left.emplace(a.id, normalized).second)
            continue; // the same id twice in one frame: keep the first (a repeat would void the packet)
        const auto before = previous_left.find(a.id);
        if (before != previous_left.end())
            ++out.survived;
        Feature fp;
        fp.id = a.id;
        fp.left = {{normalized[0], normalized[1], x, y, 0, 0}};
        if (velocities && before != previous_left.end()) {
            fp.left[4] = (normalized[0] - before->second[0]) / dt;
            fp.left[5] = (normalized[1] - before->second[1]) / dt;
        }
        if (measured == DisparityRead::Measured)
            ++out.features.stats.disparity;
        double right_x = 0;
        if (measured != DisparityRead::Measured ||
            !stereo_observation(x, y, disp, options.min_disparity_px, g.width, g.height, right_x)) {
            left_only.emplace(a.id, fp);
            continue;
        }
        if (out.features.points.size() >= navbridge::max_features)
            continue;
        fp.depth = g.f * g.baseline / disp;
        fp.right = {{(right_x - g.cx) / g.f, (y - g.cy) / g.f, right_x, y, 0, 0}};
        const auto right_before = previous_right.find(a.id);
        if (velocities && right_before != previous_right.end()) {
            fp.right[4] = (fp.right[0] - right_before->second[0]) / dt;
            fp.right[5] = (fp.right[1] - right_before->second[1]) / dt;
        }
        out.right[a.id] = {{fp.right[0], fp.right[1]}};
        out.features.points.push_back(fp);
    }
    const uint32_t with_depth = uint32_t(out.features.points.size());
    std::vector<uint32_t> ids;
    ids.reserve(left_only.size());
    for (const auto &kv : left_only)
        ids.push_back(kv.first);
    for (uint32_t id : select_left_only(ids, with_depth, options.left_only_max, navbridge::max_features))
        out.features.points.push_back(left_only[id]);
    out.left_only = uint32_t(out.features.points.size()) - with_depth;
    out.features.stats.stereo = with_depth; // corners that carry a right observation
    return out;
}

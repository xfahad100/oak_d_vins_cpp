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
    // Most corners sent per frame, depth and left-only together. VINS solve time grows with this
    // number (Pi 4, 23 Nov bench: about 15 ms + 0.34 ms per corner), and it has 50 ms per frame.
    size_t max_sent = 50;          // 120 = no cap beyond the packet capacity (previous behaviour)
    // Optional ways to keep corners that may not belong to the still world out of the packet
    // (grass blown by the propellers right in front of the vehicle, the vehicle's own guard or
    // legs, the black strip that rectification leaves at the edge of the picture). All are off by
    // default. Ignored corners are still tracked and still count in "tracked" and "survival";
    // they are only not sent.
    double ignore_nearer_m = 0;    // do not send corners whose stereo depth is below this; 0 = off
    int ignore_bottom_px = 0;      // do not send corners in this many image rows at the bottom; 0 = off
    int ignore_border_px = 0;      // do not send corners within this many pixels of any edge; 0 = off
};
using TrackMap = std::map<uint32_t, std::array<double, 2>>; // id -> normalized x,y
// Corners this close to an edge of the picture are counted in depth_edge (a report only).
constexpr int edge_report_px = 16;
// True when (x, y) lies within `margin` pixels of the left, right, top or bottom edge.
inline bool near_picture_edge(double x, double y, int margin, int width, int height) {
    return margin > 0 && (x < double(margin) || y < double(margin) || x >= double(width - margin) ||
                          y >= double(height - margin));
}
struct FrameResult {
    navbridge::Features features; // stats.stereo and stats.disparity are filled in here
    TrackMap left, right;         // this frame's positions, for the next frame's velocities
    uint32_t survived = 0;        // corners that were also in the previous frame
    uint32_t left_only = 0;       // corners sent without depth
    uint32_t disparity_range = 0; // disparity values the configured format cannot produce
    uint32_t capped = 0;          // corners with depth left out because of max_sent
    uint32_t ignored_near = 0;    // corners left out by ignore_nearer_m
    uint32_t ignored_bottom = 0;  // corners left out by ignore_bottom_px
    uint32_t ignored_border = 0;  // corners left out by ignore_border_px
    // What the scene offered this frame, before the cap and the ignore rules: every corner
    // with a usable stereo observation.
    uint32_t depth_corners = 0;   // how many
    double depth_min_m = 0, depth_median_m = 0; // 0 when there are none
    double depth_min_x = 0, depth_min_y = 0;    // where in the picture the nearest one is (pixels); 0 when none
    uint32_t depth_edge = 0;      // of them, within edge_report_px of an edge of the picture
    // What was sent: the nearest corner with depth in the packet, after the rules and the cap.
    double sent_depth_min_m = 0;  // 0 when no corner with depth was sent
    uint32_t depth_nearer_3m = 0; // of them, nearer than 3 m
    uint32_t depth_below_2px = 0; // of them, with less than 2 px disparity (beyond about 16 m)
};

inline FrameResult build_features(const std::vector<Corner> &corners, const uint8_t *disparity,
                                  const DisparityFormat &format, const FrameGeometry &g,
                                  const FrameOptions &options, const TrackMap &previous_left,
                                  const TrackMap &previous_right, bool velocities, double dt) {
    using navbridge::Feature;
    FrameResult out;
    std::map<uint32_t, Feature> left_only;
    std::vector<Feature> with_depth_all; // every corner with a stereo observation that may be sent, in camera order
    std::vector<double> depths;          // depth of every corner with a stereo observation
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
        const bool in_bottom = options.ignore_bottom_px > 0 && y >= double(g.height - options.ignore_bottom_px);
        // A corner caught by both rules is counted once, as bottom.
        const bool in_border = !in_bottom && near_picture_edge(x, y, options.ignore_border_px, g.width, g.height);
        double right_x = 0;
        if (measured != DisparityRead::Measured ||
            !stereo_observation(x, y, disp, options.min_disparity_px, g.width, g.height, right_x)) {
            if (in_bottom)
                ++out.ignored_bottom;
            else if (in_border)
                ++out.ignored_border;
            else
                left_only.emplace(a.id, fp);
            continue;
        }
        fp.depth = g.f * g.baseline / disp;
        if (depths.empty() || fp.depth < out.depth_min_m) {
            out.depth_min_m = fp.depth;
            out.depth_min_x = x;
            out.depth_min_y = y;
        }
        depths.push_back(fp.depth);
        if (near_picture_edge(x, y, edge_report_px, g.width, g.height))
            ++out.depth_edge;
        if (fp.depth < 3.0)
            ++out.depth_nearer_3m;
        if (disp < 2.0)
            ++out.depth_below_2px;
        if (in_bottom) {
            ++out.ignored_bottom;
            continue;
        }
        if (in_border) {
            ++out.ignored_border;
            continue;
        }
        if (options.ignore_nearer_m > 0 && fp.depth < options.ignore_nearer_m) {
            ++out.ignored_near;
            continue;
        }
        fp.right = {{(right_x - g.cx) / g.f, (y - g.cy) / g.f, right_x, y, 0, 0}};
        const auto right_before = previous_right.find(a.id);
        if (velocities && right_before != previous_right.end()) {
            fp.right[4] = (fp.right[0] - right_before->second[0]) / dt;
            fp.right[5] = (fp.right[1] - right_before->second[1]) / dt;
        }
        with_depth_all.push_back(fp);
    }
    out.depth_corners = uint32_t(depths.size());
    if (!depths.empty()) {
        std::sort(depths.begin(), depths.end());
        out.depth_min_m = depths.front();
        out.depth_median_m = depths[depths.size() / 2];
    }
    // The cap on the whole packet. Corners with depth have priority; if even they exceed
    // the cap, the longest-tracked ones are kept (in their original order). Whatever room is
    // left goes to left-only corners.
    const size_t capacity = std::min(options.max_sent, navbridge::max_features);
    if (with_depth_all.size() > capacity) {
        std::vector<uint32_t> ids;
        ids.reserve(with_depth_all.size());
        for (const auto &fp : with_depth_all)
            ids.push_back(fp.id);
        const auto keep = select_with_depth(ids, capacity);
        for (const auto &fp : with_depth_all)
            if (std::binary_search(keep.begin(), keep.end(), fp.id))
                out.features.points.push_back(fp);
        out.capped = uint32_t(with_depth_all.size() - out.features.points.size());
    } else {
        out.features.points = std::move(with_depth_all);
    }
    for (const auto &fp : out.features.points)
        out.right[fp.id] = {{fp.right[0], fp.right[1]}};
    const uint32_t with_depth = uint32_t(out.features.points.size());
    for (const auto &fp : out.features.points)
        if (out.sent_depth_min_m == 0 || fp.depth < out.sent_depth_min_m)
            out.sent_depth_min_m = fp.depth;
    std::vector<uint32_t> ids;
    ids.reserve(left_only.size());
    for (const auto &kv : left_only)
        ids.push_back(kv.first);
    for (uint32_t id : select_left_only(ids, with_depth, options.left_only_max, capacity))
        out.features.points.push_back(left_only[id]);
    out.left_only = uint32_t(out.features.points.size()) - with_depth;
    out.features.stats.stereo = with_depth; // corners that carry a right observation
    return out;
}

// The per-frame corner logic of the tracker, without a camera.
#include "../frame_features.hpp"
#include <algorithm>
#include <cassert>
#include <iostream>
#include <random>
using namespace navbridge;

static const double F = 421.34, CX = 325.2, CY = 189.7, B = 0.07529;
static FrameGeometry geometry() {
    FrameGeometry g;
    g.f = F;
    g.cx = CX;
    g.cy = CY;
    g.baseline = B;
    return g;
}
static Header header() {
    Header h;
    h.kind = Kind::Features;
    h.session = 1;
    h.sequence = 1;
    h.sensor_ns = 100;
    h.capture_ns = 1000;
    h.sent_ns = 1001;
    h.flags = CameraOK | ImuOK | ClockOK;
    return h;
}
// The receiver's own check: the packet must decode with the shared wire.hpp.
static bool receiver_accepts(Features f, uint32_t tracked, std::string &why) {
    f.stats.tracked = tracked;
    const auto bytes = encode(header(), f);
    Packet p;
    return decode(bytes.data(), bytes.size(), p, why);
}
// The loop of feature_tracker.cpp exactly as it was before this change
// (whole-pixel disparity, corners without disparity dropped).
struct Old {
    Features features;
    TrackMap left, right;
    uint32_t survived = 0;
};
static Old old_loop(const std::vector<Corner> &l, const std::vector<uint8_t> &disparity, TrackMap previous_left,
                    TrackMap previous_right, bool velocities, double dt) {
    Old o;
    const double f = F, cx = CX, cy = CY, baseline = B;
    for (const auto &a : l) {
        const double x = a.x, y = a.y;
        if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x >= 640 || y >= 400)
            continue;
        const int col = std::min(639, int(std::round(x))), row = std::min(399, int(std::round(y)));
        const double disp = disparity[row * 640 + col];
        const std::array<double, 2> normalized{{(x - cx) / f, (y - cy) / f}};
        o.left[a.id] = normalized;
        if (previous_left.count(a.id))
            ++o.survived;
        if (disp <= 0)
            continue;
        ++o.features.stats.disparity;
        double right_x = 0;
        if (!dense_stereo_right(x, y, disp, 640, 400, right_x) || o.features.points.size() >= max_features)
            continue;
        Feature fp;
        fp.id = a.id;
        fp.depth = f * baseline / disp;
        fp.left = {{normalized[0], normalized[1], x, y, 0, 0}};
        fp.right = {{(right_x - cx) / f, (y - cy) / f, right_x, y, 0, 0}};
        if (velocities && previous_left.count(a.id)) {
            fp.left[4] = (normalized[0] - previous_left[a.id][0]) / dt;
            fp.left[5] = (normalized[1] - previous_left[a.id][1]) / dt;
        }
        if (velocities && previous_right.count(a.id)) {
            fp.right[4] = (fp.right[0] - previous_right[a.id][0]) / dt;
            fp.right[5] = (fp.right[1] - previous_right[a.id][1]) / dt;
        }
        o.right[a.id] = {{fp.right[0], fp.right[1]}};
        o.features.points.push_back(fp);
    }
    o.features.stats.stereo = uint32_t(o.features.points.size());
    return o;
}
static void put16(std::vector<uint8_t> &frame, int col, int row, uint32_t raw) {
    frame[2 * (size_t(row) * 640 + col)] = uint8_t(raw & 255);
    frame[2 * (size_t(row) * 640 + col) + 1] = uint8_t(raw >> 8);
}

int main() {
    const auto g = geometry();
    std::string why;

    // === 1. Both options off: byte-for-byte what the tracker sent before =====================
    {
        std::mt19937 rng(20261123);
        std::uniform_real_distribution<double> ux(-5, 645), uy(-5, 405);
        std::uniform_int_distribution<int> ud(0, 12), uid(1, 150);
        DisparityFormat whole;
        FrameOptions off;
        off.left_only_max = 0;
        off.max_sent = 120;
        size_t frames = 0, points = 0;
        TrackMap pl, pr;
        for (int frame = 0; frame < 400; ++frame) {
            std::vector<uint8_t> disp(640 * 400);
            for (auto &d : disp)
                d = uint8_t(ud(rng) < 6 ? 0 : ud(rng) * 7); // about half the image has no disparity
            std::vector<Corner> corners;
            std::set<uint32_t> used;
            const int n = frame % 7 == 0 ? 140 : 70; // some frames exceed the 120 capacity
            while (int(corners.size()) < n) {
                const uint32_t id = uint32_t(uid(rng));
                if (used.insert(id).second)
                    corners.push_back({id, ux(rng), uy(rng)});
            }
            const bool velocities = frame % 11 != 0;
            const auto was = old_loop(corners, disp, pl, pr, velocities, 0.05);
            const auto now = build_features(corners, disp.data(), whole, g, off, pl, pr, velocities, 0.05);
            assert(now.left_only == 0 && now.disparity_range == 0 && now.survived == was.survived && now.capped == 0);
            assert(now.ignored_near == 0 && now.ignored_bottom == 0);
            assert(now.left == was.left && now.right == was.right);
            Features a = was.features, b = now.features;
            a.stats.tracked = b.stats.tracked = uint32_t(corners.size());
            assert(encode(header(), a) == encode(header(), b));
            assert(receiver_accepts(now.features, uint32_t(corners.size()), why));
            pl = now.left;
            pr = now.right;
            ++frames;
            points += now.features.points.size();
        }
        assert(frames == 400 && points > 5000);
    }

    // === 2. A scene like the 22 Nov flight: near ground gone, everything far =================
    {
        DisparityFormat whole, fine;
        assert(subpixel_scale_usable(95, 760, 3, fine));
        std::vector<uint8_t> d8(640 * 400, 0), d16(640 * 400 * 2, 0);
        std::vector<Corner> corners;
        // 20 corners at 40-60 m (0.53-0.79 px): whole-pixel mode reports 0 or 1, sub-pixel measures them
        for (int i = 0; i < 20; ++i) {
            const int col = 40 + 28 * i, row = 150 + (i % 5) * 20;
            const double metres = 40 + i, px = F * B / metres;
            corners.push_back({uint32_t(100 + i), double(col), double(row)});
            put16(d16, col, row, uint32_t(std::lround(px * 8)));
            d8[row * 640 + col] = 0; // whole-pixel matcher finds nothing below 1 px
        }
        // 25 corners beyond 100 m (sky line, far trees): below the 0.5 px threshold in any mode
        for (int i = 0; i < 25; ++i) {
            const int col = 30 + 23 * i, row = 60 + (i % 4) * 15;
            corners.push_back({uint32_t(200 + i), double(col), double(row)});
            put16(d16, col, row, i % 2 ? 2 : 0); // 0.25 px or nothing
        }
        // 3 corners on a near object at 2 m (15.9 px)
        for (int i = 0; i < 3; ++i) {
            const int col = 300 + 40 * i, row = 380;
            corners.push_back({uint32_t(300 + i), double(col), double(row)});
            put16(d16, col, row, uint32_t(std::lround(F * B / 2.0 * 8)));
            d8[row * 640 + col] = 16;
        }
        const uint32_t tracked = uint32_t(corners.size()); // 48

        FrameOptions off, on;
        off.left_only_max = 0;
        off.max_sent = on.max_sent = 120;
        on.left_only_max = 60; // room for every corner of this scene
        // before: 3 corners reach VINS; its limit is min_stereo = 10 -> not healthy, as in the flight
        auto r = build_features(corners, d8.data(), whole, g, off, {}, {}, false, 0);
        assert(r.features.points.size() == 3 && r.features.stats.stereo == 3 && r.left_only == 0);
        // sub-pixel only: the 40-60 m corners become stereo observations
        r = build_features(corners, d16.data(), fine, g, off, {}, {}, false, 0);
        assert(r.features.stats.stereo == 23 && r.features.points.size() == 23 && r.left_only == 0);
        for (const auto &p : r.features.points)
            assert(p.depth > 1.9 && p.depth < 64 && // 1/8 px steps: 59 m reads as 0.5 px = 63.4 m
                    p.right[2] < p.left[2] && p.right[3] == p.left[3]);
        assert(receiver_accepts(r.features, tracked, why));
        // left-only only (whole-pixel): all 48 corners reach VINS, 3 of them with depth
        r = build_features(corners, d8.data(), whole, g, on, {}, {}, false, 0);
        assert(r.features.points.size() == 48 && r.features.stats.stereo == 3 && r.left_only == 45);
        assert(receiver_accepts(r.features, tracked, why));
        // both: 23 with depth, 25 without
        r = build_features(corners, d16.data(), fine, g, on, {}, {}, false, 0);
        assert(r.features.points.size() == 48 && r.features.stats.stereo == 23 && r.left_only == 25);
        assert(r.features.stats.disparity == 23 + 12); // 12 of the far corners had a 0.25 px value
        assert(receiver_accepts(r.features, tracked, why));
        // stereo corners come first, then left-only ones in ascending id order
        for (size_t i = 0; i < r.features.points.size(); ++i) {
            assert(has_right(r.features.points[i]) == (i < 23));
            if (i > 23)
                assert(r.features.points[i].id > r.features.points[i - 1].id);
        }
        for (size_t i = 23; i < 48; ++i) {
            const auto &p = r.features.points[i];
            assert(p.depth == 0 && p.id >= 200 && p.id < 225);
            for (double x : p.right)
                assert(x == 0);
            assert(p.left[2] > 0 && p.left[3] > 0);
        }
        // a higher threshold moves corners from stereo to left-only, nothing is lost
        FrameOptions strict = on;
        strict.min_disparity_px = 1.0;
        r = build_features(corners, d16.data(), fine, g, strict, {}, {}, false, 0);
        assert(r.features.stats.stereo == 3 && r.features.points.size() == 48 && r.left_only == 45);
        // the shipped defaults: 0.5 px threshold, at most 40 left-only corners, at most 50 in total
        assert(FrameOptions().min_disparity_px == 0.5 && FrameOptions().left_only_max == 40 &&
               FrameOptions().max_sent == 50);
        r = build_features(corners, d8.data(), whole, g, FrameOptions(), {}, {}, false, 0);
        assert(r.features.stats.stereo == 3 && r.left_only == 40 && r.features.points.size() == 43);
        assert(receiver_accepts(r.features, tracked, why));
        r = build_features(corners, d16.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.features.stats.stereo == 23 && r.left_only == 25 && r.features.points.size() == 48 && r.capped == 0);
    }

    // === 3. A track that loses and regains its disparity is one unbroken track ================
    {
        DisparityFormat fine;
        assert(subpixel_scale_usable(95, 760, 3, fine));
        FrameOptions on;
        TrackMap pl, pr;
        const double dt = 0.05;
        const uint32_t raws[] = {80, 80, 0, 0, 80, 80}; // 10 px, then two frames without a match
        for (int frame = 0; frame < 6; ++frame) {
            std::vector<uint8_t> d16(640 * 400 * 2, 0);
            const double x = 300 + 2 * frame, y = 200;
            put16(d16, int(x), int(y), raws[frame]);
            const auto r = build_features({{7, x, y}}, d16.data(), fine, g, on, pl, pr, frame > 0, dt);
            assert(r.features.points.size() == 1 && r.features.points[0].id == 7); // sent every frame
            const auto &p = r.features.points[0];
            assert(has_right(p) == (raws[frame] != 0));
            assert(r.survived == (frame > 0 ? 1u : 0u));
            if (frame > 0) // left velocity is continuous across the dropout: 2 px per frame
                assert(std::abs(p.left[4] - (2 / F) / dt) < 1e-9 && p.left[5] == 0);
            if (frame == 4) // right observation is back, but there is no previous right position
                assert(has_right(p) && p.right[4] == 0 && p.right[5] == 0);
            if (frame == 5)
                assert(std::abs(p.right[4] - (2 / F) / dt) < 1e-9);
            assert(receiver_accepts(r.features, 1, why));
            pl = r.left;
            pr = r.right;
        }
    }

    // === 4. Limits ==========================================================================
    {
        DisparityFormat fine;
        assert(subpixel_scale_usable(95, 760, 3, fine));
        std::vector<uint8_t> d16(640 * 400 * 2, 0);
        std::vector<Corner> corners;
        for (int i = 0; i < 100; ++i) { // 100 corners with depth
            corners.push_back({uint32_t(1000 + i), 20.0 + 6 * i, 100});
            put16(d16, 20 + 6 * i, 100, 40);
        }
        for (int i = 0; i < 100; ++i) // 100 without, ids interleaved in the list
            corners.insert(corners.begin() + 2 * i, {uint32_t(i), 20.0 + 6 * i, 300});
        FrameOptions on;
        on.left_only_max = 60;
        on.max_sent = 120;
        auto r = build_features(corners, d16.data(), fine, g, on, {}, {}, false, 0);
        assert(r.features.stats.stereo == 100 && r.left_only == 20); // capacity 120: depth first
        assert(r.features.points.size() == 120 && receiver_accepts(r.features, 200, why));
        on.left_only_max = 10;
        r = build_features(corners, d16.data(), fine, g, on, {}, {}, false, 0);
        assert(r.left_only == 10 && r.features.points[100].id == 0 && r.features.points[109].id == 9);
        // a repeated id never reaches the packet (the receiver would reject the whole packet)
        r = build_features({{5, 100, 100}, {5, 200, 200}, {6, 300, 300}}, d16.data(), fine, g, FrameOptions(),
                           {}, {}, false, 0);
        assert(r.features.points.size() == 2 && receiver_accepts(r.features, 3, why));
        put16(d16, 400, 20, 80);
        put16(d16, 500, 20, 160); // the same for two corners that both have a depth: first one wins
        r = build_features({{5, 400, 20}, {5, 500, 20}, {6, 300, 300}}, d16.data(), fine, g, FrameOptions(),
                           {}, {}, false, 0);
        assert(r.features.points.size() == 2 && r.features.stats.stereo == 1);
        assert(r.features.points[0].id == 5 && r.features.points[0].left[2] == 400);
        assert(receiver_accepts(r.features, 3, why));
        // out-of-image and non-finite corners are skipped, as before
        r = build_features({{1, -1, 5}, {2, 640, 5}, {3, 5, 400}, {4, std::nan(""), 5}, {5, 639.4, 399.4}},
                           d16.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.features.points.size() == 1 && r.features.points[0].id == 5 && r.left.size() == 1);
        // a value the format cannot produce is not used as a depth, and it is counted
        put16(d16, 50, 50, 7600);
        r = build_features({{9, 50, 50}}, d16.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.disparity_range == 1 && r.features.stats.stereo == 0 && r.left_only == 1);
        // empty frame
        r = build_features({}, d16.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.features.points.empty() && receiver_accepts(r.features, 0, why));
    }
    // === 5. The cap on corners per frame (VINS load) ==========================================
    {
        DisparityFormat fine;
        assert(subpixel_scale_usable(95, 760, 3, fine));
        // The 23 Nov bench scene: about 90 corners with depth and 10 without.
        std::vector<uint8_t> d16(640 * 400 * 2, 0);
        std::vector<Corner> corners;
        std::mt19937 rng(7);
        std::vector<uint32_t> depth_ids, far_ids;
        for (int i = 0; i < 90; ++i)
            depth_ids.push_back(uint32_t(1000 + 3 * i));
        for (int i = 0; i < 10; ++i)
            far_ids.push_back(uint32_t(500 + i)); // older than every depth corner
        std::vector<std::pair<uint32_t, bool>> all;
        for (uint32_t id : depth_ids)
            all.push_back({id, true});
        for (uint32_t id : far_ids)
            all.push_back({id, false});
        std::shuffle(all.begin(), all.end(), rng); // the camera's order is not id order
        for (size_t i = 0; i < all.size(); ++i) {
            const int col = 20 + 6 * int(i), row = 40 + 3 * int(i);
            corners.push_back({all[i].first, double(col), double(row)});
            if (all[i].second)
                put16(d16, col, row, 80); // 10 px = 3.2 m
        }
        // default cap 50: the 50 longest-tracked depth corners, no room for left-only ones
        auto r = build_features(corners, d16.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.features.points.size() == 50 && r.features.stats.stereo == 50);
        assert(r.left_only == 0 && r.capped == 40 && r.features.stats.disparity == 90);
        std::set<uint32_t> sent;
        for (const auto &p : r.features.points) {
            assert(has_right(p) && p.id >= 1000 && p.id < 1000 + 3 * 50); // the 50 lowest depth ids
            sent.insert(p.id);
        }
        assert(sent.size() == 50 && r.right.size() == 50 && r.left.size() == 100);
        assert(receiver_accepts(r.features, 100, why));
        // kept in the camera's order (as before), not re-sorted
        size_t k = 0;
        for (const auto &c : corners)
            if (sent.count(c.id))
                assert(r.features.points[k++].id == c.id);
        // stable: the next frame, with one chosen corner lost and three new ones, keeps the other 49
        auto next = corners;
        next.erase(std::find_if(next.begin(), next.end(), [](const Corner &c) { return c.id == 1030; }));
        for (int i = 0; i < 3; ++i) {
            next.push_back({uint32_t(5000 + i), 600.0 + 10 * i, 380});
            put16(d16, 600 + 10 * i, 380, 80);
        }
        auto r2 = build_features(next, d16.data(), fine, g, FrameOptions(), r.left, r.right, true, 0.05);
        std::set<uint32_t> sent2;
        for (const auto &p : r2.features.points)
            sent2.insert(p.id);
        size_t common = 0;
        for (uint32_t id : sent)
            common += sent2.count(id);
        assert(r2.features.points.size() == 50 && common == 49 && sent2.count(1150) && !sent2.count(5000));
        // a cap above the depth count leaves room for left-only corners, up to the cap
        FrameOptions o;
        o.max_sent = 95;
        r = build_features(corners, d16.data(), fine, g, o, {}, {}, false, 0);
        assert(r.features.stats.stereo == 90 && r.left_only == 5 && r.features.points.size() == 95 && r.capped == 0);
        o.max_sent = 120;
        r = build_features(corners, d16.data(), fine, g, o, {}, {}, false, 0);
        assert(r.features.stats.stereo == 90 && r.left_only == 10 && r.features.points.size() == 100);
        o.max_sent = 500; // never beyond the packet capacity
        r = build_features(corners, d16.data(), fine, g, o, {}, {}, false, 0);
        assert(r.features.points.size() == 100);
        {
            std::vector<uint8_t> big(640 * 400 * 2, 0);
            std::vector<Corner> many; // 130 depth corners: more than a packet can hold
            for (int i = 0; i < 130; ++i) {
                many.push_back({uint32_t(i), 10.0 + 4 * i, 100.0 + (i % 3) * 50});
                put16(big, 10 + 4 * i, 100 + (i % 3) * 50, 80);
            }
            o.max_sent = 500;
            const auto x = build_features(many, big.data(), fine, g, o, {}, {}, false, 0);
            assert(x.features.points.size() == 120 && x.capped == 10 && receiver_accepts(x.features, 130, why));
        }
        o.max_sent = 20;
        r = build_features(corners, d16.data(), fine, g, o, {}, {}, false, 0);
        assert(r.features.points.size() == 20 && r.features.stats.stereo == 20 && r.capped == 70);
        assert(receiver_accepts(r.features, 100, why));
        // a far scene under the cap: few depth corners, left-only ones fill up to left_only_max
        std::vector<uint8_t> empty(640 * 400 * 2, 0);
        r = build_features(corners, empty.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.features.stats.stereo == 0 && r.left_only == 40 && r.features.points.size() == 40);
        o = FrameOptions();
        o.left_only_max = 120;
        r = build_features(corners, empty.data(), fine, g, o, {}, {}, false, 0);
        assert(r.left_only == 50 && r.features.points.size() == 50); // the cap still holds
        // over many random frames the packet never exceeds the cap and always decodes
        std::uniform_int_distribution<int> un(0, 119), ud(0, 3);
        for (int frame = 0; frame < 300; ++frame) {
            std::vector<uint8_t> d(640 * 400 * 2, 0);
            std::vector<Corner> cs;
            const int n = un(rng);
            for (int i = 0; i < n; ++i) {
                const int col = 5 + (i * 37) % 630, row = 5 + (i * 53) % 390;
                cs.push_back({uint32_t(frame * 7 + i), double(col), double(row)});
                if (ud(rng))
                    put16(d, col, row, uint32_t(4 + un(rng)));
            }
            const auto x = build_features(cs, d.data(), fine, g, FrameOptions(), {}, {}, false, 0);
            assert(x.features.points.size() <= 50 && x.left_only <= 40);
            assert(x.features.stats.stereo + x.left_only == x.features.points.size());
            assert(receiver_accepts(x.features, uint32_t(cs.size()), why));
        }
    }
    // === 6. Ignoring corners near the vehicle; what the scene offers ============================
    {
        DisparityFormat fine;
        assert(subpixel_scale_usable(95, 760, 3, fine));
        assert(FrameOptions().ignore_nearer_m == 0 && FrameOptions().ignore_bottom_px == 0); // both off by default
        std::vector<uint8_t> d16(640 * 400 * 2, 0);
        std::vector<Corner> corners;
        auto add = [&](uint32_t id, int col, int row, double metres) {
            corners.push_back({id, double(col), double(row)});
            if (metres > 0)
                put16(d16, col, row, uint32_t(std::lround(F * B / metres * 8)));
        };
        // on the ground: grass 1.5-2.5 m ahead in the lower rows, grass 4-12 m ahead above it,
        // a tree line with no depth, and two corners near the bottom edge with no depth (prop guard)
        for (int i = 0; i < 12; ++i)
            add(100 + i, 40 + 45 * i, 330 + (i % 3) * 20, 1.5 + 0.09 * i); // 1.5 .. 2.49 m
        for (int i = 0; i < 10; ++i)
            add(200 + i, 50 + 55 * i, 230 + (i % 2) * 30, 4.0 + 0.9 * i);  // 4.0 .. 12.1 m
        for (int i = 0; i < 6; ++i)
            add(300 + i, 60 + 90 * i, 120, 20.0 + 6 * i);                  // 20 .. 50 m: below 2 px
        for (int i = 0; i < 8; ++i)
            add(400 + i, 30 + 70 * i, 60, 0);                              // tree line, no depth
        add(500, 200, 395, 0);
        add(501, 420, 398, 0);
        const uint32_t tracked = uint32_t(corners.size()); // 38
        TrackMap before;
        for (const auto &c : corners)
            before[c.id] = {{0, 0}};
        // nothing ignored: all 28 depth corners and 10 left-only ones are sent
        FrameOptions o;
        o.max_sent = 120;
        auto r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.features.stats.stereo == 28 && r.left_only == 10 && r.ignored_near == 0 && r.ignored_bottom == 0);
        // what the scene offers is reported whatever is sent
        assert(r.depth_corners == 28 && r.depth_nearer_3m == 12 && r.depth_below_2px == 6);
        assert(std::abs(r.depth_min_m - 1.5) < 0.02 && r.depth_median_m > 5.5 && r.depth_median_m < 6.1); // 15th of 28
        // ignore corners nearer than 3 m: the 12 near-grass corners are not sent, everything else is
        o.ignore_nearer_m = 3.0;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_near == 12 && r.features.stats.stereo == 16 && r.left_only == 10);
        for (const auto &p : r.features.points)
            assert(!has_right(p) || p.depth >= 3.0);
        for (const auto &p : r.features.points)
            assert(p.id < 100 || p.id >= 200); // none of the near-grass ids
        // they are still tracked: survival and the scene statistics do not change
        assert(r.survived == tracked && r.left.size() == tracked && r.depth_corners == 28 && r.depth_nearer_3m == 12);
        assert(receiver_accepts(r.features, tracked, why));
        // the threshold itself is kept: a corner exactly at the limit is sent
        o.ignore_nearer_m = 1.5;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_near == 0 || r.depth_min_m < 1.5); // 1.5 m rounds to 1/8 px steps; either side is fine
        // ignore the bottom 80 rows (y >= 320): the near grass and the two guard corners, depth or not
        o = FrameOptions();
        o.max_sent = 120;
        o.ignore_bottom_px = 80;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_bottom == 14 && r.ignored_near == 0 && r.features.stats.stereo == 16 && r.left_only == 8);
        for (const auto &p : r.features.points)
            assert(p.left[3] < 320);
        assert(r.survived == tracked && r.features.stats.disparity == 28 && receiver_accepts(r.features, tracked, why));
        // both together; a corner caught by both rules is counted once (as bottom)
        o.ignore_nearer_m = 5.0;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_bottom == 14 && r.ignored_near == 2 && r.features.stats.stereo == 14); // 4.0 and 4.9 m
        assert(r.features.points.size() + r.ignored_near + r.ignored_bottom == tracked);
        // the cap still applies to what is left
        o.max_sent = 20;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.features.points.size() == 20 && r.features.stats.stereo == 14 && r.left_only == 6);
        // a frame with no depth at all reports zeros, not garbage
        std::vector<uint8_t> empty(640 * 400 * 2, 0);
        r = build_features(corners, empty.data(), fine, g, FrameOptions(), before, {}, false, 0);
        assert(r.depth_corners == 0 && r.depth_min_m == 0 && r.depth_median_m == 0 && r.depth_nearer_3m == 0);
        assert(r.depth_min_x == 0 && r.depth_min_y == 0 && r.depth_edge == 0 && r.sent_depth_min_m == 0);
    }
    // === 7. Corners at the edge of the picture; where the nearest corner is ====================
    {
        DisparityFormat fine;
        assert(subpixel_scale_usable(95, 760, 3, fine));
        assert(FrameOptions().ignore_border_px == 0); // off by default
        // the edge test itself: left/top are "below margin", right/bottom are "from size - margin"
        assert(!near_picture_edge(320, 200, 0, 640, 400) && !near_picture_edge(0, 0, 0, 640, 400)); // 0 = off
        assert(near_picture_edge(11.9, 200, 12, 640, 400) && !near_picture_edge(12, 200, 12, 640, 400));
        assert(near_picture_edge(320, 11.9, 12, 640, 400) && !near_picture_edge(320, 12, 12, 640, 400));
        assert(near_picture_edge(628, 200, 12, 640, 400) && !near_picture_edge(627.9, 200, 12, 640, 400));
        assert(near_picture_edge(320, 388, 12, 640, 400) && !near_picture_edge(320, 387.9, 12, 640, 400));
        std::vector<uint8_t> d16(640 * 400 * 2, 0);
        std::vector<Corner> corners;
        auto add = [&](uint32_t id, int col, int row, double metres) {
            corners.push_back({id, double(col), double(row)});
            if (metres > 0)
                put16(d16, col, row, uint32_t(std::lround(F * B / metres * 8)));
        };
        // The flight of 5 December in small: a scene 4-14 m away, a far tree line without depth,
        // and corners on the black strip at the right and bottom edges. Two of the strip corners
        // carry a false depth of about 0.44 m (the largest disparity this test geometry allows
        // near that edge is not needed: any near value will do).
        for (int i = 0; i < 12; ++i)
            add(100 + i, 60 + 45 * i, 150 + (i % 4) * 50, 4.0 + 0.9 * i); // 4.0 .. 13.9 m, well inside
        for (int i = 0; i < 6; ++i)
            add(200 + i, 80 + 90 * i, 60, 0);                             // tree line, no depth
        add(300, 634, 120, 0.44);  // right strip, false near depth
        add(301, 632, 260, 0.45);  // right strip, false near depth
        add(302, 636, 330, 0);     // right strip, no depth
        add(303, 300, 397, 0);     // bottom strip, no depth
        add(304, 4, 200, 0);       // left edge, no depth
        add(305, 320, 3, 0);       // top edge, no depth
        add(306, 620, 200, 6.0);   // 20 px from the right edge: real scene, must stay with a 12 px rule
        const uint32_t tracked = uint32_t(corners.size()); // 25
        TrackMap before;
        for (const auto &c : corners)
            before[c.id] = {{0, 0}};
        FrameOptions o;
        o.max_sent = 120;
        // rule off: everything is sent, and the report shows where the nearest corner sits
        auto r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.features.points.size() == tracked && r.ignored_border == 0);
        assert(r.features.stats.stereo == 15 && r.left_only == 10 && r.depth_corners == 15);
        assert(std::abs(r.depth_min_m - 0.44) < 0.005 && r.depth_min_x == 634 && r.depth_min_y == 120);
        assert(r.depth_edge == 2);                              // 300 and 301; 306 is 20 px from the edge
        assert(std::abs(r.sent_depth_min_m - r.depth_min_m) < 1e-12); // the false corner was sent
        // rule on, 12 px: the six edge corners are not sent, the scene and the 20-px corner are
        o.ignore_border_px = 12;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_border == 6 && r.ignored_bottom == 0 && r.ignored_near == 0);
        assert(r.features.stats.stereo == 13 && r.left_only == 6 && r.features.points.size() == 19);
        for (const auto &p : r.features.points) {
            assert(p.id < 300 || p.id == 306);
            assert(p.left[2] >= 12 && p.left[2] < 628 && p.left[3] >= 12 && p.left[3] < 388);
        }
        // the report still describes the whole scene, so the false corner stays visible in the log...
        assert(r.depth_corners == 15 && std::abs(r.depth_min_m - 0.44) < 0.005 && r.depth_min_x == 634 && r.depth_edge == 2);
        // ...and sent_depth_min shows it no longer reaches VINS
        assert(std::abs(r.sent_depth_min_m - 4.0) < 0.05);
        // edge corners are still tracked: survival is unchanged, the packet is valid
        assert(r.survived == tracked && r.left.size() == tracked && receiver_accepts(r.features, tracked, why));
        assert(r.features.points.size() + r.ignored_border == tracked);
        // a wider rule takes the 20-px corner too
        o.ignore_border_px = 24;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_border == 7 && r.features.stats.stereo == 12);
        // with the bottom rule as well, a corner caught by both is counted once, as bottom
        o.ignore_border_px = 12;
        o.ignore_bottom_px = 80; // y >= 320: 302 (right strip, row 330), 303 (bottom strip) and 100+i rows 300..: none
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_bottom == 2 && r.ignored_border == 4);
        assert(r.features.points.size() + r.ignored_border + r.ignored_bottom == tracked);
        // with the near rule: an edge corner with a near depth is counted as border, not near
        o = FrameOptions();
        o.max_sent = 120;
        o.ignore_border_px = 12;
        o.ignore_nearer_m = 1.0;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_border == 6 && r.ignored_near == 0);
        // the near rule alone would also catch the two false corners, but only those with depth
        o.ignore_border_px = 0;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.ignored_near == 2 && r.ignored_border == 0 && r.left_only == 10);
        // sent_depth_min follows the cap too: with room for 5 corners the 5 longest-tracked depth corners go
        o = FrameOptions();
        o.max_sent = 20;
        o.left_only_max = 0;
        o.ignore_border_px = 12;
        r = build_features(corners, d16.data(), fine, g, o, before, {}, false, 0);
        assert(r.features.stats.stereo == 13 && r.left_only == 0);
        double nearest = 1e9;
        for (const auto &p : r.features.points)
            nearest = std::min(nearest, double(p.depth));
        assert(std::abs(r.sent_depth_min_m - nearest) < 1e-12);
        // the nearest-corner report picks the first of two equal depths and never a left-only corner
        std::vector<uint8_t> d2(640 * 400 * 2, 0);
        std::vector<Corner> two = {{1, 100, 100}, {2, 500, 300}, {3, 50, 50}};
        put16(d2, 100, 100, 160);
        put16(d2, 500, 300, 160);
        r = build_features(two, d2.data(), fine, g, FrameOptions(), {}, {}, false, 0);
        assert(r.depth_corners == 2 && r.depth_min_x == 100 && r.depth_min_y == 100);
    }
    std::cout << "PASS: frame features: identical to the previous output with both options off (400 random "
                 "frames), far scene, disparity dropout keeps the track, capacity and limits, cap on corners per frame, ignoring near and bottom corners, scene depth statistics, corners at the picture edge and where the nearest corner is\n";
}

// Sub-pixel disparity decoding and the choice of left-only corners.
#include "../stereo_pair.hpp"
#include <cassert>
#include <iostream>
#include <limits>

static void put16(std::vector<uint8_t> &frame, int width, int col, int row, uint32_t raw) {
    frame[2 * (size_t(row) * width + col)] = uint8_t(raw & 255);
    frame[2 * (size_t(row) * width + col) + 1] = uint8_t(raw >> 8);
}
int main() {
    const int w = 640, h = 400;
    // --- format selection -------------------------------------------------------------------
    DisparityFormat whole;
    assert(!whole.subpixel && whole.scale == 1 && whole.bytes_per_pixel() == 1);
    assert(disparity_frame_ok(whole, size_t(w) * h, w, h));
    assert(!disparity_frame_ok(whole, size_t(w) * h * 2, w, h)); // a 16-bit frame in 8-bit mode

    DisparityFormat fine;
    assert(subpixel_scale_usable(95, 760, 3, fine)); // DepthAI: 95 whole, 760 with 3 fractional bits
    assert(fine.subpixel && fine.scale == 8 && fine.max_raw == 760 && fine.bytes_per_pixel() == 2);
    assert(disparity_frame_ok(fine, size_t(w) * h * 2, w, h));
    assert(!disparity_frame_ok(fine, size_t(w) * h, w, h)); // an 8-bit frame in 16-bit mode
    assert(!disparity_frame_ok(fine, 0, w, h) && !disparity_frame_ok(fine, 10, 0, h));

    // Library versions that report another scale are refused (the caller stays whole-pixel).
    DisparityFormat refused;
    assert(!subpixel_scale_usable(95, 8192, 3, refused) && !refused.subpixel); // 2.29.0 answer
    assert(!subpixel_scale_usable(95, 7600, 3, refused) && !refused.subpixel); // rescaled by filters
    assert(!subpixel_scale_usable(95, 95, 3, refused));                        // sub-pixel not applied
    assert(!subpixel_scale_usable(0, 760, 3, refused));
    assert(!subpixel_scale_usable(95, std::numeric_limits<double>::quiet_NaN(), 3, refused));
    assert(!subpixel_scale_usable(95, 760, 0, refused) && !subpixel_scale_usable(95, 760, 6, refused));
    assert(refused.scale == 1 && refused.max_raw == 255);

    // --- reading ----------------------------------------------------------------------------
    std::vector<uint8_t> f16(size_t(w) * h * 2, 0), f8(size_t(w) * h, 0);
    double px = -1;
    assert(read_disparity(fine, f16.data(), w, h, 10, 10, px) == DisparityRead::None && px == 0);
    put16(f16, w, 10, 10, 4); // 0.5 px = 63 m with this camera
    assert(read_disparity(fine, f16.data(), w, h, 10, 10, px) == DisparityRead::Measured && px == 0.5);
    put16(f16, w, 639, 399, 760); // largest value, last pixel: no read past the end (ASan)
    assert(read_disparity(fine, f16.data(), w, h, 639, 399, px) == DisparityRead::Measured && px == 95);
    put16(f16, w, 0, 0, 1);
    assert(read_disparity(fine, f16.data(), w, h, 0, 0, px) == DisparityRead::Measured && px == 0.125);
    put16(f16, w, 320, 200, 257); // both bytes used: 0x0101 -> 32.125 px
    assert(read_disparity(fine, f16.data(), w, h, 320, 200, px) == DisparityRead::Measured && px == 32.125);
    put16(f16, w, 5, 5, 761); // not a value this mode can produce
    assert(read_disparity(fine, f16.data(), w, h, 5, 5, px) == DisparityRead::OutOfRange && px == 0);
    put16(f16, w, 6, 5, 7600);
    assert(read_disparity(fine, f16.data(), w, h, 6, 5, px) == DisparityRead::OutOfRange);
    for (int col : {-1, 640})
        assert(read_disparity(fine, f16.data(), w, h, col, 0, px) == DisparityRead::None);
    for (int row : {-1, 400})
        assert(read_disparity(fine, f16.data(), w, h, 0, row, px) == DisparityRead::None);
    assert(read_disparity(fine, nullptr, w, h, 0, 0, px) == DisparityRead::None);

    // Whole-pixel mode reads exactly what the tracker read before this change.
    f8[size_t(200) * w + 320] = 16;
    f8[size_t(399) * w + 639] = 255;
    assert(read_disparity(whole, f8.data(), w, h, 320, 200, px) == DisparityRead::Measured && px == 16);
    assert(read_disparity(whole, f8.data(), w, h, 639, 399, px) == DisparityRead::Measured && px == 255);
    assert(read_disparity(whole, f8.data(), w, h, 0, 0, px) == DisparityRead::None);

    // --- stereo observation or left-only ----------------------------------------------------
    double rx = -1;
    assert(stereo_observation(320, 200, 16, 0.5, w, h, rx) && rx == 304);
    assert(stereo_observation(320, 200, 0.5, 0.5, w, h, rx) && rx == 319.5); // 63 m
    assert(!stereo_observation(320, 200, 0.375, 0.5, w, h, rx));             // 85 m: too far, left-only
    assert(!stereo_observation(320, 200, 0, 0.5, w, h, rx));
    assert(!stereo_observation(5, 200, 16, 0.5, w, h, rx));                  // right position off-image
    assert(stereo_observation(320, 200, 1, 1.0, w, h, rx) && rx == 319);     // whole-pixel behaviour
    assert(!stereo_observation(320, 200, 16, 0, w, h, rx));                  // threshold must be positive
    assert(!stereo_observation(320, 200, std::numeric_limits<double>::quiet_NaN(), 0.5, w, h, rx));
    // depth from the smallest accepted disparity is finite and positive (the receiver requires it)
    const double depth = 421.34 * 0.07529 / 0.5;
    assert(std::isfinite(depth) && depth > 63 && depth < 64);

    // --- which left-only corners are sent ---------------------------------------------------
    using Ids = std::vector<uint32_t>;
    assert(select_left_only({9, 3, 7, 5}, 0, 60, 120) == (Ids{3, 5, 7, 9}));
    assert(select_left_only({9, 3, 7, 5}, 0, 2, 120) == (Ids{3, 5}));     // limit, oldest first
    assert(select_left_only({9, 3, 7, 5}, 118, 60, 120) == (Ids{3, 5}));  // packet capacity
    assert(select_left_only({9, 3, 7, 5}, 120, 60, 120).empty());
    assert(select_left_only({9, 3, 7, 5}, 500, 60, 120).empty());
    assert(select_left_only({9, 3, 7, 5}, 0, 0, 120).empty());           // 0 = feature off
    assert(select_left_only({}, 0, 60, 120).empty());
    assert(select_left_only({4, 4, 2}, 0, 60, 120) == (Ids{2, 4}));
    // Stable over time: while corner 3 is tracked it stays selected, whatever else appears.
    assert(select_left_only({3, 5, 7, 9, 11, 13}, 0, 3, 120) == (Ids{3, 5, 7}));
    assert(select_left_only({3, 7, 9, 11, 13, 15}, 0, 3, 120) == (Ids{3, 7, 9})); // 5 lost, 15 new
    // --- which depth corners are kept under the cap ---------------------------------------------
    assert(select_with_depth({9, 3, 7, 5}, 10) == (Ids{3, 5, 7, 9}));
    assert(select_with_depth({9, 3, 7, 5}, 4) == (Ids{3, 5, 7, 9}));
    assert(select_with_depth({9, 3, 7, 5}, 2) == (Ids{3, 5}));
    assert(select_with_depth({9, 3, 7, 5}, 0).empty() && select_with_depth({}, 5).empty());
    assert(select_with_depth({4, 4, 2}, 5) == (Ids{2, 4}));
    std::cout << "PASS: disparity format: frame size, sub-pixel scale check, 8/16-bit reads, "
                 "out-of-range values, stereo threshold, left-only selection, depth selection under the cap\n";
}

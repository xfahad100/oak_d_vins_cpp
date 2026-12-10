#include "depthai/depthai.hpp"
#include "navbridge/config.hpp"
#include "navbridge/posix.hpp"
#include "navbridge/sensors.hpp"
#include "navbridge/session_log.hpp"
#include "preview.hpp"
static double track_exposure_s = 0; static int track_iso = 0;
#include "frame_features.hpp"
#include "imu_shake.hpp"
#include "stereo_pair.hpp"
#include "calibration_report.hpp"
#include <csignal>
#include <iostream>
#include <sstream>
#include <map>
#include <opencv2/calib3d.hpp>
#include <set>
#include <thread>
using namespace navbridge;
static volatile sig_atomic_t running = 1;
static void stop(int) { running = 0; }
template <class T> uint64_t stamp(const T &t) {
    auto n = std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
    return n > 0 ? uint64_t(n) : 0;
}
static void intrinsics(dai::CalibrationHandler &c, double &f, double &cx, double &cy,
                       double &baseline, TrackerGeometry &geometry) {
    auto lm = c.getCameraIntrinsics(dai::CameraBoardSocket::CAM_B, 640, 400),
         rm = c.getCameraIntrinsics(dai::CameraBoardSocket::CAM_C, 640, 400);
    auto ext = c.getCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C);
    cv::Mat l(3, 3, CV_64F), r(3, 3, CV_64F), rot(3, 3, CV_64F), t(3, 1, CV_64F);
    for (int i = 0; i < 3; ++i) {
        t.at<double>(i) = ext[i][3];
        for (int j = 0; j < 3; ++j) {
            l.at<double>(i, j) = lm[i][j];
            r.at<double>(i, j) = rm[i][j];
            rot.at<double>(i, j) = ext[i][j];
        }
    }
    cv::Mat r1, r2, p1, p2, q;
    cv::stereoRectify(l, c.getDistortionCoefficients(dai::CameraBoardSocket::CAM_B), r,
                      c.getDistortionCoefficients(dai::CameraBoardSocket::CAM_C),
                      cv::Size(640, 400), rot, t, r1, r2, p1, p2, q, cv::CALIB_ZERO_DISPARITY, 0);
    f = p1.at<double>(0, 0);
    cx = p1.at<double>(0, 2);
    cy = p1.at<double>(1, 2);
    geometry = {r1, r2, p1, p2};
    baseline =
        c.getBaselineDistance(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, false) *
        0.01;
    if (!std::isfinite(f) || f <= 0 || baseline <= 0)
        throw std::runtime_error("invalid stereo calibration");
    std::cout << "rectified f=" << f << " cx=" << cx << " cy=" << cy << " baseline_m=" << baseline
              << '\n';
    logf(LogLevel::Info, "calibration", "rectified f=%.4f cx=%.3f cy=%.3f baseline_m=%.5f", f, cx, cy, baseline);
    std::cout << "rectification R1=" << r1 << " R2=" << r2 << '\n';
}
int main(int argc, char **argv) {
    int ipc = -1;
    try {
        const std::string config_path = argc > 1 ? argv[1] : "config/tracker.conf";
        Config c(config_path);
        const std::string model = c.text("expected_device", "OAK-D-PRO");
        const Quat imu_rotation =
            c.array<4>("raw_imu_to_vins", {{0, 0.7071067811865476, 0, -0.7071067811865476}});
        double qn = 0;
        for (double x : imu_rotation)
            qn += x * x;
        if (std::abs(qn - 1) > 1e-6)
            throw std::runtime_error("IMU rotation must be unit");
        const double exposure_fraction = c.number("exposure_time_offset_fraction", -0.5, -1, 1);
        const double max_age = c.number("max_frame_age_s", 0.15, 0.03, 0.25);
        const double sync_skew = c.number("max_stereo_skew_s", 0.002, 0.0001, 0.01);
        const int port = int(c.number("preview_port", 8080, 1024, 65535));
        const auto calibration_report =
            c.text("calibration_report_json", "/tmp/oak-calibration.json");
        const int accel_rate = int(c.number("accel_rate_hz", 200, 100, 500)),
                  gyro_rate = int(c.number("gyro_rate_hz", 200, 100, 500));
        const auto imu_address = unix_addr(c.text("imu_socket", "/tmp/chobits_imu")),
                   feature_address = unix_addr(c.text("feature_socket", "/tmp/chobits_features")),
                   status_address = unix_addr(c.text("status_socket", "/tmp/chobits_tracking"));
        // Far scenes (see config/tracker.conf). Both are optional and both can be switched off
        // to get the previous behaviour: whole-pixel disparity, only corners with depth sent.
        const bool want_subpixel = c.boolean("stereo_subpixel", true);
        const double min_disparity = c.number("min_stereo_disparity_px", 0.5, 0.125, 8);
        const size_t left_only_max = size_t(c.number("left_only_max", 40, 0, double(max_features)));
        // Bounds the work VINS has per frame, whatever the scene (see config/tracker.conf).
        const size_t max_sent = size_t(c.number("max_corners_sent", 50, 20, double(max_features)));
        // Optional, off by default: keep corners near the vehicle out of the packet (grass in the
        // prop wash, the vehicle's own guard). See config/tracker.conf.
        const double ignore_nearer_m = c.number("ignore_nearer_than_m", 0, 0, 20);
        const int ignore_bottom_px = int(c.number("ignore_bottom_px", 0, 0, 300));
        // Optional, off by default: keep corners at the edge of the picture out of the packet
        // (the black strip left by rectification gives false depths there).
        const int ignore_border_px = int(c.number("ignore_border_px", 0, 0, 100));
        const auto log_options = read_log_options(c);
        const double focal_override = c.number("rectified_focal_px", 0, 0, 2000);
        c.finish();
        // One timestamped file per process start (see session_log.hpp). Never fatal.
        if (start_session_log("feature_tracker", log_options))
            std::cout << "session_log=" << session_log().path() << '\n';
        else
            std::cerr << "session log disabled: " << (log_options.enabled ? session_log().last_error() : "log_enabled=false") << '\n';
        logf(LogLevel::Info, "config",
             "config=%s expected_device=%s max_frame_age_s=%.3f max_stereo_skew_s=%.4f accel_rate_hz=%d "
             "gyro_rate_hz=%d preview_port=%d",
             config_path.c_str(), model.c_str(), max_age, sync_skew, accel_rate, gyro_rate, port);
        signal(SIGINT, stop);
        signal(SIGTERM, stop);
        ipc = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (ipc < 0)
            throw std::runtime_error("sensor IPC socket");
        dai::Pipeline pipeline;
        auto left = pipeline.create<dai::node::MonoCamera>(),
             right = pipeline.create<dai::node::MonoCamera>();
        auto lf = pipeline.create<dai::node::FeatureTracker>(),
             rf = pipeline.create<dai::node::FeatureTracker>();
        auto depth = pipeline.create<dai::node::StereoDepth>();
        auto imu = pipeline.create<dai::node::IMU>();
        auto xl = pipeline.create<dai::node::XLinkOut>(),
             xr = pipeline.create<dai::node::XLinkOut>(),
             xd = pipeline.create<dai::node::XLinkOut>(),
             xi = pipeline.create<dai::node::XLinkOut>(),
             xp = pipeline.create<dai::node::XLinkOut>();
        xl->setStreamName("left");
        xr->setStreamName("right");
        xd->setStreamName("disparity");
        xi->setStreamName("imu");
        xp->setStreamName("preview");
        left->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
        right->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
        left->setCamera("left");
        right->setCamera("right");
        left->setFps(20);
        right->setFps(20);
        // Independently detected left/right corners overlap only partly. Target
        // the VNAV feature capacity on both cameras to improve stereo support.
        lf->initialConfig.setNumTargetFeatures(max_features);
        rf->initialConfig.setNumTargetFeatures(max_features);
        lf->setHardwareResources(2, 2);
        rf->setHardwareResources(2, 2);
        depth->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::HIGH_ACCURACY);
        depth->initialConfig.setMedianFilter(dai::MedianFilter::KERNEL_5x5);
        depth->setLeftRightCheck(true);
        depth->setExtendedDisparity(false);
        // Whole-pixel disparity cannot measure beyond f*b/1px = 32 m with this camera. Sub-pixel
        // mode (3 fractional bits, 1/8 px) can, and keeps the 5x5 median filter. Its frame is
        // 16-bit; the scale is read from the library and must be the documented one, otherwise
        // we stay in whole-pixel mode rather than risk depths that are wrong by a factor.
        DisparityFormat disparity_format;
        depth->setSubpixel(false);
        const double whole_max = depth->initialConfig.getMaxDisparity();
        double fine_max = 0;
        if (want_subpixel) {
            depth->setSubpixel(true);
            fine_max = depth->initialConfig.getMaxDisparity();
            if (!subpixel_scale_usable(whole_max, fine_max, 3, disparity_format)) {
                depth->setSubpixel(false);
                std::cerr << "sub-pixel disparity not used: unexpected scale (max disparity "
                          << whole_max << " whole-pixel, " << fine_max << " sub-pixel)\n";
                logf(LogLevel::Warn, "stereo",
                     "sub-pixel disparity not used: unexpected scale (max disparity %.1f whole-pixel, %.1f "
                     "sub-pixel, expected factor 8); staying in whole-pixel mode",
                     whole_max, fine_max);
            }
        }
        {
            std::ostringstream stereo_line;
            stereo_line << "stereo subpixel=" << int(disparity_format.subpixel)
                        << " disparity_scale=" << disparity_format.scale
                        << " disparity_max_raw=" << disparity_format.max_raw
                        << " min_stereo_disparity_px=" << min_disparity
                        << " left_only_max=" << left_only_max
                        << " max_corners_sent=" << max_sent
                        << " ignore_nearer_than_m=" << ignore_nearer_m
                        << " ignore_bottom_px=" << ignore_bottom_px
                        << " ignore_border_px=" << ignore_border_px;
            std::cout << stereo_line.str() << '\n';
            log_line(LogLevel::Info, "stereo", stereo_line.str());
        }
        depth->setDepthAlign(
            dai::RawStereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_LEFT);
        depth->setAlphaScaling(0);
        imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER, accel_rate);
        imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, gyro_rate);
        imu->setBatchReportThreshold(1);
        imu->setMaxBatchReports(10);
        left->out.link(depth->left);
        right->out.link(depth->right);
        depth->rectifiedLeft.link(lf->inputImage);
        depth->rectifiedRight.link(rf->inputImage);
        lf->outputFeatures.link(xl->input);
        rf->outputFeatures.link(xr->input);
        depth->disparity.link(xd->input);
        imu->out.link(xi->input);
        depth->rectifiedLeft.link(xp->input);
        // Preview backpressure may never block camera/navigation work on device.
        xp->input.setBlocking(false);
        xp->input.setQueueSize(1);
        dai::Device device(pipeline);
        if (device.getDeviceName() != model)
            throw std::runtime_error("unexpected OAK model: " + device.getDeviceName() +
                                     " expected " + model);
        std::ostringstream device_line;
        device_line << "device=" << device.getDeviceName() << " product=" << device.getProductName()
                    << " USB=" << device.getUsbSpeed();
        std::cout << device_line.str() << '\n';
        log_line(LogLevel::Info, "device", device_line.str());
        auto calibration = device.readCalibration2();
        if (!calibration.eepromToJsonFile(calibration_report))
            throw std::runtime_error("cannot save camera calibration report");
        double f, cx, cy, baseline;
        TrackerGeometry geometry;
        intrinsics(calibration, f, cx, cy, baseline, geometry);
        if (focal_override > 0) f = focal_override; logf(LogLevel::Info, "calibration", "focal length used f=%.4f", f);
        write_runtime_calibration(device, calibration, geometry, imu_rotation, calibration_report);
        FrameGeometry frame_geometry;
        frame_geometry.f = f;
        frame_geometry.cx = cx;
        frame_geometry.cy = cy;
        frame_geometry.baseline = baseline;
        FrameOptions frame_options;
        frame_options.min_disparity_px = min_disparity;
        frame_options.left_only_max = left_only_max;
        frame_options.max_sent = max_sent;
        frame_options.ignore_nearer_m = ignore_nearer_m;
        frame_options.ignore_bottom_px = ignore_bottom_px;
        frame_options.ignore_border_px = ignore_border_px;
        auto ql = device.getOutputQueue("left", 8, false),
             qr = device.getOutputQueue("right", 8, false),
             qd = device.getOutputQueue("disparity", 8, false),
             qi = device.getOutputQueue("imu", 32, false),
             qp = device.getOutputQueue("preview", 1, false);
        PreviewServer preview(port);
        StereoSync<dai::TrackedFeatures, dai::TrackedFeatures, dai::ImgFrame> sync;
        sync.max_age_ns = uint64_t(max_age * 1e9);
        sync.max_skew_ns = uint64_t(sync_skew * 1e9);
        ImuInterpolator interpolator;
        const uint64_t session = new_session();
        uint64_t seq_imu = 0, seq_features = 0, seq_status = 0;
        uint64_t previous_sensor = 0, last_imu = 0, last_frame = 0, last_left = 0, last_right = 0,
                 last_disp = 0, last_status = 0, started = monotonic_ns(), send_errors = 0,
                 invalid = 0, disparity_range = 0;
        uint32_t sent_left_only = 0, capped = 0;
        // For the TRACK line only: what the scene offered in the latest frame, and how hard the
        // camera's IMU was shaken during the last second.
        FrameResult scene;
        ShakeMeter accel_meter, gyro_meter;
        ShakeMeter::Result accel_shake, gyro_shake;
        const DisparityFormat whole_pixel_format; // 8-bit, 1 unit = 1 px
        bool subpixel_fallback_logged = false;
        int64_t last_sequence = -1;
        Stats stats;
        ChangeLog sensor_log(0.25); // camera/IMU health transitions, throttled
        uint64_t track_ticks = 0;
        std::map<uint32_t, std::array<double, 2>> previous_left, previous_right;
        const auto publish_imu = [&]() {
            ImuInterpolator::Result ir;
            while (interpolator.take(monotonic_ns(), ir)) {
                ir.h.kind = Kind::Imu;
                ir.h.session = session;
                ir.h.sequence = ++seq_imu;
                ir.h.sent_ns = monotonic_ns();
                ir.h.flags = ImuOK | ClockOK;
                if (!send_packet(ipc, imu_address, encode(ir.h, ir.imu)))
                    ++send_errors;
                last_imu = ir.h.capture_ns;
            }
        };
        while (running) {
            uint64_t now = monotonic_ns();
            if (device.isClosed())
                throw std::runtime_error("OAK disconnected");
            for (int i = 0; i < 32; ++i) {
                auto data = qi->tryGet<dai::IMUData>();
                if (!data)
                    break;
                for (const auto &sample : data->packets) {
                    const auto &a = sample.acceleroMeter;
                    const auto &g = sample.gyroscope;
                    accel_meter.add(a.x, a.y, a.z);
                    gyro_meter.add(g.x, g.y, g.z);
                    interpolator.angular_velocity({stamp(g.getTimestampDevice()),
                                                   stamp(g.getTimestamp()),
                                                   rotate(imu_rotation, {{g.x, g.y, g.z}})});
                    interpolator.acceleration({stamp(a.getTimestampDevice()),
                                               stamp(a.getTimestamp()),
                                               rotate(imu_rotation, {{a.x, a.y, a.z}})});
                    publish_imu();
                }
            }
            publish_imu();
            for (int i = 0; i < 8; ++i) {
                auto data = ql->tryGet<dai::TrackedFeatures>();
                if (!data)
                    break;
                last_left = stamp(data->getTimestamp());
                sync.left(data->getSequenceNum(), stamp(data->getTimestampDevice()), data, now);
            }
            for (int i = 0; i < 8; ++i) {
                auto data = qr->tryGet<dai::TrackedFeatures>();
                if (!data)
                    break;
                last_right = stamp(data->getTimestamp());
                sync.right(data->getSequenceNum(), stamp(data->getTimestampDevice()), data, now);
            }
            for (int i = 0; i < 8; ++i) {
                auto data = qd->tryGet<dai::ImgFrame>();
                if (!data)
                    break;
                last_disp = stamp(data->getTimestamp());
                sync.disparity(data->getSequenceNum(), stamp(data->getTimestampDevice()), data,
                               now);
            }
            if (auto data = qp->tryGet<dai::ImgFrame>())
                preview.submit(data->getData(), data->getWidth(), data->getHeight());
            decltype(sync)::Group group;
            while (true) {
                now = monotonic_ns();
                const auto capture_ready = [&](const decltype(sync)::Group &candidate) {
                    const double exposure = std::chrono::duration<double>(
                        candidate.disparity->getExposureTime()).count();
                    if (!std::isfinite(exposure) || exposure < 0 || exposure > 0.1)
                        return true; // consumed and rejected by the validation below
                    const int64_t host = int64_t(stamp(candidate.left->getTimestamp())) +
                        int64_t(exposure_fraction * exposure * 1e9);
                    return host <= 0 || !timestamp_pending(now, uint64_t(host));
                };
                if (!sync.take(now, group, capture_ready))
                    break;
                const auto &disparity = group.disparity->getData();
                const auto &l = group.left->trackedFeatures;
                // The frame must have the size of the mode we asked for. One exception keeps the
                // tracker running if the camera ignored the sub-pixel request: an 8-bit frame is
                // then read as whole-pixel disparity, exactly as before, and reported once.
                const DisparityFormat *frame_format = &disparity_format;
                if (group.disparity->getWidth() != 640 || group.disparity->getHeight() != 400) {
                    ++invalid;
                    continue;
                }
                if (disparity_format.subpixel &&
                    disparity_frame_ok(whole_pixel_format, disparity.size(), 640, 400)) {
                    frame_format = &whole_pixel_format;
                    if (!subpixel_fallback_logged) {
                        subpixel_fallback_logged = true;
                        std::cerr << "sub-pixel disparity requested but the camera sends 8-bit frames; "
                                     "reading them as whole-pixel disparity\n";
                        log_line(LogLevel::Warn, "stereo",
                                 "sub-pixel disparity requested but the camera sends 8-bit frames; reading "
                                 "them as whole-pixel disparity");
                    }
                } else if (!disparity_frame_ok(disparity_format, disparity.size(), 640, 400)) {
                    ++invalid;
                    continue;
                }
                const double exposure =
                    std::chrono::duration<double>(group.disparity->getExposureTime()).count();
                if (!std::isfinite(exposure) || exposure < 0 || exposure > 0.1) {
                    ++invalid;
                    continue;
                }
                const int64_t correction = int64_t(exposure_fraction * exposure * 1e9); track_exposure_s = exposure; track_iso = int(group.disparity->getSensitivity());
                const int64_t sensor = int64_t(group.lt) + correction,
                              host = int64_t(stamp(group.left->getTimestamp())) + correction;
                if (sensor <= 0 || host <= 0 || uint64_t(host) > now + 2000000 ||
                    now - std::min(now, uint64_t(host)) > uint64_t(max_age * 1e9) ||
                    uint64_t(sensor) <= previous_sensor) {
                    ++invalid;
                    continue;
                }
                double dt = previous_sensor ? double(uint64_t(sensor) - previous_sensor) * 1e-9 : 0;
                const bool velocities = valid_interval(dt);
                if (!velocities) {
                    previous_left.clear();
                    previous_right.clear();
                }
                // Corners -> feature packet (frame_features.hpp): stereo observations where the
                // disparity image has a usable value, left-only corners otherwise.
                std::vector<Corner> corners;
                corners.reserve(l.size());
                for (const auto &a : l)
                    corners.push_back({a.id, a.position.x, a.position.y});
                auto built = build_features(corners, disparity.data(), *frame_format, frame_geometry,
                                            frame_options, previous_left, previous_right, velocities, dt);
                Features features = std::move(built.features);
                auto current_left = std::move(built.left), current_right = std::move(built.right);
                const uint32_t survived = built.survived;
                sent_left_only = built.left_only;
                capped = built.capped;
                scene.depth_corners = built.depth_corners;
                scene.depth_min_m = built.depth_min_m;
                scene.depth_median_m = built.depth_median_m;
                scene.depth_nearer_3m = built.depth_nearer_3m;
                scene.depth_below_2px = built.depth_below_2px;
                scene.ignored_near = built.ignored_near;
                scene.ignored_bottom = built.ignored_bottom;
                scene.ignored_border = built.ignored_border;
                scene.depth_min_x = built.depth_min_x;
                scene.depth_min_y = built.depth_min_y;
                scene.depth_edge = built.depth_edge;
                scene.sent_depth_min_m = built.sent_depth_min_m;
                disparity_range += built.disparity_range;
                if (last_sequence >= 0 && group.seq > last_sequence + 1)
                    stats.dropped += uint32_t(group.seq - last_sequence - 1);
                last_sequence = group.seq;
                features.stats.tracked = uint32_t(l.size());
                features.stats.survival = l.empty() ? 0 : double(survived) / l.size();
                features.stats.latency_s = (now - std::min(now, uint64_t(host))) * 1e-9;
                features.stats.image_hz = valid_interval(dt) ? 1 / dt : 0;
                features.stats.imu_hz = interpolator.hz;
                features.stats.imu_gap_s = interpolator.gap_s;
                features.stats.dropped = stats.dropped;
                stats = features.stats;
                Header h;
                h.kind = Kind::Features;
                h.session = session;
                h.sequence = ++seq_features;
                h.sensor_ns = uint64_t(sensor);
                h.capture_ns = uint64_t(host);
                h.sent_ns = monotonic_ns();
                h.flags = CameraOK | ClockOK;
                if (timestamp_recent(now, last_imu, 50000000))
                    h.flags |= ImuOK;
                // Empty/degraded feature packets explicitly report loss; no frame reuse.
                if (!send_packet(ipc, feature_address, encode(h, features)))
                    ++send_errors;
                previous_left = std::move(current_left);
                previous_right = std::move(current_right);
                previous_sensor = h.sensor_ns;
                last_frame = h.capture_ns;
            }
            now = monotonic_ns();
            if (now - last_status > 100000000) {
                last_status = now;
                Header h;
                h.kind = Kind::TrackerStatus;
                h.session = session;
                h.sequence = ++seq_status;
                h.sent_ns = h.capture_ns = now;
                if (timestamp_recent_or_pending(now, last_left, 150000000) &&
                    timestamp_recent_or_pending(now, last_right, 150000000) &&
                    timestamp_recent_or_pending(now, last_disp, 150000000))
                    h.flags |= CameraOK;
                if (timestamp_recent(now, last_imu, 50000000))
                    h.flags |= ImuOK;
                if (!send_packet(ipc, status_address, encode(h, stats)))
                    ++send_errors;
                if (track_ticks % 10 == 0) { // once a second, just before the line that is logged
                    accel_shake = accel_meter.take();
                    gyro_shake = gyro_meter.take();
                }
                std::ostringstream track_line;
                track_line << "TRACK flags=" << h.flags << " features=" << stats.tracked
                           << " stereo=" << stats.stereo << " disparity=" << stats.disparity
                           << " survival=" << stats.survival << " image_hz=" << stats.image_hz
                           << " imu_hz=" << stats.imu_hz << " latency_s=" << stats.latency_s
                           << " dropped=" << stats.dropped << " unmatched=" << sync.dropped
                           << " imu_rejected=" << interpolator.rejected << " invalid=" << invalid
                           << " ipc_errors=" << send_errors
                           << " stereo_source=lr_checked_disparity"
                           << " left_only=" << sent_left_only
                           << " capped=" << capped
                           << " subpixel=" << int(disparity_format.subpixel && !subpixel_fallback_logged)
                           << " disparity_range=" << disparity_range
                           << " acc_shake=" << accel_shake.rms << " acc_peak=" << accel_shake.peak
                           << " gyro_shake=" << gyro_shake.rms
                           << " depth_n=" << scene.depth_corners << " depth_min=" << scene.depth_min_m
                           << " depth_med=" << scene.depth_median_m << " near3m=" << scene.depth_nearer_3m
                           << " below2px=" << scene.depth_below_2px
                           << " ignored_near=" << scene.ignored_near
                           << " ignored_bottom=" << scene.ignored_bottom
                           << " ignored_border=" << scene.ignored_border
                           << " depth_min_x=" << scene.depth_min_x << " depth_min_y=" << scene.depth_min_y
                           << " depth_edge=" << scene.depth_edge
                           << " sent_depth_min=" << scene.sent_depth_min_m << " exposure_ms=" << track_exposure_s * 1e3 << " iso=" << track_iso;
                std::cout << track_line.str() << '\n';
                // Session log: camera/IMU health on every change, full stats once a second
                // (this block runs at 10 Hz; the journald line above is unchanged).
                const bool camera_ok = (h.flags & CameraOK) != 0, imu_ok = (h.flags & ImuOK) != 0;
                char sensor_state[64];
                std::snprintf(sensor_state, sizeof(sensor_state), "camera_ok=%d imu_ok=%d", int(camera_ok), int(imu_ok));
                if (sensor_log.changed(sensor_state, now))
                    logf(camera_ok && imu_ok ? LogLevel::Info : LogLevel::Warn, "sensors", "%s image_hz=%.1f imu_hz=%.1f",
                         sensor_state, stats.image_hz, stats.imu_hz);
                if (++track_ticks % 10 == 1)
                    log_line(LogLevel::Info, "track", track_line.str());
            }
            if (elapsed_since(now, started, 3000000000ULL) &&
                (!last_frame || elapsed_since(now, last_frame, 2000000000ULL)))
                throw std::runtime_error("camera synchronization unavailable for 2 seconds");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        close(ipc);
        session_log().stop("normal shutdown (signal or loop exit)");
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "tracker unavailable: " << e.what() << '\n';
        logf(LogLevel::Error, "fatal", "tracker unavailable: %s", e.what());
        session_log().stop(std::string("exception: ") + e.what()); // joins writer: the line is on disk
        if (ipc >= 0)
            close(ipc);
        return 1;
    }
}

#pragma once
#include "depthai/depthai.hpp"
#include "navbridge/wire.hpp"
#include <cstdio>
#include <cerrno>
#include <fcntl.h>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <unistd.h>

struct TrackerGeometry {
    cv::Mat r1, r2, p1, p2;
};
inline nlohmann::json calibration_matrix(const cv::Mat &matrix) {
    nlohmann::json rows = nlohmann::json::array();
    for (int r=0; r<matrix.rows; ++r) {
        nlohmann::json row = nlohmann::json::array();
        for (int c=0; c<matrix.cols; ++c) row.push_back(matrix.at<double>(r,c));
        rows.push_back(row);
    }
    return rows;
}
template<class F> nlohmann::json calibration_query(F function) {
    try { return {{"ok",true},{"value",function()}}; }
    catch (const std::exception &e) { return {{"ok",false},{"error",e.what()}}; }
}
inline nlohmann::json calibration_area(const dai::CalibrationHandler &calibration) {
    nlohmann::json area = {{"ok",true},
        {"eeprom",calibration_query([&]() { return calibration.eepromToJson(); })},
        {"transformation_units","centimetres for translation; rotations unitless"}};
    const std::pair<const char*,dai::CameraBoardSocket> cameras[] = {
        {"CAM_A",dai::CameraBoardSocket::CAM_A}, {"CAM_B",dai::CameraBoardSocket::CAM_B},
        {"CAM_C",dai::CameraBoardSocket::CAM_C}};
    for (const auto &camera : cameras) for (bool spec : {false,true}) {
        const char *mode = spec ? "spec_translation" : "stored_translation";
        area["transforms"][camera.first][mode] = {{"useSpecTranslation",spec},
            {"imu_to_camera",calibration_query([&]() {
                return calibration.getImuToCameraExtrinsics(camera.second,spec); })},
            {"camera_to_imu",calibration_query([&]() {
                return calibration.getCameraToImuExtrinsics(camera.second,spec); })}};
    }
    return area;
}
// New report only. Neither EEPROM area nor an input calibration is changed.
// Failure to write diagnostics must not stop camera/navigation processing.
inline void write_runtime_calibration(dai::Device &device, const dai::CalibrationHandler &user,
        const TrackerGeometry &geometry, const navbridge::Quat &imu_rotation,
        const std::string &base_path) {
    const std::string path = base_path + ".runtime.json";
    const std::string temporary = path + ".tmp." + std::to_string(getpid());
    int fd = -1;
    bool created = false;
    try {
        nlohmann::json report = {{"schema","oak-runtime-calibration-v1"},
            {"scope","live read-only identity, EEPROM and tracker geometry; not calibration verification"},
            {"mxid",calibration_query([&]() { return device.getMxId(); })},
            {"device_name",calibration_query([&]() { return device.getDeviceName(); })},
            {"product_name",calibration_query([&]() { return device.getProductName(); })},
            {"connected_imu",calibration_query([&]() { return device.getConnectedIMU(); })},
            {"geometry",{{"source","tracker OpenCV stereoRectify; user EEPROM"},
                {"width",640},{"height",400},{"primary_camera","CAM_B"},
                {"Rrect_left",calibration_matrix(geometry.r1)},
                {"Rrect_right",calibration_matrix(geometry.r2)},
                {"P_left",calibration_matrix(geometry.p1)},
                {"P_right",calibration_matrix(geometry.p2)},
                {"raw_imu_to_vins",imu_rotation}}}};
        report["eeprom_areas"]["user"] = calibration_area(user);
        try { report["eeprom_areas"]["factory"] = calibration_area(device.readFactoryCalibration()); }
        catch (const std::exception &e) {
            report["eeprom_areas"]["factory"] = {{"ok",false},{"error",e.what()}};
        }
        const std::string data = report.dump(2) + '\n';
        fd = open(temporary.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
        if (fd < 0) throw std::runtime_error("cannot create diagnostic report");
        created = true;
        size_t offset = 0;
        while (offset < data.size()) {
            const ssize_t n = write(fd,data.data()+offset,data.size()-offset);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) throw std::runtime_error("cannot write diagnostic report");
            offset += size_t(n);
        }
        close(fd); fd = -1;
        if (std::rename(temporary.c_str(),path.c_str())) throw std::runtime_error("cannot publish diagnostic report");
        std::fprintf(stderr,"OAK_CALIBRATION_REPORT %s\n",path.c_str());
    } catch (const std::exception &e) {
        if (fd >= 0) close(fd);
        if (created) unlink(temporary.c_str());
        std::fprintf(stderr,"OAK_CALIBRATION_REPORT unavailable: %s\n",e.what());
    }
}

An utility processing features tracking data from a Luxonis OAK-D camera and sending them to a modified version of VINS-Fusion. See https://ardupilot.org/copter/docs/common-vio-oak-d.html

## 1. Prerequisites
### 1.1. **depthai-core**
Tested with 2.25.0
```
    git clone https://github.com/luxonis/depthai-core
    git submodule update --init --recursive
    cmake -S. -Bbuild
    cmake --build build --target install
```

### 1.2. **OpenCV**
Tested with 4.6
```
    sudo apt install libopencv-dev
```

## 2. Build
```
    cmake -D'depthai_DIR=../depthai-core/build/install/lib/cmake/depthai' .
    make
```

## 3. Run
```
    ./feature_tracker
```

Both cameras target 120 features, matching the VNAV packet capacity. The
`TRACK stereo=` count is the number of paired observations sent to VINS;
`features=` is the left-camera track count. Increasing the target can improve
stereo support, but the resulting count and stationary drift must be checked
on the device. This does not calibrate camera/IMU extrinsics or establish
navigation accuracy.

The tracker now writes a separate `calibration_report_json + ".runtime.json"`
report at startup using its existing device handle. It reads user/factory
EEPROM, connected IMU identity, camera transforms and actual rectification/
input-axis settings; it does not flash calibration. The report supports the
VINS `tools/prepare_oak_extrinsics.py` candidate generator. Reporting failure
does not stop tracking. Sparse pairs with nonpositive disparity are rejected;
the existing pixel tolerances, 120-feature targets and MJPEG preview remain.

### Dense stereo correspondence update

Accepted pairs now use the existing LR-checked, rectified-left disparity as the measured right correspondence `(left_x - disparity, left_y)`. A separate right-corner detection is no longer required. Zero/invalid disparity and out-of-frame correspondences remain rejected. `TRACK` identifies this path with `stereo_source=lr_checked_disparity`. Keep the configured disparity alignment, LR checking and integer disparity units.

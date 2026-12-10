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

### Far scenes: sub-pixel disparity and left-only corners

The paragraph above describes whole-pixel mode. Two optional settings in `config/tracker.conf` change what happens when the scene is far away (both on by default, both can be switched off):

- `stereo_subpixel = true`: the disparity image has 1/8 px steps instead of whole pixels, so corners between 32 m and 63 m get a depth. The frame is 16-bit.
- `left_only_max = 40`: a corner without a usable disparity is no longer dropped. It is sent without a right observation and without depth (`depth = 0` in the packet), and VINS tracks it in the left image only.

- `max_corners_sent = 50`: the most corners sent to VINS per frame, depth and left-only together, so that the VINS solve time does not depend on how many corners the scene happens to have. Depth corners go first; beyond the cap the longest-tracked ones are kept. `TRACK capped=` counts the depth corners left out.

- `ignore_nearer_than_m` and `ignore_bottom_px` (both `0` = off): keep corners near the vehicle out of the packet, for testing whether blown grass or the vehicle's own guard upsets VINS at take-off.

- `ignore_border_px` (`0` = off): keep corners within this many pixels of any edge of the picture out of the packet. Rectification leaves a thin black strip at the edge; a corner on it does not move with the scene and can carry a false, very near depth (logs of 5 Dec 2026: a corner at 0.27-0.28 m in an office and in flight at 2 m). `TRACK depth_min_x=` / `depth_min_y=` give the place of the nearest depth corner in the 640x400 picture, `depth_edge=` counts depth corners within 16 px of an edge, `sent_depth_min=` is the nearest depth actually sent, and `ignored_border=` counts the corners the rule left out.

Once a second `TRACK` also reports, for diagnosis: `acc_shake=` and `gyro_shake=` (spread of the camera IMU's samples around their mean during that second, in m/s^2 and rad/s: 0 at rest, rising with vibration), `acc_peak=` (largest single deviation, shows knocks), and what the scene offered before any cap or ignore rule: `depth_n=` corners with a stereo depth, `depth_min=` and `depth_med=` in metres, `near3m=` nearer than 3 m, `below2px=` with less than 2 px disparity (beyond about 16 m).

`TRACK stereo=` is still the number of corners sent **with** depth; `left_only=` is the number sent without; `subpixel=` shows the mode actually in use; `disparity_range=` must stay 0 (it counts disparity values the mode cannot produce). VINS must be built from the matching patch set: an older VINS rejects packets that contain left-only corners.

### Exposure in the log

`TRACK` ends with `exposure_ms=` and `iso=`: the exposure time and sensor gain of the most recent frame, as the camera reports them with the depth frame. A long exposure smears corners while the camera turns (10 ms at 60 deg/s is about 4 pixels with this lens). Indoors the camera chose about 10 ms (logs of 7 Dec 2026); in daylight 0.2 ms (flight of 8 Dec 2026). `iso` reads 0 if the device does not pass the value on.

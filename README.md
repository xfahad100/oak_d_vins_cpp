An utility processing features tracking data from a Luxonis OAK-D camera and sending them to a modified version of VINS-Fusion. See https://ardupilot.org/copter/docs/common-vio-oak-d.html

## Status of this branch (`apm_wiki_vnav`, 11 Dec 2026)

Used with the matching branches of [VINS-Fusion](https://github.com/xfahad100/VINS-Fusion/tree/apm_wiki_vnav) and [mavlink-udp-proxy](https://github.com/xfahad100/mavlink-udp-proxy/tree/apm_wiki_vnav). Hardware used: OAK-D-PRO on a Raspberry Pi 4.

Run: `./feature_tracker config/tracker.conf`. Tests without a camera: `sh tests/run.sh`.

### What was improved

| Area | Change | Setting |
|---|---|---|
| Geometry | **Focal length of the rectified picture can be set.** The computed value (266 px) was wrong for this camera; about 400 px is right. With 266 px every angle was 1.5 times too large for VINS and turning broke the estimate | `rectified_focal_px` |
| Output | Protocol v2 packets (IMU, corners, status) with sequence and sensor time; gyro interpolated to the accelerometer's time; expired data rejected | |
| Stereo | The right-image position comes from the left-right-checked disparity, so no second corner detection is needed | |
| Far scenes | Sub-pixel disparity (1/8 px); corners without depth are sent too | `left_only_max` |
| Load | At most a set number of corners per frame, those with depth first | `max_corners_sent` |
| False corners | Corners at the picture edge can be left out (a corner on the black rectification strip read 0.27 m in flight); optional rules for near and bottom corners | `ignore_border_px`, `ignore_nearer_than_m`, `ignore_bottom_px` |
| Logs | One log file per run. `TRACK` once a second: corner counts, survival, depth of the scene, IMU vibration (`acc_shake`, `gyro_shake`), exposure (`exposure_ms`, `iso`) | `log_*` |
| Preview | MJPEG preview on port 8080 from its own thread, so a slow viewer cannot delay tracking | `preview_port` |
| Calibration | The device calibration is written to JSON at start | `calibration_report_json` |

### Current limitations

- **The focal length is an estimate.** 400 px is within 400-436 px by recalculation from the calibration data, and fits what VINS estimates by itself. Why the built-in calculation gives 266 px is not found. The principal point and the calibration report still use the computed values.
- **Late IMU samples are dropped.** Samples older than 0.1 s are thrown away. When the Pi stalls (0.6-2 s, at some point in the first 3 minutes after power-on) this leaves a hole in the IMU data and VINS resets. Passing the late samples on would avoid the reset; not done yet.
- **Exposure is automatic.** Indoors the camera chose about 10 ms, which smears corners by about 4 px at 60 deg/s. There is no setting to cap it. In daylight it was 0.2 ms.
- **Fast turns.** In hand tests most corners were lost above about 130 deg/s, and in one indoor test already at 60-75 deg/s.
- **Depth range.** No depth nearer than about 0.3 m (95 px disparity). Far away the error grows with the square of distance: about 0.2 m at 5 m, 1.2 m at 12 m, 3 m at 20 m (for 0.25 px).
- **Scenes not tested:** glass and mirrors (the depth is that of the reflection), repeating patterns such as rows of identical windows, water or spray on the lens, low light outdoors.
- **One camera model.** Another device than the configured OAK-D-PRO is rejected. The IMU axis mapping is the nominal one; the device stores no IMU extrinsics.
- It builds only where DepthAI is installed; the tests in `tests/` cover the parts that need no camera.

Tested so far: bench tests by hand and one outdoor flight of 32 s (8 Dec 2026; 7 s of hover with position hold, ended by a serial-link dropout, not by the estimator). That is not flight qualification.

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
    ./feature_tracker config/tracker.conf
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

### Focal length of the rectified picture (`rectified_focal_px`)

The tracker turns pixel positions into directions for VINS with the focal length of the rectified picture. It works this value out from the device calibration (`rectified f=` in the start-up log). On the OAK-D-PRO used here that gives 266 px on the Pi, which cannot be right: the lens sees about 77 degrees across (raw focal length 399 px at 640x400) and the rectified picture has no black border.

`rectified_focal_px` (`0` = off) replaces the computed value; `focal length used f=` in the start-up log shows what is in effect. With 266 px, VINS saw every angle about 1.5 times too large: it lost its tilt within 1-2 s of a 60 deg/s turn, and when allowed to estimate the camera-to-IMU placement itself it put the camera 0.84 m in front of the IMU. With 400 px that placement came out at 0.03 m, the camera spacing at 0.073-0.075 m (real: 0.075 m), and hand turns up to 150 deg/s held (bench tests of 7 Dec 2026).

Open points: 400 is an estimate (redoing the calculation from the calibration data gives 400-436); the cause of the wrong computed value is not found; the principal point and the calibration report still come from the computed values.

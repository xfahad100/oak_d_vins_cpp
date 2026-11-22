# OAK-D Pro tracker changes

Based on apm_wiki 378f40fc, with the user's port-8080 MJPEG preview retained. Build
as a native CMake project against DepthAI 2.25, OpenCV4 and pthread. Run:

```
feature_tracker /absolute/path/config/tracker.conf
```

The tracker sends protocol-v2 IMU, stereo features and sensor status to matching
VINS. It uses bounded owned sequence/time groups, rejects expired data, validates
every stereo association with fresh disparity, interpolates gyro to acceleration
capture time and checks velocity intervals. Rates/latency/features/drops are logged.
The camera calibration is exported to JSON for mounting/extrinsic verification.

The configured Pro IMU rotation preserves apm_wiki's (-z,-y,-x) mapping; verify
it physically. SDK exposure-midpoint correction is configurable. A different device
model is rejected. JPEG encoding and clients run in a separate bounded preview
worker. This apm_wiki implementation does not depend on ROS.

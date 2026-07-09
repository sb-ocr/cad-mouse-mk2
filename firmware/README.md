A change to the CAD-Mouse-MK2 using unscented Kalman filter (UKF) for motion processing built with [Claude](https://claude.com/claude-code).

The motion processing is a UKF that estimates the physical pose of the knob — translation in mm, rotation in radians — from the 9 magnetic field readings, using an analytic point-dipole model of the three magnet stacks. The 1/r³ field nonlinearity and the coupling between axes live in the model, so there are no per-axis gain hacks, sign-fix tables, or de-bleed heuristics; the estimated pose is mapped to HID axis values only at the output stage.

Tuning lives in [`Config.h`](include/Config.h):

```cpp
// Responsiveness vs smoothness
const float UKF_Q_T = 20.0;   // mm^2/s  — how fast translation may move
const float UKF_Q_R = 0.2;    // rad^2/s — how fast rotation may move
const float UKF_R_XY = 0.1;   // mT^2 — sensor noise, higher = smoother
const float UKF_R_Z = 0.3;

// Feel: dead zones and travel scales in physical units
const float UKF_DEAD_T = 0.05;   // mm
const float UKF_DEAD_R = 0.005;  // rad
const float UKF_SCALE_T = 1.2;   // mm to reach ~76% output
const float UKF_SCALE_R = 0.06;  // rad to reach ~76% output
// Tz is split per direction (the spring makes upward travel shorter);
// smaller = more sensitive
const float UKF_SCALE_TZ_UP = 0.8;    // mm, knob pulled up
const float UKF_SCALE_TZ_DOWN = 1.2;  // mm, knob pushed down
const float UKF_CURVE_EXP = 3.0; // 1.0 linear, 3.0 fine control near centre

// Direction fixes: flip an entry if an axis feels mirrored
const float UKF_SIGN_AXIS[6] = {+1, -1, -1, +1, -1, -1};
```

**Calibration:** on every startup zero (200 samples at rest) the filter fits the sign and per-stack magnitude of the magnet dipole moments from the rest field and absorbs sensor offsets into per-channel biases. Flipped magnet stacks are therefore handled automatically by the model; `MAGNET_POLARITY` additionally corrects the raw frame for the sensors.

**Geometry** comes from CAD and only needs changing if the mechanical design changes: sensor circle radius 16.5&nbsp;mm, effective dipole centre 8.412&nbsp;mm above each sensor at rest (`UKF_SENSOR_RADIUS`, `UKF_REST_HEIGHT`). Rotations are modelled about `UKF_PIVOT_Z`; raise it toward the knob's physical pivot if tilting bleeds into translation output.

⚠️ Refer to the video at [6:23](https://youtu.be/62xlzGs8LXA?si=ld2shDCaTxOLIGB8&t=383) for a demo of driver support. Related settings can be found commented in [`platformio.ini`](../platformio.ini).

**Sensor layout** (order in the raw array):
- `mag1` = bottom
- `mag2` = top left
- `mag3` = top right

**Native simulation:** [`test/native_ukf_sim.cpp`](test/native_ukf_sim.cpp) runs the production filter against synthetic dipole-field data (with moment mismatch, sensor offsets, and datasheet noise) on a desktop machine, no PlatformIO required:

```sh
cd firmware
c++ -O2 -std=c++17 -I include -I test/native \
    test/native_ukf_sim.cpp src/controllers/MotionController.cpp -o ukf_sim
./ukf_sim
```

It checks rest silence, per-axis response signs, cross-axis bleed, and recovery after release — useful before flashing when changing the filter or its tuning.

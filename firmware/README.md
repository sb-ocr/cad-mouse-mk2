You can customize several variables to tune gains, smoothing, and deadzones for all six axes.
Most of these settings are defined in [`Config.h`](include/Config.h) and are the main place to adjust the overall feel of the device.

```cpp
// Gains and sign fixes
const float GAIN_T[3] = {28.0, 28.0, 24.0};
const float GAIN_R[3] = {18.0, 18.0, 20.0};
const int SIGN_AXIS[6] = {-1, +1, -1, +1, +1, +1};

// Dead zones
const float DEAD_T = 16.0;
const float DEAD_R = 20.0;

// Smoothing
const float SMOOTH_TAU_S = 0.08;
```

⚠️ Refer to the video at [6:23](https://youtu.be/62xlzGs8LXA?si=ld2shDCaTxOLIGB8&t=383) for a demo of driver support. Related settings can be found commented in[`platformio.ini`](../platformio.ini).

⚠️ As mentioned in the video, the motion processing still needs work and may eventually be replaced entirely. This is beyond me for now, so contributions and improvements are welcome.

There is bleed between the axis due to the way each of them is calculated independently. This implementation also assumes the readings from the sensors are linear, which is not true.

If you want to experiment with different motion processing approaches, you can modify the [`MotionController`](src/controllers/MotionController.cpp). The current implementation is as follows:

**Sensor layout:**
- `mag1` = bottom
- `mag2` = top left
- `mag3` = top right

```
Tx = (mag1x + mag2x + mag3x) / 3
Ty = (mag1y + mag2y + mag3y) / 3
Tz = (mag1z + mag2z + mag3z) / 3

Rx = sqrt(3) * (mag2z + mag3z - 2 * mag1z) / 3
Ry = mag3z - mag2z
Rz = sum_i (posXi * magYi - posYi * magXi)
```
- `Tx`, `Ty`, `Tz`: average of all three sensors
- `Ry`: left-right z difference across the top edge
- `Rx`: top pair versus bottom, scaled for the triangle geometry
- `Rz`: twist estimate from the x/y sensor positions

### Motion filtering

Once the raw per-axis values above are computed, they still need dead-zoning and smoothing before
being sent over HID. [`MotionController`](include/controllers/MotionController.h) ships two
interchangeable implementations, selected at compile time via the `MOTION_USE_LEGACY_FILTER` macro
in [`MotionController.h`](include/controllers/MotionController.h):

- `0` (default): hysteresis dead-zone + One Euro filter, described below.
- `1`: the original fixed dead-zone + fixed-tau lowpass, kept for fallback/reference.

**Hysteresis (Schmitt-trigger) dead-zone.** The legacy implementation zeroes an axis below a single
threshold (`DEAD_T`/`DEAD_R`) and passes it through unchanged above it. A signal hovering right at
that threshold flickers on/off every frame. The new implementation uses two thresholds instead: it
only *engages* once the signal exceeds `dead * DEAD_HYSTERESIS_RATIO`, and only *releases* once it
drops back below `dead`. This removes the boundary chatter and is applied before filtering, so noise
under the low threshold never enters the smoothing filter in the first place.

**One Euro filter.** The legacy lowpass uses one fixed time constant (`SMOOTH_TAU_S`) for every
speed of motion, forcing a tradeoff between jitter suppression at rest and lag during fast moves. The
[One Euro filter](https://cristal.univ-lille.fr/~casiez/1euro/) (Casiez et al.) instead estimates how
fast the signal is currently changing and derives its cutoff frequency from that: slow/stationary
signals get a low cutoff (heavy smoothing, less jitter), fast-moving signals get a higher cutoff
(less lag). It's tuned per axis group with `ONEEURO_MINCUTOFF_T/R` (cutoff at zero speed),
`ONEEURO_BETA_T/R` (how much speed increases the cutoff), and `ONEEURO_DCUTOFF` (smoothing applied
to the speed estimate itself).

### Idle baseline drift compensation

Neither filter above can remove slow drift in the neutral (rest) position, because a lowpass filter
by definition only attenuates fast changes — a slow thermal/magnetic drift in the Hall sensors is a
low-frequency signal that passes through unchanged, eventually pushing an axis output past the dead
zone even with the hand off the device.

To fix this at the source rather than mask it with a wider dead zone, [`SensorController::relaxBaseline`](src/controllers/SensorController.cpp)
slowly nudges the calibrated `baseline_` toward the current raw sensor reading, using a slow
exponential blend (`BASELINE_RELAX_TAU_S`, 30s by default). It's called from
[`IdleState::runMotionPipeline`](src/states/IdleState.cpp) only on frames where
`MotionController::hasMotionActivity()` is false, so it only ever tracks genuine rest-state drift and
can never absorb real, deliberate motion.

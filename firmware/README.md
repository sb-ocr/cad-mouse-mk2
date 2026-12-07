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

## Runtime settings and ambient lighting

The values above are the factory defaults. Gains, dead zones, smoothing, the sleep timeout and the LED effect can also be changed at runtime over the USB serial port and saved to flash, either with the GUI in [`tools/configurator`](../tools/configurator) or by sending text commands (`get`, `set <key> <value>`, `save`, ...) from any serial terminal. See [`Settings.h`](include/Settings.h) and [`ConfigController.h`](include/controllers/ConfigController.h).

The LED ring shows an idle animation in the base colour (static, plasma or breathing) and reacts to the input: tilting lights up the side the knob is tilted to, twisting runs a comet around the ring at a speed that follows the twist, pushing/pulling tints or pulses the ring and the buttons flash their side. Styles, colours and strengths are runtime settings; the defaults are in [`Config.h`](include/Config.h) (`LED_*`). See [`tools/configurator`](../tools/configurator/README.md) for details.

The LED animation runs on the RP2040's second core (`loop1()` in [`main.cpp`](src/main.cpp)), so it refreshes at a steady ~375 Hz independent of the sensor loop.

`MOTION_TO_*` in `Config.h` map the six motion axes to physical directions for the LED reactions. They were fitted to recorded gestures on one MK2; sliding the knob produces almost the opposite sensor signal of tilting it the same way, so the reactions follow the tilt direction by default.

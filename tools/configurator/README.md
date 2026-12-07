# CAD Mouse MK2 Configurator

A small desktop GUI to change the device settings over USB without
recompiling the firmware:

- **Lighting**: idle animation (static, plasma or breathing) in the base
  colour, brightness, speed, depth, and the ring orientation wizard
- **Reactions**: style, colour and strength for each kind of input (see below)
- **Motion**: gains for all six axes, dead zones, smoothing, with a live view of
  the axis output
- **Device**: sleep timeout, recalibration, factory defaults

Changes are applied immediately. Press **Save to device** to keep them after a
power cycle (they are stored in flash).

## Run

Requires Python 3.8+ with Tk (included in the python.org installers).

```sh
python -m pip install -r requirements.txt
python cadmouse_configurator.py
```

The device is detected automatically by its USB IDs. Close the configurator
before using another serial monitor, only one program can open the port.

## Reactions

| Input | Styles | Settings |
| --- | --- | --- |
| Tilt (or slide) | Glow, Spot, Gauge | colour, strength, width, follow slide instead of tilt |
| Twist | Comet, Stripes, Turn pattern | colour, strength, speed (rev/s at full twist), tail length, count |
| Push / pull | Tint, Pulse | colour, strength |
| Buttons | Flash ring, Flash side | colour |

The twist comet runs around the ring in the direction of the twist, at a
speed proportional to how far the knob is twisted, and stops when released.
*Fade in* sets how quickly reactions appear, *Fade out* how long they linger.
Turning every style off and the idle animation to *Static* gives a solid
colour like the original firmware (mixed colours look slightly different,
because the LED output is now gamma corrected).

Sliding the knob produces almost the opposite sensor signal of tilting it the
same way, so the device cannot tell the two apart. The light follows the tilt
direction by default; tick *Follow slide direction* if you mostly slide.

### Ring orientation

The reactions need to know where each LED sits. Click **Find orientation...**
on the Lighting tab: two LEDs light up in turn and you click their positions.

## Serial protocol

The GUI is only a front end for a line based protocol on the USB serial port
(115200 baud), so the settings can also be changed from any serial terminal:

| Command | Reply |
| --- | --- |
| `get` | `@cfg {...}` all settings as JSON |
| `set <key> <value>` | `@ok <key> <value>`, colours as `RRGGBB` |
| `save` / `load` | persist to / reload from flash |
| `defaults` | factory defaults (not saved) |
| `cal` | recalibrate the rest position |
| `info` | firmware version and LED count |
| `led_test <n>` | light only LED n (`-1` = normal) |

Errors are reported as `@err <message>`. Telemetry lines (when enabled) start
with `>` and use the Teleplot format.

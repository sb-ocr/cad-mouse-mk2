#!/usr/bin/env python3
"""CAD Mouse MK2 configurator.

Small Tk GUI that talks to the firmware's serial configuration protocol
(see firmware/include/controllers/ConfigController.h). Every change is applied
to the device immediately; "Save to device" stores it in flash.

Requires Python 3.8+ with Tk and pyserial (pip install pyserial).
"""

import json
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import colorchooser, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - shown to the user instead
    serial = None

BAUD = 115200

# USB IDs the device may enumerate with: Seeed XIAO RP2040, the plain
# Raspberry Pi RP2040 IDs, and 3Dconnexion's VID for builds that set it in
# platformio.ini (see the commented usb_vid lines there).
KNOWN_VIDS = {0x256F, 0x2886, 0x2E8A}

AXES = ["X", "Y", "Z", "Rx", "Ry", "Rz"]
AXIS_LIMIT = 350.0
COLOR_KEYS = ("color", "dir_color", "twist_color", "push_color", "button_color")
REACTION_COLOR_KEYS = COLOR_KEYS[1:]

# key, label, min, max, resolution, unit
IDLE_SLIDERS = [
    ("brightness", "Brightness", 0, 255, 1, ""),
    ("speed", "Speed", 0, 10, 0.05, "x"),
    ("depth", "Depth", 0, 1, 0.01, ""),
    ("detail", "Plasma detail", 0, 1, 0.01, ""),
]

MOTION_SLIDERS = [
    ("gain_tx", "Gain X", 0, 120, 0.5, ""),
    ("gain_ty", "Gain Y", 0, 120, 0.5, ""),
    ("gain_tz", "Gain Z", 0, 120, 0.5, ""),
    ("gain_rx", "Gain Rx", 0, 120, 0.5, ""),
    ("gain_ry", "Gain Ry", 0, 120, 0.5, ""),
    ("gain_rz", "Gain Rz", 0, 120, 0.5, ""),
    ("dead_t", "Dead zone translation", 0, 100, 0.5, ""),
    ("dead_r", "Dead zone rotation", 0, 100, 0.5, ""),
    ("smooth", "Smoothing", 0, 0.5, 0.005, "s"),
]

# Reaction groups: title, style key, style names, colour key, sliders
REACTIONS = [
    ("Tilt / slide", "dir_style", ["Off", "Glow", "Spot", "Gauge"], "dir_color", [
        ("dir_gain", "Strength", 0, 5, 0.05, "x"),
        ("dir_width", "Width", 0, 1, 0.01, ""),
    ]),
    ("Twist", "twist_style", ["Off", "Comet", "Stripes", "Turn pattern"], "twist_color", [
        ("twist_gain", "Strength", 0, 5, 0.05, "x"),
        ("twist_speed", "Speed", 0, 5, 0.05, "rev/s"),
        ("twist_tail", "Tail length", 0.2, 6, 0.1, "LEDs"),
        ("twist_count", "Count", 1, 4, 1, ""),
    ]),
    ("Push / pull", "push_style", ["Off", "Tint", "Pulse"], "push_color", [
        ("push_gain", "Strength", 0, 5, 0.05, "x"),
    ]),
    ("Buttons", "button_style", ["Off", "Flash ring", "Flash side"], "button_color", []),
]

COLOR_PRESETS = ["0000FF", "00A0FF", "00FFB0", "00FF00", "8000FF",
                 "FF00A0", "FF0000", "FF6000", "FFC000", "FFFFFF"]


class DeviceLink:
    """Serial connection with a reader thread that queues incoming lines."""

    def __init__(self):
        self.port = None
        self.lines = queue.Queue()
        self._lock = threading.Lock()
        self._stop = None

    @property
    def connected(self):
        return self.port is not None and self.port.is_open

    def open(self, name):
        self.close()
        self.port = serial.Serial(name, BAUD, timeout=0.1)
        self.port.dtr = True
        # Each connection gets its own port object and stop flag, so a reader
        # thread of an earlier connection can never read from a new one.
        self._stop = threading.Event()
        threading.Thread(target=self._read_loop, args=(self.port, self._stop),
                         daemon=True).start()

    def close(self):
        if self._stop is not None:
            self._stop.set()
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = None

    def send(self, line):
        if not self.connected:
            return
        with self._lock:
            try:
                self.port.write((line + "\n").encode("ascii"))
            except Exception as exc:
                self.lines.put(f"@disconnected {exc}")
                self.close()

    def _read_loop(self, port, stop):
        buf = b""
        while not stop.is_set():
            try:
                chunk = port.read(256)
            except Exception as exc:
                if not stop.is_set():  # not a deliberate close
                    self.lines.put(f"@disconnected {exc}")
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.lines.put(raw.decode("ascii", "replace").strip())


class OrientationWizard(tk.Toplevel):
    """Lights LED 0 and LED 1 in turn; the user clicks where each one is."""

    SIZE = 260

    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("Find ring orientation")
        self.resizable(False, False)
        self.transient(app)
        self.angles = []
        self.text = tk.StringVar()
        ttk.Label(self, textvariable=self.text, wraplength=self.SIZE + 40,
                  justify="left", padding=10).pack()
        self.canvas = tk.Canvas(self, width=self.SIZE, height=self.SIZE,
                                bg="#1e1e1e", highlightthickness=0, cursor="hand2")
        self.canvas.pack(padx=10)
        self.canvas.bind("<Button-1>", self._on_click)
        ttk.Button(self, text="Cancel", command=self._finish).pack(pady=10)
        self.protocol("WM_DELETE_WINDOW", self._finish)
        self._draw()
        self._step()

    def _step(self):
        index = len(self.angles)
        self.app.link.send(f"led_test {index}")
        self.text.set(f"Step {index + 1} of 2: one LED on the device is lit white. "
                      "Click its position on the ring below. The ring is seen from "
                      "above, with the side facing away from you at the top.")

    def _draw(self):
        c = self.canvas
        c.delete("all")
        s = self.SIZE
        r = s * 0.36
        cx = cy = s / 2
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#666", width=14)
        c.create_text(cx, 14, text="back (away from you)", fill="#aaa")
        c.create_text(cx, s - 14, text="front (towards you)", fill="#aaa")
        c.create_text(14, cy, text="L", fill="#aaa")
        c.create_text(s - 14, cy, text="R", fill="#aaa")
        for i, a in enumerate(self.angles):
            x = cx + r * math.sin(math.radians(a))
            y = cy - r * math.cos(math.radians(a))
            c.create_oval(x - 9, y - 9, x + 9, y + 9, fill="#ffffff")
            c.create_text(x, y, text=str(i))

    def _on_click(self, event):
        cx = cy = self.SIZE / 2
        angle = math.degrees(math.atan2(event.x - cx, cy - event.y)) % 360
        self.angles.append(angle)
        self._draw()
        if len(self.angles) < 2:
            self._step()
            return
        a0, a1 = self.angles
        step = (a1 - a0 + 180) % 360 - 180
        direction = 1 if step >= 0 else -1
        self.app.set_orientation(round(a0, 1), direction)
        self._finish()

    def _finish(self):
        self.app.link.send("led_test -1")
        self.destroy()


class Configurator(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("CAD Mouse MK2 Configurator")
        self.minsize(600, 640)

        self.link = DeviceLink()
        self.vars = {}           # key -> tk variable
        self.value_labels = {}   # key -> (label, resolution, unit)
        self.color_swatches = {}
        self._applying = False   # True while updating widgets from the device
        self._pending = {}       # key -> after() id for debounced sends
        self.axis_values = [0.0] * 6
        self.dirty = False
        self._last_sleep = None

        self._build_ui()
        self.refresh_ports(auto_connect=True)
        self.after(30, self._poll_lines)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---------------------------------------------------------------- UI
    def _build_ui(self):
        top = ttk.Frame(self, padding=(10, 10, 10, 4))
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=34,
                                     state="readonly")
        self.port_box.pack(side="left", padx=6)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.connect_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.connect_btn.pack(side="left", padx=6)
        self.status_var = tk.StringVar(value="Not connected")
        ttk.Label(top, textvariable=self.status_var, foreground="#666").pack(
            side="left", padx=6)

        notebook = ttk.Notebook(self)
        notebook.pack(fill="both", expand=True, padx=10, pady=6)
        notebook.add(self._build_light_tab(notebook), text="Lighting")
        notebook.add(self._build_reactions_tab(notebook), text="Reactions")
        notebook.add(self._build_motion_tab(notebook), text="Motion")
        notebook.add(self._build_device_tab(notebook), text="Device")

        bottom = ttk.Frame(self, padding=(10, 0, 10, 10))
        bottom.pack(fill="x")
        ttk.Button(bottom, text="Save to device", command=self.save).pack(side="right")
        ttk.Button(bottom, text="Reload from device",
                   command=lambda: self.link.send("load")).pack(side="right", padx=6)
        self.dirty_var = tk.StringVar()
        ttk.Label(bottom, textvariable=self.dirty_var, foreground="#b06000").pack(
            side="left")

    def _slider(self, parent, row, key, label, lo, hi, res, unit):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
        var = tk.DoubleVar(value=lo)
        self.vars[key] = var
        scale = ttk.Scale(parent, from_=lo, to=hi, variable=var, length=280,
                          command=lambda _v, k=key, r=res: self._on_slider(k, r))
        scale.grid(row=row, column=1, sticky="ew", padx=8)
        value = ttk.Label(parent, width=10, anchor="e")
        value.grid(row=row, column=2, sticky="e")
        self.value_labels[key] = (value, res, unit)

    def _radio_row(self, parent, row, key, label, names):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
        self.vars[key] = tk.IntVar(value=0)
        frame = ttk.Frame(parent)
        frame.grid(row=row, column=1, columnspan=2, sticky="w", padx=8)
        for value, text in enumerate(names):
            ttk.Radiobutton(frame, text=text, value=value, variable=self.vars[key],
                            command=lambda k=key: self.send_set(k, self.vars[k].get())
                            ).pack(side="left", padx=(0, 10))

    def _color_row(self, parent, row, key, label):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
        frame = ttk.Frame(parent)
        frame.grid(row=row, column=1, columnspan=2, sticky="w", padx=8)
        swatch = tk.Label(frame, width=5, relief="groove", bg="#000000", cursor="hand2")
        swatch.pack(side="left")
        swatch.bind("<Button-1>", lambda _e, k=key: self.pick_color(k))
        self.color_swatches[key] = swatch
        self.vars[key] = tk.StringVar(value="000000")
        ttk.Button(frame, text="Pick...", width=7,
                   command=lambda k=key: self.pick_color(k)).pack(side="left", padx=6)
        for hexcode in COLOR_PRESETS:
            b = tk.Label(frame, width=2, bg="#" + hexcode, relief="raised",
                         cursor="hand2")
            b.pack(side="left", padx=1)
            b.bind("<Button-1>", lambda _e, k=key, h=hexcode: self.set_color(k, h))

    def _build_light_tab(self, parent):
        tab = ttk.Frame(parent, padding=10)
        tab.columnconfigure(1, weight=1)
        self._radio_row(tab, 0, "effect", "Idle animation", ["Static", "Plasma", "Breathe"])
        self._color_row(tab, 1, "color", "Base colour")
        for i, spec in enumerate(IDLE_SLIDERS):
            self._slider(tab, 2 + i, *spec)

        row = 2 + len(IDLE_SLIDERS)
        ttk.Separator(tab).grid(row=row, column=0, columnspan=3, sticky="ew", pady=10)
        ttk.Label(tab, text="Ring orientation").grid(row=row + 1, column=0, sticky="w")
        orient = ttk.Frame(tab)
        orient.grid(row=row + 1, column=1, columnspan=2, sticky="w", padx=8)
        ttk.Button(orient, text="Find orientation...",
                   command=self.open_wizard).pack(side="left")
        self.orient_var = tk.StringVar()
        ttk.Label(orient, textvariable=self.orient_var, foreground="#666").pack(
            side="left", padx=10)
        self.vars["led_angle"] = tk.DoubleVar(value=0)
        self.vars["led_dir"] = tk.IntVar(value=1)
        ttk.Label(tab, foreground="#666", wraplength=520, justify="left",
                  text="The orientation tells the reactions where each LED sits. "
                       "Run \"Find orientation\" once per device: it lights two LEDs "
                       "and you click where they are.").grid(
            row=row + 2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        return tab

    def _build_reactions_tab(self, parent):
        tab = ttk.Frame(parent, padding=10)
        tab.columnconfigure(0, weight=1)
        for g, (title, style_key, names, color_key, sliders) in enumerate(REACTIONS):
            frame = ttk.LabelFrame(tab, text=title, padding=(8, 4))
            frame.grid(row=g, column=0, sticky="ew", pady=4)
            frame.columnconfigure(1, weight=1)
            self._radio_row(frame, 0, style_key, "Style", names)
            self._color_row(frame, 1, color_key, "Colour")
            for i, spec in enumerate(sliders):
                self._slider(frame, 2 + i, *spec)
            if style_key == "dir_style":
                # Sliding reads as the opposite tilt on this hardware, so the
                # user picks which of the two the light should follow.
                self.vars["dir_follow"] = tk.IntVar(value=0)
                ttk.Checkbutton(frame, text="Follow slide direction instead of tilt",
                                variable=self.vars["dir_follow"],
                                command=lambda: self.send_set(
                                    "dir_follow", self.vars["dir_follow"].get())
                                ).grid(row=2 + len(sliders), column=0, columnspan=3,
                                       sticky="w", pady=(2, 0))

        common = ttk.Frame(tab, padding=(0, 6, 0, 0))
        common.grid(row=len(REACTIONS), column=0, sticky="ew")
        common.columnconfigure(1, weight=1)
        self._slider(common, 0, "attack_ms", "Fade in", 5, 500, 1, "ms")
        self._slider(common, 1, "fade_ms", "Fade out", 20, 5000, 10, "ms")
        ttk.Button(common, text="Use the tilt colour for all reactions",
                   command=self.unify_colors).grid(row=2, column=0, columnspan=3,
                                                   sticky="w", pady=(6, 0))
        return tab

    def _build_motion_tab(self, parent):
        tab = ttk.Frame(parent, padding=10)
        tab.columnconfigure(1, weight=1)
        for i, spec in enumerate(MOTION_SLIDERS):
            self._slider(tab, i, *spec)

        row = len(MOTION_SLIDERS)
        live = ttk.LabelFrame(tab, text="Live output", padding=6)
        live.grid(row=row, column=0, columnspan=3, sticky="nsew", pady=(10, 0))
        tab.rowconfigure(row, weight=1)
        self.vars["telemetry"] = tk.IntVar(value=0)
        ttk.Checkbutton(live, text="Show live axes (enables telemetry on the device)",
                        variable=self.vars["telemetry"],
                        command=lambda: self.send_set(
                            "telemetry", self.vars["telemetry"].get())).pack(anchor="w")
        self.axis_canvas = tk.Canvas(live, height=150, bg="#1e1e1e",
                                     highlightthickness=0)
        self.axis_canvas.pack(fill="both", expand=True, pady=(6, 0))
        self.axis_canvas.bind("<Configure>", lambda _e: self._draw_axes())
        return tab

    def _build_device_tab(self, parent):
        tab = ttk.Frame(parent, padding=10)
        tab.columnconfigure(1, weight=1)
        ttk.Label(tab, text="Sleep after (minutes, 0 = never)").grid(
            row=0, column=0, sticky="w")
        self.vars["sleep_min"] = tk.IntVar(value=2)
        sp = ttk.Spinbox(tab, from_=0, to=1440, width=6,
                         textvariable=self.vars["sleep_min"],
                         command=self._send_sleep)
        sp.grid(row=0, column=1, sticky="w", padx=8)
        for event in ("<Return>", "<FocusOut>"):
            sp.bind(event, lambda _e: self._send_sleep())

        actions = ttk.Frame(tab)
        actions.grid(row=1, column=0, columnspan=2, sticky="w", pady=16)
        ttk.Button(actions, text="Recalibrate rest position",
                   command=lambda: self.link.send("cal")).pack(side="left")
        ttk.Button(actions, text="Factory defaults",
                   command=self.factory_defaults).pack(side="left", padx=8)

        self.info_var = tk.StringVar(value="")
        ttk.Label(tab, textvariable=self.info_var, foreground="#666").grid(
            row=2, column=0, columnspan=2, sticky="w")
        ttk.Label(tab, foreground="#666", wraplength=480, justify="left",
                  text="Changes are applied immediately but are lost on power-off "
                       "until you press \"Save to device\".").grid(
            row=3, column=0, columnspan=2, sticky="w", pady=(10, 0))
        return tab

    def _send_sleep(self):
        try:
            minutes = int(self.vars["sleep_min"].get())
        except (tk.TclError, ValueError):
            self.link.send("get")  # restore the device's value
            return
        minutes = max(0, min(1440, minutes))
        if minutes != self._last_sleep:
            self._last_sleep = minutes
            self.send_set("sleep_min", minutes)

    # ---------------------------------------------------------- serial
    def refresh_ports(self, auto_connect=False):
        if serial is None:
            return
        ports = list(list_ports.comports())
        labels = [f"{p.device} - {p.description}" for p in ports]
        self.port_box["values"] = labels
        preferred = next((l for p, l in zip(ports, labels) if p.vid in KNOWN_VIDS), None)
        if preferred:
            self.port_var.set(preferred)
        elif labels and not self.port_var.get():
            self.port_var.set(labels[0])
        if auto_connect and preferred and not self.link.connected:
            self.toggle_connect()

    def toggle_connect(self):
        if self.link.connected:
            self.link.close()
            self.connect_btn.config(text="Connect")
            self.status_var.set("Not connected")
            return
        label = self.port_var.get()
        if not label:
            messagebox.showwarning("No port", "No serial port selected.")
            return
        name = label.split(" - ")[0]
        try:
            self.link.open(name)
        except Exception as exc:
            messagebox.showerror("Connection failed", f"{name}: {exc}")
            return
        self.connect_btn.config(text="Disconnect")
        self.status_var.set(f"Connected to {name}")
        self.link.send("info")
        self.link.send("get")

    def send_set(self, key, value):
        if self._applying:
            return
        if key in COLOR_KEYS:
            text = value
        elif isinstance(value, float):
            text = f"{value:.4g}"
        else:
            text = str(value)
        self.link.send(f"set {key} {text}")
        if key != "telemetry":
            self._set_dirty(True)

    def _on_slider(self, key, res):
        value = round(round(self.vars[key].get() / res) * res, 4)
        self._update_value_label(key, value)
        if self._applying:
            return
        # Debounce: send at most every 40 ms per slider while dragging.
        if key in self._pending:
            return
        self._pending[key] = self.after(40, self._flush_slider, key, res)

    def _flush_slider(self, key, res):
        self._pending.pop(key, None)
        value = round(round(self.vars[key].get() / res) * res, 4)
        self.send_set(key, int(value) if res >= 1 else value)

    def _update_value_label(self, key, value):
        label, res, unit = self.value_labels[key]
        text = f"{int(round(value))}" if res >= 1 else f"{value:.2f}".rstrip("0").rstrip(".")
        label.config(text=f"{text} {unit}".strip())

    def pick_color(self, key):
        current = "#" + self.vars[key].get()
        _rgb, hexcode = colorchooser.askcolor(color=current, parent=self)
        if hexcode:
            self.set_color(key, hexcode.lstrip("#").upper())

    def set_color(self, key, hexcode):
        self.vars[key].set(hexcode)
        self.color_swatches[key].config(bg="#" + hexcode)
        self.send_set(key, hexcode)

    def unify_colors(self):
        hexcode = self.vars["dir_color"].get()
        for key in REACTION_COLOR_KEYS[1:]:
            self.set_color(key, hexcode)

    def open_wizard(self):
        if not self.link.connected:
            messagebox.showinfo("Not connected", "Connect to the device first.")
            return
        OrientationWizard(self)

    def set_orientation(self, angle, direction):
        self.vars["led_angle"].set(angle)
        self.vars["led_dir"].set(direction)
        self._update_orientation_text()
        self.send_set("led_angle", float(angle))
        self.send_set("led_dir", direction)

    def _update_orientation_text(self):
        angle = self.vars["led_angle"].get()
        direction = "clockwise" if self.vars["led_dir"].get() >= 0 else "anticlockwise"
        self.orient_var.set(f"LED 0 at {angle:.0f}°, numbered {direction}")

    def save(self):
        self.link.send("save")

    def factory_defaults(self):
        if messagebox.askyesno("Factory defaults",
                               "Load the firmware's default settings?\n"
                               "They are only stored after \"Save to device\"."):
            self.link.send("defaults")
            self._set_dirty(True)

    def _set_dirty(self, dirty):
        self.dirty = dirty
        self.dirty_var.set("Unsaved changes" if dirty else "")

    # ------------------------------------------------------ incoming data
    def _poll_lines(self):
        try:
            for _ in range(200):
                self._handle_line(self.link.lines.get_nowait())
        except queue.Empty:
            pass
        self.after(30, self._poll_lines)

    def _handle_line(self, line):
        if line.startswith(">"):
            name, _, value = line[1:].partition(":")
            if name in AXES:
                try:
                    self.axis_values[AXES.index(name)] = float(value)
                except ValueError:
                    return
                if name == "Rz":
                    self._draw_axes()
            return
        if line.startswith("@cfg "):
            try:
                self._apply_config(json.loads(line[5:]))
            except json.JSONDecodeError:
                pass
        elif line.startswith("@info "):
            try:
                info = json.loads(line[6:])
                self.info_var.set(f"Firmware {info.get('fw')}, {info.get('leds')} LEDs")
            except json.JSONDecodeError:
                pass
        elif line == "@ok save":
            self._set_dirty(False)
            self.status_var.set(self.status_var.get().split("  ")[0] + "  (saved)")
        elif line.startswith("@err"):
            self.status_var.set(line[1:])
        elif line.startswith("@disconnected"):
            self.connect_btn.config(text="Connect")
            self.status_var.set("Connection lost")

    def _apply_config(self, cfg):
        self._applying = True
        try:
            for key, value in cfg.items():
                var = self.vars.get(key)
                if var is None:
                    continue
                var.set(value)
                if key in COLOR_KEYS:
                    self.color_swatches[key].config(bg="#" + value)
                elif key in self.value_labels:
                    self._update_value_label(key, float(value))
                if key == "sleep_min":
                    self._last_sleep = int(value)
            self._update_orientation_text()
            self.update_idletasks()
        finally:
            self._applying = False

    def _draw_axes(self):
        c = self.axis_canvas
        c.delete("all")
        w = max(c.winfo_width(), 100)
        h = max(c.winfo_height(), 60)
        row_h = h / 6
        mid = 40 + (w - 50) / 2
        half = (w - 50) / 2
        for i, name in enumerate(AXES):
            y0 = i * row_h + 4
            y1 = (i + 1) * row_h - 4
            c.create_text(8, (y0 + y1) / 2, text=name, fill="#ddd", anchor="w")
            c.create_rectangle(40, y0, w - 10, y1, outline="#444")
            v = max(-1.0, min(1.0, self.axis_values[i] / AXIS_LIMIT))
            color = "#4aa3ff" if i < 3 else "#ff7a45"
            c.create_rectangle(mid, y0 + 2, mid + v * half, y1 - 2, fill=color, width=0)
            c.create_line(mid, y0, mid, y1, fill="#777")

    def _on_close(self):
        if self.dirty and self.link.connected:
            answer = messagebox.askyesnocancel(
                "Unsaved changes", "Save the current settings to the device first?")
            if answer is None:
                return
            if answer:
                self.link.send("save")
                time.sleep(0.3)
        self.link.send("led_test -1")
        self.link.close()
        self.destroy()


def main():
    if serial is None:
        root = tk.Tk()
        root.withdraw()
        messagebox.showerror("pyserial missing",
                             "Please install pyserial:\n\npython -m pip install pyserial")
        return
    Configurator().mainloop()


if __name__ == "__main__":
    main()

"""Hexapod control panel — connects over USB or Bluetooth and drives the robot.

Run:  python3 hexapod_gui.py
Deps: pip install pyserial      (tkinter ships with Python)

It watches for the robot appearing either on USB (Teensy) or as a paired HC-05
Bluetooth serial port, connects on its own, and keeps retrying if the link
drops. "Auto" prefers the cable when both are up, because USB is faster and far
more reliable than a 9600-baud radio. Everything it sends is one of the
single-character commands the firmware already understands -- there is no
separate protocol to keep in sync.

Bluetooth needs the HC-05 paired in macOS System Settings first; its serial port
only exists while the radio is powered and connected.

SAFETY
------
Connecting does NOT move anything. The firmware boots with every servo
unpowered, and this app never sends a mode command by itself; a servo is only
energized when you press a button.

While connected, the app sends a heartbeat ('H') a few times a second. The
firmware refuses WALK/AUTO without a fresh heartbeat, and if it stops for
longer than half a second -- app closed, cable pulled, laptop asleep -- the
robot zeroes its motion and holds a stance. Without that, a yanked cable used
to leave it walking away with nothing listening.

    STOP      zeroes motion, robot stays standing.   Also bound to Escape.
    POWER OFF cuts servo output entirely. The robot WILL settle/drop, so keep
              the chassis supported.

Requires the firmware that provides the 'H' heartbeat command. Older firmware
still drives fine, but you get no disconnect protection.
"""

import queue
import threading
import tkinter as tk
from tkinter import ttk, scrolledtext

import serial
import serial.tools.list_ports

USB_BAUD = 115200
BT_BAUD = 9600          # HC-05 factory default; must match BT_BAUD in the firmware

# Teensy boards enumerate under PJRC's USB vendor ID. Matching on the vendor
# rather than a device path means it works across reboots and USB ports, and
# never grabs some unrelated serial adapter.
TEENSY_VID = 0x16C0

# A paired HC-05 shows up as a /dev/cu.* named after the device. It only exists
# while the radio is powered and connected, which is why the app keeps scanning.
BT_NAME_HINTS = ("hc-05", "hc05", "hexapod")

HEARTBEAT_MS = 150      # firmware gives up at 500 ms, so ~3 misses of margin
PORT_SCAN_MS = 1000     # how often to look for the robot while disconnected
LOG_MAX_LINES = 500     # trimmed so a long session cannot eat memory


def find_links():
    """Return [(label, device, baud)] for every way we can reach the robot.

    USB is listed first: it is faster and more reliable, so when the robot is
    tethered we prefer the cable even if the radio is also up.
    """
    usb, bt = [], []
    for p in serial.tools.list_ports.comports():
        if p.vid == TEENSY_VID:
            usb.append((f"USB — {p.device.split('/')[-1]}", p.device, USB_BAUD))
            continue
        name = (p.device or "").lower()
        # Skip the Mac's own inbound-Bluetooth pseudo-port; it is not the robot.
        if "bluetooth-incoming" in name:
            continue
        if any(h in name for h in BT_NAME_HINTS):
            bt.append((f"Bluetooth — {p.device.split('/')[-1]}", p.device, BT_BAUD))
    return usb + bt


class SerialLink:
    """Owns the port. Reading happens on a thread; lines come back via a queue.

    tkinter is not thread-safe, so the reader never touches a widget -- it only
    puts text on the queue, and the GUI drains it from its own event loop.
    """

    def __init__(self):
        self.ser = None
        self.rx = queue.Queue()
        self._stop = threading.Event()
        self._thread = None

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send(self, ch):
        """Write one command character. Returns False if the link just died."""
        if not self.connected:
            return False
        try:
            self.ser.write(ch.encode())
            self.ser.flush()
            return True
        except (serial.SerialException, OSError):
            # Unplugged mid-write. Drop the port; the GUI will notice and rescan.
            self.close()
            return False

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(256)
            except (serial.SerialException, OSError, AttributeError, TypeError):
                self.rx.put("--- serial disconnected ---")
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.rx.put(line.decode("utf-8", "replace").rstrip("\r"))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Hexapod Control Panel")
        self.geometry("980x680")
        self.minsize(820, 560)

        self.link = SerialLink()
        self.port_name = None
        self._log_lines = 0
        self.pref_link = tk.StringVar(value="Auto")
        self._menu_labels = []

        self._build()
        self._bind_keys()

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(200, self._tick_ports)
        self.after(HEARTBEAT_MS, self._tick_heartbeat)
        self.after(50, self._tick_rx)

    # ── layout ───────────────────────────────────────────────────────────────

    def _build(self):
        self.columnconfigure(0, weight=0, minsize=330)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(1, weight=1)

        self._build_statusbar()

        left = ttk.Frame(self, padding=6)
        left.grid(row=1, column=0, sticky="nsew")
        self._build_stop(left)
        self._build_modes(left)
        self._build_drive(left)
        self._build_trim(left)

        right = ttk.Frame(self, padding=(0, 6, 6, 6))
        right.grid(row=1, column=1, sticky="nsew")
        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)
        self._build_diagnostics(right)
        self._build_log(right)

    def _build_statusbar(self):
        bar = ttk.Frame(self, padding=(8, 6))
        bar.grid(row=0, column=0, columnspan=2, sticky="ew")

        self.status_dot = tk.Canvas(bar, width=14, height=14, highlightthickness=0)
        self.status_dot.pack(side="left")
        self._dot = self.status_dot.create_oval(2, 2, 12, 12, fill="#c0392b", outline="")

        self.status_var = tk.StringVar(value="Looking for Teensy…")
        ttk.Label(bar, textvariable=self.status_var).pack(side="left", padx=8)

        self.link_var = tk.StringVar(value="")
        ttk.Label(bar, textvariable=self.link_var, foreground="#c0392b").pack(side="left")

        ttk.Label(bar, text="servos are unpowered until you pick a mode",
                  foreground="#666").pack(side="right")

        # Link picker. "Auto" prefers USB when tethered and falls back to the
        # radio; pin it explicitly to force one or the other.
        self.link_menu = ttk.OptionMenu(bar, self.pref_link, "Auto", "Auto")
        self.link_menu.pack(side="right", padx=8)
        ttk.Label(bar, text="Link:", foreground="#666").pack(side="right")

        ttk.Button(bar, text="Disconnect", width=11,
                   command=self._manual_disconnect).pack(side="right", padx=4)

    def _build_stop(self, parent):
        box = ttk.Frame(parent)
        box.pack(fill="x", pady=(0, 8))

        # tk.Button, not ttk: ttk on macOS ignores background colour, and the
        # stop control is the one thing that must be unmistakable.
        self.btn_stop = tk.Button(box, text="STOP  (Esc)", command=self.do_stop,
                                  bg="#c0392b", fg="white",
                                  activebackground="#e74c3c", activeforeground="white",
                                  font=("TkDefaultFont", 15, "bold"), height=2,
                                  relief="raised", bd=3)
        self.btn_stop.pack(fill="x")
        ttk.Label(box, text="zeroes motion — robot keeps standing",
                  foreground="#666").pack(anchor="w", pady=(2, 6))

        self.btn_power = tk.Button(box, text="POWER OFF SERVOS",
                                   command=lambda: self.send("0"),
                                   bg="#2c3e50", fg="white",
                                   activebackground="#34495e", activeforeground="white",
                                   font=("TkDefaultFont", 11, "bold"))
        self.btn_power.pack(fill="x")
        ttk.Label(box, text="cuts all servo output — the body will settle",
                  foreground="#666").pack(anchor="w", pady=(2, 0))

    def _build_modes(self, parent):
        box = ttk.LabelFrame(parent, text="Mode", padding=6)
        box.pack(fill="x", pady=4)
        for label, ch, hint in (
            ("Off",    "0", "servos unpowered"),
            ("Stance", "1", "stand and self-level"),
            ("Walk",   "2", "gait follows your commands"),
            ("Auto",   "6", "drives itself using range sensors"),
        ):
            row = ttk.Frame(box)
            row.pack(fill="x", pady=1)
            ttk.Button(row, text=label, width=8,
                       command=lambda c=ch: self.send(c)).pack(side="left")
            ttk.Label(row, text=hint, foreground="#666").pack(side="left", padx=6)

    def _build_drive(self, parent):
        box = ttk.LabelFrame(parent, text="Drive  (keyboard works too)", padding=6)
        box.pack(fill="x", pady=4)

        grid = ttk.Frame(box)
        grid.pack()
        # Laid out like the keys themselves so the mapping is obvious.
        pads = [
            ("↰ Q", "q", 0, 0), ("↑ W",  "w", 0, 1), ("↱ E", "e", 0, 2),
            ("← A", "a", 1, 0), ("ZERO", "x", 1, 1), ("→ F", "f", 1, 2),
            (      "", None, 2, 0), ("↓ S", "s", 2, 1), ("",   None, 2, 2),
        ]
        for text, ch, r, c in pads:
            if ch is None:
                continue
            ttk.Button(grid, text=text, width=7,
                       command=lambda x=ch: self.send(x)).grid(row=r, column=c, padx=2, pady=2)

        ttk.Label(box, text="W/S forward・back   A/F strafe   Q/E turn   X stop",
                  foreground="#666").pack(anchor="w", pady=(6, 0))
        ttk.Button(box, text="Show current commands",
                   command=lambda: self.send("p")).pack(fill="x", pady=(6, 0))

    def _build_trim(self, parent):
        box = ttk.LabelFrame(parent, text="Body height & trim", padding=6)
        box.pack(fill="x", pady=4)

        r1 = ttk.Frame(box); r1.pack(fill="x", pady=1)
        ttk.Label(r1, text="Height", width=8).pack(side="left")
        ttk.Button(r1, text="raise  U", width=9,
                   command=lambda: self.send("u")).pack(side="left", padx=2)
        ttk.Button(r1, text="lower  J", width=9,
                   command=lambda: self.send("j")).pack(side="left", padx=2)

        r2 = ttk.Frame(box); r2.pack(fill="x", pady=1)
        ttk.Label(r2, text="Tibia", width=8).pack(side="left")
        ttk.Button(r2, text="out  +", width=9,
                   command=lambda: self.send("+")).pack(side="left", padx=2)
        ttk.Button(r2, text="in  −", width=9,
                   command=lambda: self.send("-")).pack(side="left", padx=2)

        ttk.Label(box, text="trim applies to all six legs at once",
                  foreground="#666").pack(anchor="w", pady=(4, 0))
        ttk.Label(box, text="height limited to the reach-safe band (-110..-55mm)",
                  foreground="#666").pack(anchor="w")

    def _build_diagnostics(self, parent):
        box = ttk.LabelFrame(parent, text="Diagnostics", padding=6)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 6))

        ttk.Label(box, text="Support the chassis before running the motion tests.",
                  foreground="#a04000").pack(anchor="w", pady=(0, 4))

        row = ttk.Frame(box); row.pack(fill="x")
        for label, ch in (("Leg ID", "4"), ("Joint test", "5"),
                          ("Level test", "3"), ("Angles", "D")):
            ttk.Button(row, text=label, width=11,
                       command=lambda c=ch: self.send(c)).pack(side="left", padx=2)

        row2 = ttk.Frame(box); row2.pack(fill="x", pady=(4, 0))
        for label, ch in (("ToF status", "g"), ("ToF read", "G"),
                          ("ToF reinit", "T"), ("Capture 5s", "L")):
            ttk.Button(row2, text=label, width=11,
                       command=lambda c=ch: self.send(c)).pack(side="left", padx=2)

        row3 = ttk.Frame(box); row3.pack(fill="x", pady=(4, 0))
        ttk.Button(row3, text="Reset to neutral", width=17,
                   command=lambda: self.send("R")).pack(side="left", padx=2)
        ttk.Button(row3, text="Per-leg vx/vy", width=17,
                   command=lambda: self.send("v")).pack(side="left", padx=2)

        # The joint test and the swing test both ask for a leg number as a
        # second keystroke, so the leg buttons get their own shared row rather
        # than pretending one button is enough.
        row4 = ttk.Frame(box); row4.pack(fill="x", pady=(6, 0))
        ttk.Label(row4, text="Leg (joint / swing test):").pack(side="left")
        for i, name in enumerate(("LF", "LM", "LR", "RF", "RM", "RR")):
            ttk.Button(row4, text=name, width=4,
                       command=lambda d=str(i): self.send(d)).pack(side="left", padx=1)

        # Swing test settles which way the swing foot actually moves, which is
        # the open question blocking walking. It needs three keystrokes in
        # order: 7, then a leg from the row above, then 'y' to arm it.
        row5 = ttk.Frame(box); row5.pack(fill="x", pady=(6, 0))
        ttk.Button(row5, text="Swing test (7)", width=15,
                   command=lambda: self.send("7")).pack(side="left", padx=2)
        ttk.Button(row5, text="Confirm  y", width=11,
                   command=lambda: self.send("y")).pack(side="left", padx=2)
        ttk.Label(row5, text="7 → leg → y, then watch one foot for 12 s",
                  foreground="#666").pack(side="left", padx=6)

    def _build_log(self, parent):
        box = ttk.LabelFrame(parent, text="Robot output", padding=4)
        box.grid(row=1, column=0, sticky="nsew")
        box.rowconfigure(0, weight=1)
        box.columnconfigure(0, weight=1)

        self.log = scrolledtext.ScrolledText(box, wrap="none", height=10,
                                             font=("Menlo", 10), state="disabled")
        self.log.grid(row=0, column=0, sticky="nsew")
        self.log.tag_config("warn", foreground="#c0392b")
        self.log.tag_config("app", foreground="#2980b9")

        ctrl = ttk.Frame(box)
        ctrl.grid(row=1, column=0, sticky="ew", pady=(4, 0))
        ttk.Button(ctrl, text="Clear", command=self._clear_log).pack(side="left")
        self.autoscroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctrl, text="Auto-scroll",
                        variable=self.autoscroll).pack(side="left", padx=8)

    # ── behaviour ────────────────────────────────────────────────────────────

    def _bind_keys(self):
        # '7' and 'y' drive the single-leg swing test, which was added to the
        # firmware after this app was first written.
        for ch in "wsafqex01234567yRDgGTLupj+-":
            self.bind(f"<KeyPress-{ch}>", lambda e, c=ch: self.send(c))
        self.bind("<Escape>", lambda e: self.do_stop())
        # Arrow keys mirror WASD for anyone who reaches for them first.
        for key, ch in (("Up", "w"), ("Down", "s"), ("Left", "a"), ("Right", "f")):
            self.bind(f"<KeyPress-{key}>", lambda e, c=ch: self.send(c))

    def do_stop(self):
        self.send("x")
        self._log_line("STOP — motion zeroed", "app")

    def send(self, ch):
        if not self.link.connected:
            self._log_line(f"not connected — '{ch}' not sent", "warn")
            return
        if not self.link.send(ch):
            self._log_line("send failed — link dropped", "warn")
            self._set_disconnected()

    def _tick_ports(self):
        """Connect when the robot shows up; notice when it goes away."""
        if not self.link.connected:
            links = find_links()
            # Honour an explicit choice if that link is currently present,
            # otherwise take the best available (USB before Bluetooth).
            choice = None
            want = self.pref_link.get()
            if want != "Auto":
                choice = next((l for l in links if l[0] == want), None)
            if choice is None and want == "Auto":
                choice = links[0] if links else None

            self._refresh_link_menu(links)

            if choice:
                label, port, baud = choice
                try:
                    self.link.open(port, baud)
                    self.port_name = port
                    self.status_dot.itemconfig(self._dot, fill="#27ae60")
                    self.status_var.set(f"Connected — {label} @ {baud}")
                    self._log_line(f"connected to {port} at {baud} baud", "app")
                    if baud == BT_BAUD:
                        self._log_line(
                            "wireless link — long diagnostic dumps will be "
                            "truncated on purpose so the gait loop cannot stall",
                            "app")
                except (serial.SerialException, OSError) as e:
                    self.status_var.set(f"Found {label} but could not open it")
                    self._log_line(f"open failed: {e}", "warn")
            elif not links:
                self.status_var.set(
                    "Looking for robot — plug in USB, or power the HC-05")
        self.after(PORT_SCAN_MS, self._tick_ports)

    def _refresh_link_menu(self, links):
        """Keep the link dropdown showing what is actually reachable."""
        labels = ["Auto"] + [l[0] for l in links]
        if labels == self._menu_labels:
            return
        self._menu_labels = labels
        menu = self.link_menu["menu"]
        menu.delete(0, "end")
        for lbl in labels:
            menu.add_command(label=lbl,
                             command=lambda v=lbl: self.pref_link.set(v))
        if self.pref_link.get() not in labels:
            self.pref_link.set("Auto")

    def _set_disconnected(self):
        self.link.close()
        self.status_dot.itemconfig(self._dot, fill="#c0392b")
        self.status_var.set("Disconnected — looking for robot…")

    def _manual_disconnect(self):
        """Drop the link on purpose. Stop the robot first: once the heartbeat
        ends the firmware watchdog will halt it anyway, but not for half a
        second, and there is no reason to spend that time still walking."""
        if self.link.connected:
            self.link.send("x")
            self._log_line("disconnecting — sent STOP first", "app")
        self._set_disconnected()

    def _tick_heartbeat(self):
        # Silent: this is the only thing standing between a yanked cable and a
        # robot that keeps walking, so it must not depend on the user.
        if self.link.connected:
            if not self.link.send("H"):
                self._set_disconnected()
        self.after(HEARTBEAT_MS, self._tick_heartbeat)

    def _tick_rx(self):
        drained = 0
        while drained < 200:
            try:
                line = self.link.rx.get_nowait()
            except queue.Empty:
                break
            drained += 1
            tag = ""
            if any(w in line for w in ("LINK LOST", "WARN", "FAIL", "MISSING")):
                tag = "warn"
            self._log_line(line, tag)
            if "LINK LOST" in line:
                self.link_var.set("link dropped — robot stopped itself")
            elif "LINK: restored" in line:
                self.link_var.set("")
            if "--- serial disconnected ---" in line:
                self._set_disconnected()
        self.after(50, self._tick_rx)

    def _log_line(self, text, tag=""):
        self.log.configure(state="normal")
        self.log.insert("end", text + "\n", tag)
        self._log_lines += 1
        if self._log_lines > LOG_MAX_LINES:
            trim = self._log_lines - LOG_MAX_LINES
            self.log.delete("1.0", f"{trim + 1}.0")
            self._log_lines = LOG_MAX_LINES
        if self.autoscroll.get():
            self.log.see("end")
        self.log.configure(state="disabled")

    def _clear_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")
        self._log_lines = 0

    def _on_close(self):
        # Best effort: tell the robot to stop before we stop heartbeating. Even
        # if this never lands, the firmware watchdog catches it half a second
        # later -- this just makes the normal case immediate rather than delayed.
        if self.link.connected:
            self.link.send("x")
        self.link.close()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()

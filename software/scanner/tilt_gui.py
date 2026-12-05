"""Small manual control window for the tilt arm: `uv run scanner tilt-gui [--fake]`.

Safety rules it follows:
- It opens with torque OFF. Nothing moves until you press "Torque on -> go to level", which asks first,
  then lifts the arm slowly from wherever it is to 0 deg (level).
- The slider only sends a new goal when you let go of it (or press an arrow key), never while dragging.
- The slider runs over the hand-measured swing (servo.tilt_range in config.yaml) minus a margin at each end,
  so it can't drive the camera into the board or over the top.
- Space = hold here (stops at the current position, torque stays on). "Release torque" lets the arm go limp,
  so it will fall back onto the board: hold it first.
- "Set current position as level" re-zeroes: put the arm truly level (phone level), press it, and the present
  position becomes 0 deg. It is saved to config.yaml (tilt_center, and tilt_range shifted to match).
"""
import datetime
import re
import tkinter as tk
from tkinter import messagebox, ttk

from .hw import open_bus
from .hw.bus import TICKS
from .hw.servos import TiltAxis

MARGIN_DEG = 2.0       # kept clear of each end of the measured swing
POLL_MS = 100
LOAD_WARN = 70.0       # % of max torque
FIX_TOL = 0.3          # droop correction: aim for within this many degrees of the goal
FIX_MAX = 10.0         # never push the command more than this far past the goal
FIX_TRIES = 6          # corrections per move


class TiltGui:
    def __init__(self, root, cfg, fake=False, config_path=None):
        s = cfg["servo"]
        self.fake, self.config_path = fake, config_path
        lo, hi = s.get("tilt_range") or s["tilt_limits"]
        self.lo, self.hi = lo + MARGIN_DEG, hi - MARGIN_DEG
        self.bus = open_bus(cfg, fake)
        self.ax = TiltAxis(self.bus, s["tilt_id"], s["tilt_center"], s["tilt_direction"], (self.lo, self.hi))
        self.id, self.torque, self.goal = s["tilt_id"], False, None
        self.cmd = None                     # ticks actually commanded (goal + droop correction)
        self.last_p, self.still, self.fixes = None, 0, 0
        self.root = root
        root.title(f"Tilt arm (servo {self.id}{', SIMULATED' if fake else ''})")
        root.resizable(False, False)

        f = ttk.Frame(root, padding=12)
        f.grid()
        big = ("Segoe UI", 20, "bold")
        self.angle_txt = tk.StringVar(value="--")
        ttk.Label(f, text="Arm angle").grid(row=0, column=0, sticky="w")
        ttk.Label(f, textvariable=self.angle_txt, font=big).grid(row=0, column=1, sticky="w")
        self.status = tk.StringVar(value="Torque OFF: the arm is free. Nothing will move.")
        self.status_lbl = tk.Label(f, textvariable=self.status, fg="gray25", wraplength=420, justify="left")
        self.status_lbl.grid(row=1, column=0, columnspan=3, sticky="w", pady=(0, 8))

        # vertical slider: top = camera up (max), bottom = resting side (min)
        self.target = tk.DoubleVar(value=0.0)
        self.slider = tk.Scale(f, from_=self.hi, to=self.lo, resolution=0.5, orient="vertical", length=360,
                               variable=self.target, label="Goal (deg)", tickinterval=20, state="disabled")
        self.slider.grid(row=2, column=0, rowspan=8, padx=(0, 16))
        self.slider.bind("<ButtonRelease-1>", lambda e: self.send_goal())

        self.range_lbl = ttk.Label(f, text="")
        self.range_lbl.grid(row=2, column=1, sticky="w")
        self.show_range()
        self.btn_on = ttk.Button(f, text="Torque on -> go to level (0 deg)", command=self.torque_on)
        self.btn_on.grid(row=3, column=1, sticky="ew", pady=2)
        self.btn_level = ttk.Button(f, text="Go to level (0 deg)", command=lambda: self.set_goal(0.0), state="disabled")
        self.btn_level.grid(row=4, column=1, sticky="ew", pady=2)
        steps = ttk.Frame(f)
        steps.grid(row=5, column=1, sticky="ew", pady=2)
        self.step_btns = []
        for d in (-5, -1, -0.5, +0.5, +1, +5):
            b = ttk.Button(steps, text=f"{d:+g}", width=5, command=lambda d=d: self.nudge(d), state="disabled")
            b.pack(side="left", padx=1)
            self.step_btns.append(b)
        self.btn_hold = ttk.Button(f, text="Hold here  [Space]", command=self.hold, state="disabled")
        self.btn_hold.grid(row=6, column=1, sticky="ew", pady=2)
        self.btn_off = ttk.Button(f, text="Release torque (arm will drop!)", command=self.torque_off, state="disabled")
        self.btn_off.grid(row=7, column=1, sticky="ew", pady=(2, 10))

        ttk.Label(f, text="Speed (deg/s)").grid(row=8, column=1, sticky="w")
        self.speed = tk.DoubleVar(value=10.0)
        tk.Scale(f, from_=3, to=40, resolution=1, orient="horizontal", variable=self.speed, length=200,
                 command=lambda v: self.apply_speed()).grid(row=9, column=1, sticky="w")

        self.comp = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Correct droop (push past the goal until the arm really gets there)",
                        variable=self.comp).grid(row=10, column=0, columnspan=2, sticky="w", pady=(10, 0))
        ttk.Button(f, text="Set current position as level (0 deg)", command=self.set_zero).grid(row=11, column=1, sticky="ew", pady=(6, 0))

        self.info = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.info, foreground="gray30").grid(row=12, column=0, columnspan=3, sticky="w", pady=(8, 0))

        root.bind("<space>", lambda e: self.hold())
        root.bind("<Up>", lambda e: self.nudge(+1))
        root.bind("<Down>", lambda e: self.nudge(-1))
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.poll()

    # --- servo helpers -------------------------------------------------------------------------------
    def deg_to_ticks(self, deg):
        return int(round(self.ax.center + self.ax.dir * deg * TICKS / 360.0))

    def speed_ticks(self):
        return max(1, int(self.speed.get() * TICKS / 360.0))

    def apply_speed(self):
        if self.torque:
            self.safe(lambda: self.bus.write(self.id, "Goal_Velocity", self.speed_ticks()))

    def safe(self, fn):
        try:
            return fn()
        except Exception as e:   # a dropped packet must not kill the window
            self.show(f"Bus error: {e}", "red")
            return None

    def show(self, msg, colour="gray25"):
        self.status.set(msg)
        self.status_lbl.config(fg=colour)

    def set_controls(self, on):
        st = "normal" if on else "disabled"
        self.slider.config(state=st)
        for b in (self.btn_level, self.btn_hold, self.btn_off, *self.step_btns):
            b.config(state=st)
        self.btn_on.config(state="disabled" if on else "normal")

    # --- actions -------------------------------------------------------------------------------------
    def torque_on(self):
        now = self.safe(self.ax.angle)
        if now is None:
            return
        if not messagebox.askokcancel("Torque on", f"The arm is at {now:+.1f} deg.\n\nTorque comes on holding it there, "
                                      f"then it moves {abs(now):.0f} deg to level (0 deg) at {self.speed.get():.0f} deg/s.\n\n"
                                      "Keep your hand near the arm. Continue?"):
            return
        try:
            self.ax.enable()   # holds the present position, so torque coming on doesn't jump
        except Exception as e:
            self.show(f"Could not switch torque on: {e}", "red")
            return
        self.torque = True
        self.apply_speed()
        self.safe(lambda: self.bus.write(self.id, "Acceleration", 20))   # gentle start/stop (0 = instant)
        self.set_controls(True)
        self.set_goal(0.0)

    def set_goal(self, deg):
        if not self.torque:
            return
        deg = max(self.lo, min(self.hi, float(deg)))
        self.target.set(deg)
        if not self.command(self.deg_to_ticks(deg)):
            return
        self.goal, self.fixes = deg, 0
        self.show(f"Moving to {deg:+.1f} deg", "blue")

    def send_goal(self):
        if self.torque:
            self.set_goal(self.target.get())

    def nudge(self, d):
        if self.torque:
            self.set_goal((self.goal if self.goal is not None else self.target.get()) + d)

    def hold(self):
        if not self.torque:
            return
        now = self.safe(self.ax.angle)
        if now is not None and self.command(self.deg_to_ticks(now)):
            self.goal, self.fixes = now, 0
            self.target.set(round(now * 2) / 2)
            self.show(f"Holding at {now:+.1f} deg", "darkgreen")

    def command(self, ticks):
        """Send a raw goal; True if it went out."""
        try:
            self.bus.write(self.id, "Goal_Position", int(ticks))
        except Exception as e:
            self.show(f"Bus error, goal not sent: {e}", "red")
            return False
        self.cmd, self.still = int(ticks), 0
        return True

    def correct_droop(self, p, a):
        """Once the arm has stopped short of the goal, push the command past it by the shortfall."""
        self.still = self.still + 1 if self.last_p is not None and abs(p - self.last_p) <= 1 else 0
        self.last_p = p
        if not (self.torque and self.comp.get() and self.goal is not None and self.cmd is not None):
            return
        err = self.goal - a
        if self.still < 3 or abs(err) <= FIX_TOL or abs(err) > FIX_MAX or self.fixes >= FIX_TRIES:
            return
        base = self.deg_to_ticks(self.goal)
        lim = int(FIX_MAX * TICKS / 360.0)
        new = self.cmd + int(round(self.ax.dir * err * TICKS / 360.0))
        new = max(base - lim, min(base + lim, new))
        if new != self.cmd and self.command(new):
            self.fixes += 1

    def torque_off(self, ask=True):
        if ask and not messagebox.askokcancel("Release torque", "The arm will go limp and fall onto the board.\n"
                                              "Hold it first. Release now?"):
            return
        self.safe(self.ax.disable)
        self.torque, self.goal, self.cmd = False, None, None
        self.set_controls(False)
        self.show("Torque OFF: the arm is free. Nothing will move.")

    def show_range(self):
        self.range_lbl.config(text=f"Range {self.lo:+.0f} to {self.hi:+.0f} deg   (0 = level)")

    def set_zero(self):
        """Make the present position the new 0 deg (arm level) and save it."""
        try:
            p = self.bus.read(self.id, "Present_Position")
        except Exception as e:
            self.show(f"Bus error, zero not changed: {e}", "red")
            return
        a = self.ax.dir * (p - self.ax.center) * 360.0 / TICKS   # present angle under the old zero
        warn = "\n\nThat is a big change: is the arm really level?" if abs(a) > 10 else ""
        where = "It is NOT saved (simulated)." if self.fake else "It is saved to config.yaml."
        if not messagebox.askokcancel("Set level", f"The arm reads {a:+.1f} deg now.\n\nMake this position the new level (0 deg)? "
                                      f"Every angle shifts by {-a:+.1f} deg (tilt_center {self.ax.center} -> {p}). {where}{warn}"):
            return
        self.ax.center = p
        self.lo, self.hi = self.lo - a, self.hi - a
        self.slider.config(from_=self.hi, to=self.lo)
        self.show_range()
        if self.goal is not None:
            self.goal -= a
            self.fixes = 0
        self.target.set(round((self.goal if self.goal is not None else 0.0) * 2) / 2)
        msg = f"New level set: tilt_center = {p}."
        if not self.fake and self.config_path:
            try:
                save_zero(self.config_path, p, a)
                msg += " Saved to config.yaml."
            except Exception as e:
                self.show(f"{msg} Could NOT save to config.yaml: {e}", "red")
                return
        self.show(msg, "darkgreen")

    # --- live readout --------------------------------------------------------------------------------
    def poll(self):
        try:
            p = self.bus.read(self.id, "Present_Position")
            a = self.ax.dir * (p - self.ax.center) * 360.0 / TICKS
            self.correct_droop(p, a)
            load = self.bus.read(self.id, "Present_Load") / 10.0
            volt = self.bus.read(self.id, "Present_Voltage") / 10.0
            temp = self.bus.read(self.id, "Present_Temperature")
            self.angle_txt.set(f"{a:+6.1f} deg")
            goal = f"goal {self.goal:+.1f} deg   " if self.goal is not None else ""
            if self.goal is not None and self.cmd is not None:
                extra = self.ax.dir * (self.cmd - self.deg_to_ticks(self.goal)) * 360.0 / TICKS
                if abs(extra) >= 0.1:
                    goal += f"(droop fix {extra:+.1f})   "
            self.info.set(f"{goal}load {load:+.0f} %   {volt:.1f} V   {temp} C   torque {'ON' if self.torque else 'off'}")
            if self.torque and abs(load) > LOAD_WARN:
                self.show(f"High load ({load:+.0f} %): the servo is straining. Add counterweight or lower the arm.", "red")
            elif self.torque and self.goal is not None and abs(a - self.goal) < 0.5 and self.status.get().startswith("Moving"):
                self.show(f"At {a:+.1f} deg", "darkgreen")
        except Exception as e:
            self.info.set(f"read failed: {e}")
        self.root.after(POLL_MS, self.poll)

    def on_close(self):
        if self.torque:
            r = messagebox.askyesnocancel("Quit", "Torque is on.\n\nYes = release torque (the arm will drop: hold it)\n"
                                          "No = leave the servo holding its position\nCancel = stay")
            if r is None:
                return
            if r:
                self.torque_off(ask=False)
        try:
            self.bus.close()
        finally:
            self.root.destroy()


def save_zero(path, center, shift_deg):
    """Write the new tilt_center into config.yaml and shift tilt_range by the same angle, keeping the rest of the file."""
    with open(path, encoding="utf-8") as fh:
        text = fh.read()
    day = datetime.date.today().isoformat()
    text, n = re.subn(r"^(\s*tilt_center:\s*)-?\d+(?:\.\d+)?[^\n]*",
                      lambda m: f"{m.group(1)}{center:<6d}  # set {day} in tilt-gui: arm level, camera on", text, flags=re.M)
    if n != 1:
        raise ValueError("no tilt_center line found")

    def shift(m):
        lo, hi = (float(v) - shift_deg for v in m.group(2).split(","))
        return f"{m.group(1)}[{lo:.1f}, {hi:.1f}]"
    text = re.sub(r"^(\s*tilt_range:\s*)\[([^\]]*)\]", shift, text, flags=re.M)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(text)


def run(cfg, fake=False, config_path=None):
    root = tk.Tk()
    TiltGui(root, cfg, fake, config_path)
    root.mainloop()

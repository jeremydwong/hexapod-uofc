"""Live view of the Speedgoat state stream: CoP on the plates, plate forces, setpoint, variability, FSM state.

Listens for rig/speedgoat/pack_state.m packets on UDP (default port 25000) and redraws
about 20 times a second. Top-down CoP on the two force plates with the trial's "near centre"
circle and the running SD; the plate forces (N, NÂ·m) over the last --window seconds; and
state, setpoint, CoP and SD against threshold with the stability timer.
hexapod-expt-run uses the same figure, plus Start/Stop buttons.

Forces and CoP are computed on the host from the tared analog volts (forces.py): the
Speedgoat's own cop_x / cop_y / fz_total still use placeholder calibration. Its centre,
radius and SD come from its FSM and are drawn as sent.

By default (`--ui web`), opens the unified single-window read-only web dashboard (top-down CoP,
live Three.js 3D hexapod view, plate forces/moments, and FSM/setpoint/SD/stability plots). Pass
`--ui matplotlib` for the legacy Matplotlib figure (+ optional separate `--scene` 3D view).

With --pose the 3D view shows the platform's reported pose (read-only over ForceSeatDI; never sends
a command) against the setpoint, with the plate forces.

Run: uv run hexapod-live                      (unified read-only web dashboard; Windows may ask for firewall)
     uv run hexapod-live --pose               (+ live platform pose in 3D; $FORCESEATDI_LIBRARY set)
     uv run hexapod-live --ui matplotlib      (legacy Matplotlib window)
     uv run hexapod-live --snapshot out.svg --seconds 20    (no window: save one SVG frame)
"""
from __future__ import annotations

import argparse
import socket
import threading
import time

import numpy as np

from uofc_hexa import vendor
from uofc_hexa.expt import dashboard, forces, packet, svg_utils
from uofc_hexa.hexapod import level_move as lm

STATE_COLORS = {
    0: "#9e9e9e",
    6: "#b58900",
    1: "#2e86c1",
    2: "#e67e22",
    3: "#8e44ad",
    4: "#16a085",
    5: "#2c3e50",
    9: "#c0392b",
}
ROW = {code: i for i, code in enumerate(STATE_COLORS)}  # evenly spaced rows in the state plot
COL = {f: i for i, f in enumerate(packet.FIELDS)}
AI0 = COL["ai1"]  # ai1..ai12 are contiguous
PLATE_COLORS = {"Fz": "#2e86c1", "Fx": "#e74c3c", "Fy": "#27ae60", "Mx": "#e67e22", "My": "#8e44ad", "Mz": "#16a085"}
MAX_POINTS = 600       # per drawn line (the time axes are ~500 px wide)
AUTOSCALE_EVERY = 10   # frames between y relim/autoscale
# Fixed y ranges of the plate-force panels for one person standing (N, N·m). An axis widens to 1.1x
# the history window's extreme on the side the data exceed, and snaps back once that has scrolled out.
FORCE_YLIM = {"fz": (-50.0, 1200.0), "fxy": (-300.0, 300.0), "mom": (-150.0, 150.0)}


class Receiver(threading.Thread):
    """Receives state packets into a preallocated ring buffer (rows = packet.FIELDS)."""

    def __init__(self, port, window_s, record=False):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)  # ride out plot redraws at 1 kHz
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.2)
        self.ring = np.zeros((int(window_s * 1000 * 1.2), len(packet.FIELDS)))
        self.n = 0  # rows written in total; the newest is at (n - 1) % len(ring)
        self.lock = threading.Lock()
        self.received = self.bad = self.lost = 0
        self.last_seq = None
        self.last = None  # latest packet (packet.State)
        self.record = [] if record else None  # every packet, for saving after the run
        self.rate, self._count, self._t = 0.0, 0, time.perf_counter()
        self.stop = False

    def run(self):
        while not self.stop:
            try:
                data, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                self.rate = 0.0 if time.perf_counter() - self._t > 1 else self.rate
                continue
            s = packet.unpack(data)
            if s is None:
                self.bad += 1
                continue
            if self.last_seq is not None and s.seq > self.last_seq + 1:
                self.lost += int(s.seq - self.last_seq - 1)
            self.last_seq, self.last = s.seq, s
            row = np.frombuffer(data, dtype="<f8")
            with self.lock:
                self.ring[self.n % len(self.ring)] = row
                self.n += 1
                if self.record is not None:
                    self.record.append(row)
            self.received += 1
            self._count += 1
            now = time.perf_counter()
            if now - self._t >= 1.0:
                self.rate, self._count, self._t = self._count / (now - self._t), 0, now

    def snapshot(self, last=None):
        """Copy of the newest `last` rows (default: all buffered), oldest first; None if empty."""
        with self.lock:
            n, size = self.n, len(self.ring)
            m = min(n, size) if last is None else min(n, size, last)
            if m == 0:
                return None
            i = n % size
            if m <= i:
                return self.ring[i - m:i].copy()
            return np.concatenate([self.ring[size - (m - i):], self.ring[:i]])


class PoseReader(threading.Thread):
    """Read-only: polls the controller's reported pose over the SDK (never sends a command).

    .pose = (xyz mm [sway, surge, heave], rpy rad, state) or None; .error = message if it stopped.
    hexapod-expt-run --hexapod does not use this: its relay owns the connection and exposes .pose.
    """

    def __init__(self, library, ip=None, serial="any", rate_hz=30.0):
        super().__init__(daemon=True)
        self.library, self.ip, self.serial, self.period = library, ip, serial, 1.0 / rate_hz
        self.pose = self.error = None
        self.stop = False

    def run(self):
        import ctypes as ct
        from uofc_hexa.hexapod import level_move as lm
        try:
            d = lm.Device(self.library, self.ip, self.serial, 0, 2000, 0, 1000.0)  # connect + status checks only
        except Exception as e:
            self.error = f"pose: {e}"
            return
        try:
            info, pose = lm.sized(d.s.FSDI_PlatformInfo), lm.sized(d.s.FSDI_ActualTopTablePositionPhysical)
            while not self.stop:
                d.call("GetPlatformInfo", ct.byref(info))
                d.call("GetTopTablePosPhy", ct.byref(pose))
                self.pose = (np.array([pose.sway, pose.surge, pose.heave]),
                             np.array([pose.roll, pose.pitch, pose.yaw]), int(info.state))
                time.sleep(self.period)
        except Exception as e:
            self.error = f"pose: {e}"
        finally:
            d.close()


def start_scene(rx, pose_src=None):
    """meshcat 3D view fed by the stream (+ pose_src.pose if given); None, with a warning, if unavailable."""
    try:
        from uofc_hexa.expt.scene3d import LiveScene
    except Exception as e:
        print(f"WARNING: no 3D scene (scene3d import failed: {e}); continuing without it")
        return None

    def source():
        pose = getattr(pose_src, "pose", None) if pose_src is not None else None
        s = rx.last
        if s is None:
            return pose, None, None
        return pose, [s.sp_sway, s.sp_surge, s.sp_heave], forces.plates_for_scene(forces.from_state(s))

    try:
        scene = LiveScene(source)
        scene.start()
    except Exception as e:
        print(f"WARNING: 3D scene failed to start ({e}); continuing without it")
        return None
    return scene


def stop_scene(scene):
    if scene is not None:
        try:
            scene.stop()
        except Exception as e:
            print(f"WARNING: 3D scene stop: {e}")


def _plate_outline(cx, half=forces.PLATE_SIDE_MM / 2):
    return [cx - half, cx + half, cx + half, cx - half, cx - half], [-half, -half, half, half, -half]


def build_figure(figsize=(10.5, 9.2), bottom=0.08):
    import matplotlib.patches as mp
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=figsize)
    gs = fig.add_gridspec(5, 3, width_ratios=[1.15, 1.35, 1.5], height_ratios=[0.8, 1, 1, 1, 1],
                          hspace=0.52, wspace=0.30, left=0.06, right=0.98, top=0.90, bottom=bottom)
    ax = {"cop": fig.add_subplot(gs[:, 0]), "state": fig.add_subplot(gs[0, 2])}
    fgs = gs[:, 1].subgridspec(3, 1, hspace=0.38)
    ax["fz"] = fig.add_subplot(fgs[0], sharex=ax["state"])
    ax["fxy"] = fig.add_subplot(fgs[1], sharex=ax["state"])
    ax["mom"] = fig.add_subplot(fgs[2], sharex=ax["state"])
    ax["sp"] = fig.add_subplot(gs[1, 2], sharex=ax["state"])
    ax["copt"] = fig.add_subplot(gs[2, 2], sharex=ax["state"])
    ax["sd"] = fig.add_subplot(gs[3, 2], sharex=ax["state"])
    ax["stable"] = fig.add_subplot(gs[4, 2], sharex=ax["state"])

    a = ax["cop"]
    a.set_title("Centre of pressure (host)", fontsize=9)
    a.set_xlabel("x (mm, + right)", fontsize=8); a.set_ylabel("y (mm, + front)", fontsize=8)
    a.set_aspect("equal"); a.grid(alpha=.3)
    for (cx, _), name in zip(forces.PLATE_CENTERS_MM, forces.PLATE_NAMES):
        a.plot(*_plate_outline(cx), color="#555", lw=1.2)
        a.text(cx, forces.PLATE_SIDE_MM / 2 + 8, name, ha="center", fontsize=8, color="#555")
    a.set_xlim(-240, 240); a.set_ylim(-160, 160)
    a.tick_params(labelsize=7)

    ax["state"].set_yticks(list(ROW.values())); ax["state"].set_yticklabels([packet.STATES[k] for k in ROW], fontsize=6.5)
    ax["state"].set_ylim(-0.5, len(ROW) - 0.5); ax["state"].set_title("FSM state", fontsize=8.5)
    ax["fz"].set_title("Plate forces (R solid, L dashed)", fontsize=8.5)
    ax["fz"].set_ylabel("Fz (N)", fontsize=8); ax["fxy"].set_ylabel("Fx, Fy (N)", fontsize=8); ax["mom"].set_ylabel("moments (N·m)", fontsize=8)
    ax["mom"].set_xlabel("time (s, 0 = newest)", fontsize=8)
    for k, lim in FORCE_YLIM.items():
        ax[k].set_ylim(*lim)
    ax["sp"].set_ylabel("setpoint (mm)", fontsize=8); ax["copt"].set_ylabel("CoP host (mm)", fontsize=8)
    ax["sd"].set_ylabel("CoP SD (mm)\n(Speedgoat)", fontsize=7.5); ax["stable"].set_ylabel("stable (s)", fontsize=8)
    ax["stable"].set_xlabel("time (s, 0 = newest)", fontsize=8)
    for k in ("state", "fz", "fxy", "mom", "sp", "copt", "sd", "stable"):
        ax[k].grid(alpha=.3)
        ax[k].tick_params(labelsize=7, labelbottom=k in ("mom", "stable"))

    P = lambda k, *a, **kw: ax[k].plot([], [], *a, **kw)[0]
    lines = {
        "cop_trail": P("cop", lw=.8, color="#2e86c1", alpha=.6),
        "cop_now": P("cop", "o", color="#c0392b", ms=7),
        "plate_cop": P("cop", "x", color="#555", ms=6, mew=1.5),
        "center": P("cop", "+", color="k", ms=12, mew=2),
        "cop_baseline": P("cop", "*", color="#16a085", ms=11, mew=1.0),
        "state": P("state", drawstyle="steps-post", color="#333"),
        "fz_r": P("fz", lw=.9, color=PLATE_COLORS["Fz"], label="R Fz"),
        "fz_l": P("fz", lw=.9, color=PLATE_COLORS["Fz"], ls="--", label="L Fz"),
        "fz_sum": P("fz", lw=1.2, color="#333", label="R+L Fz"),
        "sp_surge": P("sp", label="surge"), "sp_sway": P("sp", label="sway"),
        "cop_x": P("copt", label="x"), "cop_y": P("copt", label="y"),
        "sd": P("sd", label="SD", color="#8e44ad"),
        "sd_thr": P("sd", "--", color="#8e44ad", alpha=.6, label="SD thr"),
        "stable": P("stable", color="#16a085", label="stable"),
        "stable_need": P("stable", "--", color="#16a085", alpha=.6, label="needed"),
    }
    for side, k, ls in (("R", 0, "-"), ("L", 1, "--")):
        for c in ("Fx", "Fy"):
            lines[f"{c}{k}"] = P("fxy", lw=.8, ls=ls, color=PLATE_COLORS[c], label=f"{side} {c}")
        for c in ("Mx", "My", "Mz"):
            lines[f"{c}{k}"] = P("mom", lw=.8, ls=ls, color=PLATE_COLORS[c], label=f"{side} {c}")
    circles = {"radius": mp.Circle((0, 0), 1, fill=False, color="#16a085", lw=1.5, ls="--"),
               "sd": mp.Circle((0, 0), 1, fill=True, color="#8e44ad", alpha=.15)}
    for c in circles.values():
        ax["cop"].add_patch(c)
    for k in ("fz", "sp", "copt", "sd", "stable"):
        ax[k].legend(loc="upper left", fontsize=6.5, ncol=3)
    ax["fxy"].legend(loc="upper left", fontsize=6.5, ncol=4, handlelength=1.4)
    ax["mom"].legend(loc="upper left", fontsize=6.5, ncol=6, handlelength=1.3, columnspacing=0.6)
    title = fig.suptitle("waiting for packets...", fontsize=10)
    return fig, ax, lines, circles, title


def position_window_left_half(fig):
    """Size the figure window to 1/2 display width and place it on the left edge (Win/Linux/macOS)."""
    try:
        mgr = fig.canvas.manager
    except Exception:
        return False
    if mgr is None or not hasattr(mgr, "window"):
        return False
    win = mgr.window
    try:
        # TkAgg backend (default on Windows / Linux)
        if hasattr(win, "winfo_screenwidth") and hasattr(win, "geometry"):
            win.update_idletasks()
            sw = int(win.winfo_screenwidth())
            sh = int(win.winfo_screenheight())
            if sw > 200 and sh > 200:
                w = max(500, sw // 2)
                h = max(450, sh - 76)  # leave space for taskbar / window chrome
                win.geometry(f"{w}x{h}+0+0")
                return True
        # QtAgg / Qt5Agg backend
        if hasattr(win, "screen") and hasattr(win, "setGeometry"):
            scr = win.screen()
            if scr is not None:
                g = scr.availableGeometry()
                win.setGeometry(int(g.x()), int(g.y()), max(500, int(g.width()) // 2), max(450, int(g.height())))
                return True
        # WXAgg backend
        if hasattr(win, "SetPosition") and hasattr(win, "SetSize"):
            import wx
            g = wx.GetClientDisplayRect()
            win.SetPosition((g.x, g.y))
            win.SetSize((max(500, g.width // 2), max(450, g.height)))
            return True
    except Exception:
        return False
    return False


def focus_window(fig, delay_ms: int = 0):
    """Bring the figure window to front and give it input focus so buttons respond on the first click."""
    try:
        mgr = fig.canvas.manager
        win = getattr(mgr, "window", None)
    except Exception:
        return
    if win is None:
        return

    def _do_focus():
        try:
            # TkAgg
            if hasattr(win, "lift") and hasattr(win, "focus_force"):
                win.deiconify()
                win.lift()
                try:
                    win.attributes("-topmost", True)
                    win.update_idletasks()
                    win.attributes("-topmost", False)
                except Exception:
                    pass
                win.focus_force()
                return
            # QtAgg
            if hasattr(win, "raise_") and hasattr(win, "activateWindow"):
                win.raise_()
                win.activateWindow()
        except Exception:
            pass

    if delay_ms > 0 and hasattr(win, "after"):
        try:
            win.after(int(delay_ms), _do_focus)
            return
        except Exception:
            pass
    _do_focus()


def attach_control_bar(fig, on_measure_cop, on_start, on_stop):
    """Attach reliable single-click Measure CoP / Start / Stop controls.

    Uses native Tk buttons packed below the canvas on TkAgg (never clobbered by Blitter and always
    fires on the first click); falls back to Matplotlib Button widgets with direct press handling
    on non-Tk backends. Returns a dict with a `set_status(text)` helper and widget references.
    """
    canvas = fig.canvas
    # Native Tk control bar on TkAgg: immune to Blitter redraws and Matplotlib double-click quirks
    if hasattr(canvas, "get_tk_widget"):
        try:
            import tkinter as tk
            root = canvas.manager.window
            bar = tk.Frame(root, bg="#f4f6f8", bd=1, relief="raised", padx=8, pady=5)
            bar.pack(side=tk.BOTTOM, fill=tk.X)

            b_cop = tk.Button(
                bar, text="Measure CoP", command=on_measure_cop,
                bg="#d6eaf8", activebackground="#aed6f1", fg="#1b4f72",
                font=("TkDefaultFont", 10, "bold"), padx=12, pady=4, takefocus=0,
            )
            b_start = tk.Button(
                bar, text="Start", command=on_start,
                bg="#d5f5e3", activebackground="#abebc6", fg="#145a32",
                font=("TkDefaultFont", 10, "bold"), padx=16, pady=4, takefocus=0,
            )
            b_stop = tk.Button(
                bar, text="Stop", command=on_stop,
                bg="#fadbd8", activebackground="#f5b7b1", fg="#78281f",
                font=("TkDefaultFont", 10, "bold"), padx=16, pady=4, takefocus=0,
            )
            b_cop.pack(side=tk.LEFT, padx=(0, 6))
            b_start.pack(side=tk.LEFT, padx=(0, 6))
            b_stop.pack(side=tk.LEFT, padx=(0, 12))

            status_var = tk.StringVar(value="")
            lbl = tk.Label(bar, textvariable=status_var, bg="#f4f6f8", fg="#2c3e50",
                           anchor="w", font=("TkDefaultFont", 9))
            lbl.pack(side=tk.LEFT, fill=tk.X, expand=True)

            def set_status(text: str):
                try:
                    status_var.set(text)
                except Exception:
                    pass

            return {"kind": "tk", "bar": bar, "buttons": (b_cop, b_start, b_stop), "set_status": set_status}
        except Exception:
            pass

    # Fallback for QtAgg / macosx / other interactive backends: Matplotlib Buttons + press-event trigger
    from matplotlib.widgets import Button
    fig.subplots_adjust(bottom=0.11)
    ax_cop = fig.add_axes([0.02, 0.015, 0.14, 0.045])
    ax_start = fig.add_axes([0.17, 0.015, 0.09, 0.045])
    ax_stop = fig.add_axes([0.27, 0.015, 0.09, 0.045])
    b_cop = Button(ax_cop, "Measure CoP", color="#d6eaf8", hovercolor="#aed6f1")
    b_start = Button(ax_start, "Start", color="#d5f5e3", hovercolor="#abebc6")
    b_stop = Button(ax_stop, "Stop", color="#fadbd8", hovercolor="#f5b7b1")

    last_fire = {"t": 0.0}

    def _fire(fn):
        now = time.perf_counter()
        if now - last_fire["t"] < 0.2:
            return
        last_fire["t"] = now
        fn()

    # Trigger immediately on mouse press so unfocused-window single clicks aren't dropped on release
    def _on_press(event):
        if event.inaxes is ax_cop:
            _fire(on_measure_cop)
        elif event.inaxes is ax_start:
            _fire(on_start)
        elif event.inaxes is ax_stop:
            _fire(on_stop)

    cid = canvas.mpl_connect("button_press_event", _on_press)
    return {"kind": "mpl", "buttons": (b_cop, b_start, b_stop), "cid": cid, "set_status": lambda _t: None}


def _autoscale_y(a):
    """Rescale y only when the data leave the limits or use under 40% of them, so a blitted view
    rarely needs a full redraw. True if the limits changed."""
    ys = [ln.get_ydata() for ln in a.get_lines() if len(ln.get_ydata())]
    if not ys:
        return False
    with np.errstate(all="ignore"):
        y = np.concatenate([np.asarray(v, dtype=float) for v in ys])
        lo, hi = np.nanmin(y), np.nanmax(y)
    if not np.isfinite(lo):
        return False
    c0, c1 = a.get_ylim()
    pad = max(0.15 * (hi - lo), 0.5)
    if lo >= c0 and hi <= c1 and hi - lo + 2 * pad >= 0.4 * (c1 - c0):
        return False
    a.set_ylim(lo - pad, hi + pad)
    return True


def _force_ylim(a, default):
    """Keep default limits unless the plotted window exceeds them; then 1.1x the extreme on that side.
    Widens only when data leave the current limits and resets only when they fit the default, so the
    limits (and the full redraw) change rarely. True if the limits changed."""
    ys = [ln.get_ydata() for ln in a.get_lines() if len(ln.get_ydata())]
    if not ys:
        return False
    with np.errstate(all="ignore"):
        y = np.concatenate([np.asarray(v, dtype=float) for v in ys])
        lo, hi = np.nanmin(y), np.nanmax(y)
    if not np.isfinite(lo):
        return False
    d0, d1 = default
    c0, c1 = a.get_ylim()
    if lo >= d0 and hi <= d1:
        new = (d0, d1)
    elif lo < c0 or hi > c1:
        new = (1.1 * lo if lo < d0 else d0, 1.1 * hi if hi > d1 else d1)
    else:
        new = (c0, c1)
    if new == (c0, c1):
        return False
    a.set_ylim(*new)
    return True


def update(rx, fig, ax, lines, circles, title, window_s, trail_s=5.0, status="", pose=None, cop_center=None):
    """Set the artists from the newest window_s of the stream; True if the axes limits changed (so a
    blitted view needs a full redraw). Time axes are relative (0 = newest packet) so they stay fixed.
    cop_center: optional (x, y) mm explicitly measured CoP baseline shown as a green star."""
    frame = update.frames = getattr(update, "frames", -1) + 1
    full = False
    if ax["state"].get_xlim() != (-window_s, 0.2):
        ax["state"].set_xlim(-window_s, 0.2)
        full = True
    d = rx.snapshot(int(window_s * 1000 * 1.1))  # a little extra in case packets arrive faster than 1 kHz
    if d is None or len(d) < 2:
        title.set_text(f"waiting for packets on UDP {rx.sock.getsockname()[1]}...")
        return full
    t = d[:, COL["t"]]
    d = d[t >= t[-1] - window_s]
    t = d[:, COL["t"]]
    step = max(1, -(-len(d) // MAX_POINTS))
    ds = d[::-1][::step][::-1]  # decimate, keeping the newest sample
    ts = ds[:, COL["t"]] - t[-1]
    G = lambda f: ds[:, COL[f]]
    last = d[-1]
    L = lambda f: last[COL[f]]

    # forces from the tared volts (decimated rows only)
    loads = forces.plate_loads(ds[:, AI0:AI0 + 12])  # (n, 2, 6)
    lines["fz_r"].set_data(ts, loads[:, 0, 2]); lines["fz_l"].set_data(ts, loads[:, 1, 2])
    lines["fz_sum"].set_data(ts, loads[:, :, 2].sum(axis=1))
    for k in range(2):
        for j, c in enumerate(("Fx", "Fy", "Fz", "Mx", "My", "Mz")):
            if c != "Fz":
                lines[f"{c}{k}"].set_data(ts, loads[:, k, j])
    _, cop_ds = forces.combined_many(ds[:, AI0:AI0 + 12])
    lines["cop_x"].set_data(ts, cop_ds[:, 0]); lines["cop_y"].set_data(ts, cop_ds[:, 1])

    # CoP panel: trail of the last trail_s, combined CoP now, per-plate CoPs
    tr = d[t >= t[-1] - trail_s]
    tr = tr[::-1][::max(1, -(-len(tr) // MAX_POINTS))][::-1]
    _, cop_tr = forces.combined_many(tr[:, AI0:AI0 + 12])
    lines["cop_trail"].set_data(cop_tr[:, 0], cop_tr[:, 1])
    fz_now, cop_now = forces.combined(last[AI0:AI0 + 12])
    pc, _ = forces.plate_cops(forces.plate_loads(last[AI0:AI0 + 12]))
    lines["plate_cop"].set_data(pc[:, 0], pc[:, 1])
    lines["cop_now"].set_data(*(([cop_now[0]], [cop_now[1]]) if cop_now is not None else ([], [])))
    cx, cy = L("center_x"), L("center_y")
    lines["center"].set_data([cx], [cy])
    if "cop_baseline" in lines:
        if cop_center is not None:
            lines["cop_baseline"].set_data([cop_center[0]], [cop_center[1]])
        else:
            lines["cop_baseline"].set_data([], [])
    rcx, rcy = cop_center if cop_center is not None else (cx, cy)
    circles["radius"].center, circles["radius"].radius = (rcx, rcy), max(L("radius"), 0.1)
    if cop_now is not None:
        circles["sd"].set_visible(True)
        circles["sd"].center, circles["sd"].radius = tuple(cop_now), max(L("cop_sd"), 0.1)
    else:
        circles["sd"].set_visible(False)

    lines["state"].set_data(ts, [ROW.get(int(v), 0) for v in G("state")])
    lines["state"].set_color(STATE_COLORS.get(int(L("state")), "#333"))
    lines["sp_surge"].set_data(ts, G("sp_surge")); lines["sp_sway"].set_data(ts, G("sp_sway"))
    lines["sd"].set_data(ts, G("cop_sd")); lines["sd_thr"].set_data(ts, G("sd_thr"))
    lines["stable"].set_data(ts, G("stable_s")); lines["stable_need"].set_data(ts, G("stable_need"))
    for k, lim in FORCE_YLIM.items():
        full |= _force_ylim(ax[k], lim)
    if frame % AUTOSCALE_EVERY == 0:
        for k in ("sp", "copt", "sd", "stable"):
            full |= _autoscale_y(ax[k])
    state = int(L("state"))
    host = "host ok" if L("host_ok") else "NO HOST"
    cop_txt = f"CoP {cop_now[0]:+.0f},{cop_now[1]:+.0f} mm" if cop_now is not None else "CoP -- (unloaded)"
    kneel_warn = ""
    if pose is not None:
        p_val = getattr(pose, "pose", None)
        if p_val is not None and len(p_val) >= 3 and lm.is_kneel_button_pressed(p_val[2]):
            kneel_warn = "  |  KNEEL YELLOW BUTTON PRESSED (0xb2)!"
    title.set_text(f"t {L('t'):7.1f} s   trial {int(L('trial'))}/{int(L('n_trials'))}   {packet.STATES.get(state, state)} "
                   f"({L('t_state'):.1f} s)   stable {L('stable_s'):.1f}/{L('stable_need'):.1f} s   "
                   f"SD {L('cop_sd'):.1f}/{L('sd_thr'):.1f} mm   Fz {fz_now:.0f} N   {cop_txt}\n"
                   f"{host}   table {int(L('n_loaded'))}/{int(L('n_trials'))}   |   "
                   f"{rx.rate:.0f} pkt/s, lost {rx.lost}, bad {rx.bad}   {status}{kneel_warn}")
    title.set_color("#d35400" if kneel_warn else STATE_COLORS.get(state, "#333"))
    return full


class Blitter:
    """Interactive redraws: the axes, ticks and legends are drawn once into a cached background, and
    each frame only restores it and redraws the moving artists; a full draw happens only when
    update() reports changed limits (or on resize). Not for savefig: animated artists are skipped there."""

    def __init__(self, fig, lines, circles, title):
        self.fig, self.canvas = fig, fig.canvas
        self.artists = [a for a in lines.values()] + list(circles.values()) + [title]
        for a in self.artists:
            a.set_animated(True)
        self.bg = None
        self.canvas.mpl_connect("draw_event", self._on_draw)

    def _on_draw(self, _event):
        self.bg = self.canvas.copy_from_bbox(self.fig.bbox)
        self._draw_animated()

    def _draw_animated(self):
        for a in self.artists:
            self.fig.draw_artist(a)

    def frame(self, full):
        import matplotlib.pyplot as plt
        if not plt.fignum_exists(self.fig.number):  # closed by step() (run finished)
            return
        if full or self.bg is None:
            self.canvas.draw()  # recaptures the background via draw_event
        else:
            self.canvas.restore_region(self.bg)
            self._draw_animated()
        self.canvas.blit(self.fig.bbox)
        self.canvas.flush_events()


def animate(fig, lines, circles, title, step, interval_ms=50):
    """Call step() (returns update()'s full-redraw flag) every interval_ms and blit. Keep the returned
    timer referenced while the window is open."""
    blitter = Blitter(fig, lines, circles, title)
    timer = fig.canvas.new_timer(interval=interval_ms)
    timer.add_callback(lambda: blitter.frame(step()))
    timer.start()
    return timer


class _WindowArgAction(argparse.Action):
    """Accept `--window <seconds>` (time-plot history) as well as `--window pywebview|app`."""

    def __call__(self, parser, namespace, values, option_string=None):
        low = str(values).strip().lower()
        if low in ("app", "pywebview"):
            setattr(namespace, "window_mode", low)
            return
        try:
            sec = float(values)
        except ValueError:
            parser.error(f"{option_string}: expected seconds (float) or 'app'/'pywebview', got {values!r}")
        if sec <= 0:
            parser.error(f"{option_string}: seconds must be > 0, got {values!r}")
        setattr(namespace, self.dest, sec)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=packet.DEFAULT_PORT)
    parser.add_argument("--ui", choices=["web", "matplotlib"], default="web",
                        help="interactive UI: unified read-only web dashboard (default) or legacy matplotlib")
    parser.add_argument("--matplotlib", action="store_true",
                        help="alias for --ui matplotlib")
    parser.add_argument("--dashboard-port", type=int, default=dashboard.DEFAULT_PORT,
                        help=f"HTTP/WebSocket port for the unified web dashboard (default: {dashboard.DEFAULT_PORT})")
    parser.add_argument("--no-browser", action="store_true",
                        help="do not auto-open the web dashboard window (print URL only)")
    parser.add_argument("--window-mode", choices=["app", "pywebview"], default="app",
                        help="web dashboard window launcher: frameless browser --app window or optional pywebview")
    parser.add_argument("--window", action=_WindowArgAction, default=20.0, metavar="SEC",
                        help="seconds of history in the time plots (default: 20.0; also accepts 'pywebview')")
    parser.add_argument("--snapshot", help="save one frame to this PNG after --seconds, no window")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--pose", action="store_true",
                        help="also read the platform's pose over the SDK, read-only, for the 3D scene")
    parser.add_argument("--scene", action=argparse.BooleanOptionalAction, default=None,
                        help="legacy --ui matplotlib only: separate three.js 3D scene in the browser (default: on with --pose)")
    parser.add_argument("--library", default=vendor.default_library(),
                        help=f"ForceSeatDI native library (default: ${vendor.LIBRARY_ENV})")
    parser.add_argument("--ip", help="controller IP, for a controller on Ethernet")
    parser.add_argument("--serial", default="any", help="USB controller S/N (default: any attached)")
    return parser


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.matplotlib:
        args.ui = "matplotlib"
    return args


def main(argv: list[str] | None = None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.matplotlib:
        args.ui = "matplotlib"
    if args.pose and not args.library:
        parser.error(f"--pose needs --library or ${vendor.LIBRARY_ENV}")
    pose = None
    if args.pose:
        if not args.ip:
            vendor.warn_if_ms_running()
        pose = PoseReader(args.library, args.ip, args.serial)
        pose.start()

    rx = Receiver(args.port, args.window)
    rx.start()
    scene = None
    dash_srv = None
    try:
        if args.snapshot:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax, lines, circles, title = build_figure()
            time.sleep(args.seconds)
            update(rx, fig, ax, lines, circles, title, args.window, pose=pose)
            saved_svg, _ = svg_utils.save_svg(fig, args.snapshot)
            plt.close(fig)
            print(f"Saved {saved_svg}: {rx.received} packets, {rx.lost} lost, {rx.bad} bad")
            return

        if args.ui == "web":
            import importlib.util

            def status_fn():
                if pose is not None and pose.error:
                    return {"status": pose.error}
                if rx.last is None:
                    return {"status": f"waiting for packets on UDP {args.port}..."}
                return {"status": "read-only live monitor"}

            dash_srv = dashboard.DashboardServer(
                rx,
                pose,
                window_s=args.window,
                port=args.dashboard_port,
                controls_enabled=False,
                protocol_name="LIVE",
                status_fn=status_fn,
                open_window=False,
            ).start()
            print(f"Dashboard: {dash_srv.url}  (press Quit in the dashboard or Ctrl+C here to exit)")

            use_pywebview = (
                not args.no_browser
                and args.window_mode == "pywebview"
                and importlib.util.find_spec("webview") is not None
            )
            if not args.no_browser and args.window_mode == "pywebview" and not use_pywebview:
                print("pywebview is not installed; falling back to browser app window")

            if use_pywebview:
                dashboard.run_pywebview_window(
                    dash_srv.url,
                    title="Hexapod Live",
                    on_closed=dash_srv.close_requested.set,
                )
            else:
                if not args.no_browser:
                    dash_srv.window_info = dashboard.open_dashboard_window(dash_srv.url, title="Hexapod Live")
                while not dash_srv.close_requested.is_set():
                    time.sleep(0.05)
            return

        import matplotlib.pyplot as plt
        scene = start_scene(rx, pose) if (args.pose if args.scene is None else args.scene) else None
        fig, ax, lines, circles, title = build_figure()
        position_window_left_half(fig)
        timer = animate(fig, lines, circles, title,
                        lambda: update(rx, fig, ax, lines, circles, title, args.window, pose=pose))
        focus_window(fig)
        if scene is not None:
            focus_window(fig, delay_ms=800)
        plt.show()
        timer.stop()
    except KeyboardInterrupt:
        pass
    finally:
        if dash_srv is not None:
            dash_srv.close()
        rx.stop = True
        stop_scene(scene)
        if pose:
            pose.stop = True
            pose.join(timeout=2)


if __name__ == "__main__":
    main()

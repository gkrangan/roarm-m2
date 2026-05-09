"""
RoArm-M2-S GUI Controller
Industrial-dark themed Tkinter GUI with:
  • Connection panel (port scan + connect/disconnect)
  • Cartesian XYZ + wrist control with sliders
  • Individual joint control (4 joints)
  • Joint feedback dashboard (live angles, load, temp, voltage)
  • Sequence runner with step progress
  • Raw JSON command console
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext, filedialog
import threading
import json
import math
import time
import serial.tools.list_ports
import logging
import os
import sys

# Ensure the package is importable when run directly
sys.path.insert(0, os.path.dirname(__file__))
from roarm import (RoArm, CMD, SequenceManager, install_examples,
                    forward_kinematics, inverse_kinematics, home_pose,
                    JointAngles, workspace_reachable,
                    D_BASE, L_UPPER, L_FORE, L_WRIST,
                    make_firmware_ik_cmd, MAX_REACH, ws_config)

logging.basicConfig(level=logging.INFO,
                    format="%(asctime)s [%(levelname)s] %(message)s")
logger = logging.getLogger(__name__)

# ── Theme ─────────────────────────────────────────────────────────────────────
BG       = "#0f1117"
BG2      = "#1a1d27"
BG3      = "#232635"
ACCENT   = "#00d4ff"
ACCENT2  = "#ff6b35"
GREEN    = "#00ff88"
RED      = "#ff4455"
YELLOW   = "#ffd700"
FG       = "#e8eaf0"
FG_DIM   = "#6b7280"
FONT_HEX = "Courier New"
FONT_UI  = "Helvetica"


def hex_btn(master, text, command, color=ACCENT, fg=BG, **kw):
    return tk.Button(master, text=text, command=command,
                     bg=color, fg=fg, activebackground=color,
                     relief="flat", bd=0, padx=12, pady=6,
                     font=(FONT_UI, 10, "bold"), cursor="hand2", **kw)


def label(master, text, size=10, color=FG, bold=False, **kw):
    weight = "bold" if bold else "normal"
    return tk.Label(master, text=text, bg=BG2, fg=color,
                    font=(FONT_UI, size, weight), **kw)


def section(master, title):
    f = tk.Frame(master, bg=BG3, bd=0, pady=4)
    tk.Label(f, text=f"  {title}", bg=BG3, fg=ACCENT,
             font=(FONT_UI, 9, "bold"), anchor="w").pack(fill="x")
    tk.Frame(f, bg=ACCENT, height=1).pack(fill="x", padx=8)
    return f


class FeedbackBar(tk.Frame):
    """Compact bar showing one feedback value."""
    def __init__(self, master, label_text, unit="", **kw):
        super().__init__(master, bg=BG2, **kw)
        tk.Label(self, text=label_text, bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 8), width=14, anchor="w").pack(side="left")
        self.var = tk.StringVar(value="—")
        tk.Label(self, textvariable=self.var, bg=BG2, fg=GREEN,
                 font=(FONT_HEX, 10, "bold"), width=8, anchor="e").pack(side="left")
        tk.Label(self, text=unit, bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 8), anchor="w").pack(side="left", padx=(2, 0))

    def set(self, val):
        if isinstance(val, float):
            self.var.set(f"{val:.2f}")
        else:
            self.var.set(str(val))


class JointSlider(tk.Frame):
    """Label + scale + value display for one joint."""
    def __init__(self, master, joint_name, from_=-180, to=180,
                 on_change=None, **kw):
        super().__init__(master, bg=BG2, **kw)
        self._cb = on_change
        tk.Label(self, text=joint_name, bg=BG2, fg=FG,
                 font=(FONT_UI, 9, "bold"), width=10, anchor="w").pack(side="left")
        self.val = tk.DoubleVar(value=0.0)
        scale = tk.Scale(self, variable=self.val, from_=from_, to=to,
                         orient="horizontal", resolution=0.5, length=260,
                         bg=BG2, fg=FG, troughcolor=BG3, highlightthickness=0,
                         activebackground=ACCENT, sliderrelief="flat",
                         command=self._changed)
        scale.pack(side="left", padx=4)
        self.lbl = tk.Label(self, textvariable=self.val, bg=BG2, fg=ACCENT,
                             font=(FONT_HEX, 10), width=7)
        self.lbl.pack(side="left")

    def _changed(self, _=None):
        if self._cb:
            self._cb(self.val.get())

    def set_external(self, v):
        self.val.set(round(v, 2))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("RoArm-M2-S Controller")
        self.configure(bg=BG)
        self.resizable(True, True)
        self.geometry("980x780")

        self.arm = RoArm("")
        self.seq_mgr = SequenceManager()
        install_examples(self.seq_mgr)
        self._last_fk_pose = None
        # Load work envelope config before building tabs
        ws_enabled = self._load_ws_config()

        self._build_ui()
        self._refresh_ports()
        self._poll_feedback()
        # Set ws_limit_var to saved preference (must be after _build_ui)
        self.ws_limit_var.set(ws_enabled)
        # Apply physical slider ranges to match loaded config
        self._apply_slider_ranges()

    # ── UI Construction ───────────────────────────────────────────────────────

    def _build_ui(self):
        # Top bar
        top = tk.Frame(self, bg=BG, pady=8)
        top.pack(fill="x", padx=16)

        tk.Label(top, text="ROARM-M2-S", bg=BG, fg=ACCENT,
                 font=(FONT_HEX, 18, "bold")).pack(side="left")
        tk.Label(top, text=" CONTROLLER", bg=BG, fg=FG_DIM,
                 font=(FONT_UI, 12)).pack(side="left", pady=6)

        self.status_dot = tk.Label(top, text="●", bg=BG, fg=RED, font=(FONT_UI, 16))
        self.status_dot.pack(side="right", padx=(0, 4))
        self.status_lbl = tk.Label(top, text="DISCONNECTED", bg=BG, fg=RED,
                                   font=(FONT_UI, 9, "bold"))
        self.status_lbl.pack(side="right", padx=(0, 8))

        tk.Frame(self, bg=BG3, height=1).pack(fill="x")

        # Main content area: notebook
        nb = ttk.Notebook(self)
        nb.pack(fill="both", expand=True, padx=8, pady=8)

        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", background=BG3, foreground=FG,
                        padding=[14, 6], font=(FONT_UI, 9, "bold"))
        style.map("TNotebook.Tab",
                  background=[("selected", ACCENT)],
                  foreground=[("selected", BG)])

        self.tab_connect  = tk.Frame(nb, bg=BG2)
        self.tab_ik       = tk.Frame(nb, bg=BG2)
        self.tab_cartesian = tk.Frame(nb, bg=BG2)
        self.tab_joints   = tk.Frame(nb, bg=BG2)
        self.tab_feedback = tk.Frame(nb, bg=BG2)
        self.tab_seq      = tk.Frame(nb, bg=BG2)
        self.tab_console  = tk.Frame(nb, bg=BG2)

        nb.add(self.tab_connect,   text="Connect")
        nb.add(self.tab_ik,        text="IK Control")
        nb.add(self.tab_cartesian, text="Cartesian")
        nb.add(self.tab_joints,    text="Joints")
        nb.add(self.tab_feedback,  text="Feedback")
        nb.add(self.tab_seq,       text="Sequences")
        nb.add(self.tab_console,   text="Console")

        self._build_connect_tab()
        self._build_ik_tab()
        self._build_cartesian_tab()
        self._build_joints_tab()
        self._build_feedback_tab()
        self._build_sequence_tab()
        self._build_console_tab()

        # Print home position info on startup
        self._print_home_info()

    # ── Home position info ────────────────────────────────────────────────────

    def _print_home_info(self):
        """Compute and display the home position XYZ immediately on startup."""
        pose, joints = home_pose()
        lines = [
            "=" * 58,
            "  RoArm-M2-S  —  Home (init) Position",
            "=" * 58,
            f"  Arm geometry:  base_h={D_BASE}mm  upper={L_UPPER}mm  fore={L_FORE}mm  wrist={L_WRIST}mm",
            "",
            "  Joint angles at home (firmware radians → normalised °):",
            f"    Base     (b) =  {joints.b:+.2f}°",
            f"    Shoulder (s) =  {joints.s:+.2f}°   (0°=horizontal)",
            f"    Elbow    (e) =  {joints.e:+.2f}°   (0°=fully extended)",
            f"    Hand     (h) =  {joints.h:+.2f}°   (0°=inline with fore)",
            "",
            "  End-effector position at home (forward kinematics):",
            f"    X = {pose.x:+8.1f} mm   (forward from base)",
            f"    Y = {pose.y:+8.1f} mm   (lateral, left+)",
            f"    Z = {pose.z:+8.1f} mm   (height above base plate)",
            f"    T = {pose.t:+8.1f} °    (EoAT tilt vs horizontal)",
            "",
            "  Max reach (fully extended): "
            f"{L_UPPER + L_FORE + L_WRIST:.0f} mm horizontal",
            "=" * 58,
        ]
        # Print to terminal
        for l in lines:
            print(l)
        # Also display in console tab log (deferred until widget exists)
        self.after(100, lambda: self._console_log("\n".join(lines)))
        # Pre-fill IK sliders with home position
        self.after(200, lambda: self._ik_set_home(pose))

    # ── IK Tab ────────────────────────────────────────────────────────────────
    # Work envelope loaded from config.json (editable via Configure dialog)
    _PAD = 260   # pixel side length of the XY top-down pad

    def _load_ws_config(self):
        """Load work envelope settings from config.json into instance vars."""
        cfg = ws_config.load()
        self.WS_X_MIN = cfg["ws_x_min"]
        self.WS_X_MAX = cfg["ws_x_max"]
        self.WS_Y_MIN = cfg["ws_y_min"]
        self.WS_Y_MAX = cfg["ws_y_max"]
        self.WS_Z_MIN = cfg["ws_z_min"]
        self.WS_Z_MAX = cfg["ws_z_max"]
        self.WS_T_MIN = cfg["ws_t_min"]
        self.WS_T_MAX = cfg["ws_t_max"]
        return cfg.get("ws_enabled", True)

    def _build_ik_tab(self):
        p = self.tab_ik

        # ── Two-column layout ──────────────────────────────────────────────
        left  = tk.Frame(p, bg=BG2)
        right = tk.Frame(p, bg=BG2)
        left.pack(side="left", fill="both", expand=True, padx=(8, 0), pady=8)
        right.pack(side="left", fill="y",   expand=False, padx=(0, 8), pady=8)

        # ══ LEFT: sliders + IK solution ════════════════════════════════════

        # Workspace lock toggle + configure button
        ws_hdr = tk.Frame(left, bg=BG2)
        ws_hdr.pack(fill="x")
        section(ws_hdr, "WORK ENVELOPE").pack(side="left", fill="x", expand=True)
        hex_btn(ws_hdr, "Configure", self._ws_configure,
                color=BG3, fg=FG).pack(side="right", padx=4)
        self.ws_limit_var = tk.BooleanVar(value=True)
        tk.Checkbutton(ws_hdr, text="Lock to envelope",
                       variable=self.ws_limit_var,
                       bg=BG2, fg=ACCENT, selectcolor=BG3, activebackground=BG2,
                       font=(FONT_UI, 9, "bold"),
                       command=self._ws_toggle).pack(side="right", padx=6)

        self._ws_info_lbl = tk.Label(left, text=self._ws_info_text(),
                                      bg=BG2, fg=FG_DIM, font=(FONT_UI, 8), anchor="w")
        self._ws_info_lbl.pack(fill="x", padx=8, pady=(0, 6))

        # Sliders — from_/to set to envelope limits when locked, full range when unlocked
        section(left, "TARGET POSITION").pack(fill="x", pady=(4, 2))
        # Full physical ranges (used when envelope lock is OFF)
        self._full_ranges = {
            "x": (0,    400),
            "y": (-400, 400),
            "z": (-150, 400),
            "t": (-90,   90),
        }
        axes_cfg = [
            ("X  (mm)", "x", float(self.WS_X_MAX), "Forward from base axis"),
            ("Y  (mm)", "y", 0.0,                   "Lateral  (left = +)"),
            ("Z  (mm)", "z", float(self.WS_Z_MIN),  "Height above table"),
            ("T  (°)",  "t", 0.0,                   "EoAT tilt"),
        ]
        self._ik_vars   = {}
        self._ik_scales = {}
        for lbl_txt, key, default, tip in axes_cfg:
            row = tk.Frame(left, bg=BG2)
            row.pack(padx=8, pady=3, anchor="w", fill="x")
            tk.Label(row, text=lbl_txt, bg=BG2, fg=FG,
                     font=(FONT_UI, 9, "bold"), width=9, anchor="w").pack(side="left")
            var = tk.DoubleVar(value=default)
            self._ik_vars[key] = var
            # Initial range = envelope limits (locked by default)
            lo, hi = self._ws_slider_range(key)
            sc = tk.Scale(row, variable=var, from_=lo, to=hi,
                          orient="horizontal", resolution=1, length=210,
                          bg=BG2, fg=FG, troughcolor=BG3, highlightthickness=0,
                          activebackground=ACCENT, sliderrelief="flat",
                          command=lambda _=None, k=key: self._ik_slider_moved(k))
            sc.pack(side="left")
            self._ik_scales[key] = sc
            tk.Label(row, textvariable=var, bg=BG2, fg=ACCENT,
                     font=(FONT_HEX, 10), width=6).pack(side="left", padx=4)
            tk.Label(row, text=tip, bg=BG2, fg=FG_DIM,
                     font=(FONT_UI, 8)).pack(side="left")

        # Speed + elbow
        sp_row = tk.Frame(left, bg=BG2)
        sp_row.pack(padx=8, pady=4, anchor="w")
        tk.Label(sp_row, text="Speed:", bg=BG2, fg=FG,
                 font=(FONT_UI, 9), width=7, anchor="w").pack(side="left")
        self.ik_spd = tk.IntVar(value=600)
        tk.Scale(sp_row, variable=self.ik_spd, from_=1, to=4096,
                 orient="horizontal", length=150, bg=BG2, fg=FG,
                 troughcolor=BG3, highlightthickness=0,
                 activebackground=ACCENT2, sliderrelief="flat").pack(side="left")
        tk.Label(sp_row, textvariable=self.ik_spd, bg=BG2, fg=ACCENT2,
                 font=(FONT_HEX, 10), width=5).pack(side="left")
        self.ik_elbow_up = tk.BooleanVar(value=True)
        tk.Checkbutton(sp_row, text="Elbow-up", variable=self.ik_elbow_up,
                       bg=BG2, fg=FG, selectcolor=BG3, activebackground=BG2,
                       font=(FONT_UI, 9),
                       command=self._ik_update_preview).pack(side="left", padx=10)

        # IK solution boxes
        section(left, "COMPUTED JOINT ANGLES  (preview)").pack(fill="x", pady=(10, 2))
        sol_frame = tk.Frame(left, bg=BG2)
        sol_frame.pack(padx=8, pady=4, fill="x")
        self._ik_sol_vars = {}
        self._ik_status_var = tk.StringVar(value="—")
        for name, key in [("Base", "b"), ("Shoulder", "s"),
                           ("Elbow", "e"), ("Hand", "h")]:
            frm = tk.Frame(sol_frame, bg=BG3, padx=8, pady=6)
            frm.pack(side="left", padx=4)
            tk.Label(frm, text=name, bg=BG3, fg=FG_DIM,
                     font=(FONT_UI, 8)).pack()
            v = tk.StringVar(value="—")
            self._ik_sol_vars[key] = v
            tk.Label(frm, textvariable=v, bg=BG3, fg=ACCENT,
                     font=(FONT_HEX, 12, "bold")).pack()
            tk.Label(frm, text="deg", bg=BG3, fg=FG_DIM,
                     font=(FONT_UI, 7)).pack()

        self.ik_status_lbl = tk.Label(left, textvariable=self._ik_status_var,
                                       bg=BG2, fg=GREEN,
                                       font=(FONT_UI, 9, "bold"), anchor="w")
        self.ik_status_lbl.pack(padx=8, pady=2, fill="x")

        # FK readout
        section(left, "CURRENT POSITION  (live FK from feedback)").pack(
            fill="x", pady=(10, 2))
        fk_frame = tk.Frame(left, bg=BG2)
        fk_frame.pack(padx=8, pady=4, fill="x")
        self._fk_display_vars = {}
        for name, key, unit in [("X", "x", "mm"), ("Y", "y", "mm"),
                                  ("Z", "z", "mm"), ("T", "t", "°")]:
            frm = tk.Frame(fk_frame, bg=BG3, padx=10, pady=6)
            frm.pack(side="left", padx=4)
            tk.Label(frm, text=f"{name} ({unit})", bg=BG3, fg=FG_DIM,
                     font=(FONT_UI, 8)).pack()
            v = tk.StringVar(value="—")
            self._fk_display_vars[key] = v
            tk.Label(frm, textvariable=v, bg=BG3, fg=YELLOW,
                     font=(FONT_HEX, 12, "bold")).pack()

        # Buttons
        btn_row = tk.Frame(left, bg=BG2)
        btn_row.pack(padx=8, pady=12, anchor="w")
        hex_btn(btn_row, "Send IK Move", self._ik_send,
                color=ACCENT, fg=BG).pack(side="left", padx=(0, 8))
        hex_btn(btn_row, "Reset", self._arm_reset,
                color=ACCENT2, fg=BG).pack(side="left", padx=(0, 6))
        hex_btn(btn_row, "Home", self._ik_go_home,
                color=BG3, fg=FG).pack(side="left", padx=(0, 6))
        hex_btn(btn_row, "Here -> Target", self._ik_copy_fk,
                color=BG3, fg=FG).pack(side="left")

        # ══ RIGHT: XY top-down pad ═════════════════════════════════════════
        section(right, "XY PAD  (click to move)").pack(fill="x")
        tk.Label(right, text="  Y↑ (left)  |  X→ (forward)",
                 bg=BG2, fg=FG_DIM, font=(FONT_UI, 7)).pack(anchor="w", padx=4)

        self._pad = tk.Canvas(right, width=self._PAD, height=self._PAD,
                              bg=BG, highlightthickness=1,
                              highlightbackground=BG3, cursor="crosshair")
        self._pad.pack(padx=8, pady=4)
        self._pad.bind("<Button-1>",        self._pad_click)
        self._pad.bind("<B1-Motion>",       self._pad_click)
        self._pad.bind("<Configure>",       lambda _: self._pad_redraw())

        # Z slider on the right panel
        # Top of slider = Z max (high up), bottom = Z min (near workbench)
        z_outer = tk.Frame(right, bg=BG2)
        z_outer.pack(padx=8, pady=(6, 4), fill="x")

        # Left: vertical slider + rail labels
        z_left = tk.Frame(z_outer, bg=BG2)
        z_left.pack(side="left")

        tk.Label(z_left, text=f"{self.WS_Z_MAX}mm",
                 bg=BG2, fg=FG_DIM, font=("Courier New", 7)).pack()
        tk.Label(z_left, text="High", bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 7)).pack()

        self._z_scale = tk.Scale(z_left, variable=self._ik_vars["z"],
                 from_=self.WS_Z_MAX, to=self.WS_Z_MIN,
                 orient="vertical", resolution=1, length=140,
                 bg=BG2, fg=FG, troughcolor=BG3, highlightthickness=0,
                 activebackground=GREEN, sliderrelief="flat",
                 showvalue=False,
                 command=lambda _: self._ik_update_preview())
        self._z_scale.pack()

        tk.Label(z_left, text="Low/bench", bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 7)).pack()
        tk.Label(z_left, text=f"{self.WS_Z_MIN}mm",
                 bg=BG2, fg=FG_DIM, font=("Courier New", 7)).pack()

        # Right: live readout + context label
        z_right = tk.Frame(z_outer, bg=BG2)
        z_right.pack(side="left", padx=(10, 0), anchor="center")

        tk.Label(z_right, text="Z height", bg=BG2, fg=FG,
                 font=(FONT_UI, 8, "bold")).pack()
        tk.Label(z_right, text="above bench", bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 7)).pack()
        tk.Label(z_right, textvariable=self._ik_vars["z"], bg=BG2, fg=GREEN,
                 font=(FONT_HEX, 16, "bold")).pack(pady=(4, 0))
        tk.Label(z_right, text="mm", bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 8)).pack()

        # Context hint
        self._z_hint_lbl = tk.Label(z_right, text="", bg=BG2, fg=FG_DIM,
                                     font=(FONT_UI, 7), wraplength=80, justify="center")
        self._z_hint_lbl.pack(pady=(6, 0))
        # Update hint whenever Z changes
        self._ik_vars["z"].trace_add("write", self._z_update_hint)

        # Draw initial pad
        self.after(50, self._pad_redraw)

    def _ik_set_home(self, pose):
        """Pre-fill IK sliders with home position values (clamped to WS)."""
        x = max(self.WS_X_MIN, min(self.WS_X_MAX, pose.x))
        y = max(self.WS_Y_MIN, min(self.WS_Y_MAX, pose.y))
        z = max(self.WS_Z_MIN, min(self.WS_Z_MAX, pose.z))
        self._ik_vars["x"].set(x)
        self._ik_vars["y"].set(y)
        self._ik_vars["z"].set(z)
        self._ik_vars["t"].set(pose.t)
        self._ik_update_preview()
        self._pad_redraw()

    def _z_update_hint(self, *_):
        """Update the contextual Z hint label based on current Z value."""
        try:
            z = self._ik_vars["z"].get()
            if z <= 10:
                hint = "Near surface"
                color = ACCENT2
            elif z <= 62:
                hint = "Low\n(below shoulder)"
                color = ACCENT2
            elif z <= 150:
                hint = "Low"
                color = FG_DIM
            elif z <= 250:
                hint = "Mid"
                color = FG_DIM
            elif z <= 350:
                hint = "High"
                color = FG_DIM
            else:
                hint = "Max height"
                color = FG_DIM
            self._z_hint_lbl.config(text=hint, fg=color)
        except Exception:
            pass

    def _ws_info_text(self):
        """Return a one-line summary of the current work envelope limits."""
        return (f"  X {self.WS_X_MIN}-{self.WS_X_MAX} mm fwd  |  "
                f"Y {self.WS_Y_MIN}-{self.WS_Y_MAX} mm lat  |  "
                f"Z {self.WS_Z_MIN}-{self.WS_Z_MAX} mm  |  "
                f"T {self.WS_T_MIN}-{self.WS_T_MAX} deg")

    def _ws_configure(self):
        """Open a modal dialog to edit all work envelope limits."""
        dlg = tk.Toplevel(self)
        dlg.title("Configure Work Envelope")
        dlg.configure(bg=BG2)
        dlg.resizable(False, False)
        dlg.grab_set()

        tk.Label(dlg, text="Work Envelope Limits",
                 bg=BG2, fg=ACCENT, font=(FONT_UI, 13, "bold")).pack(pady=(16, 4))
        tk.Label(dlg,
                 text="All values in mm (XYZ) or degrees (T).\nSaved to config.json automatically.",
                 bg=BG2, fg=FG_DIM, font=(FONT_UI, 9)).pack(pady=(0, 12))

        fields = [
            ("X min  (forward, mm)",           "ws_x_min", self.WS_X_MIN),
            ("X max  (forward, mm)",           "ws_x_max", self.WS_X_MAX),
            ("Y min  (lateral, mm)",           "ws_y_min", self.WS_Y_MIN),
            ("Y max  (lateral, mm)",           "ws_y_max", self.WS_Y_MAX),
            ("Z min  (mm, neg=below table)",   "ws_z_min", self.WS_Z_MIN),
            ("Z max  (high up, mm)",           "ws_z_max", self.WS_Z_MAX),
            ("T min  (EoAT tilt, °)",          "ws_t_min", self.WS_T_MIN),
            ("T max  (EoAT tilt, °)",          "ws_t_max", self.WS_T_MAX),
        ]

        entries = {}
        grid = tk.Frame(dlg, bg=BG2)
        grid.pack(padx=24, pady=4)
        for row_i, (label, key, current) in enumerate(fields):
            tk.Label(grid, text=label, bg=BG2, fg=FG,
                     font=(FONT_UI, 10), width=22, anchor="w").grid(
                         row=row_i, column=0, padx=(0, 12), pady=4, sticky="w")
            var = tk.StringVar(value=str(current))
            e = tk.Entry(grid, textvariable=var, bg=BG3, fg=ACCENT,
                         insertbackground=ACCENT, font=(FONT_HEX, 11),
                         width=8, relief="flat", bd=4)
            e.grid(row=row_i, column=1, pady=4)
            entries[key] = var

        err_lbl = tk.Label(dlg, text="", bg=BG2, fg=RED, font=(FONT_UI, 9))
        err_lbl.pack(pady=4)

        def apply():
            try:
                vals = {k: int(v.get()) for k, v in entries.items()}
            except ValueError:
                err_lbl.config(text="All fields must be integers.")
                return
            # Basic sanity checks
            errs = []
            if vals["ws_x_min"] >= vals["ws_x_max"]:
                errs.append("X min must be < X max")
            if vals["ws_y_min"] >= vals["ws_y_max"]:
                errs.append("Y min must be < Y max")
            if vals["ws_z_min"] >= vals["ws_z_max"]:
                errs.append("Z min must be < Z max")
            if vals["ws_t_min"] >= vals["ws_t_max"]:
                errs.append("T min must be < T max")
            if vals["ws_z_min"] < -200:
                errs.append("Z min must be >= -200 mm")
            if vals["ws_z_max"] > 450:
                errs.append("Z max must be ≤ 450 mm")
            if errs:
                err_lbl.config(text="\n".join(errs))
                return
            self._ws_apply(vals)
            dlg.destroy()

        def reset_defaults():
            defs = ws_config.DEFAULTS
            for key, var in entries.items():
                var.set(str(defs[key]))
            err_lbl.config(text="")

        btn_row = tk.Frame(dlg, bg=BG2)
        btn_row.pack(pady=16)
        hex_btn(btn_row, "✓  Apply & Save", apply, color=ACCENT, fg=BG).pack(
            side="left", padx=8)
        hex_btn(btn_row, "↺  Restore Defaults", reset_defaults,
                color=BG3, fg=FG).pack(side="left", padx=8)
        hex_btn(btn_row, "✕  Cancel", dlg.destroy, color=BG3, fg=RED).pack(
            side="left", padx=8)

        # Centre dialog over main window
        self.update_idletasks()
        x = self.winfo_x() + (self.winfo_width()  - dlg.winfo_reqwidth())  // 2
        y = self.winfo_y() + (self.winfo_height() - dlg.winfo_reqheight()) // 2
        dlg.geometry(f"+{x}+{y}")

    def _ws_apply(self, vals: dict):
        """Apply new envelope values, update all widgets, and save to disk."""
        self.WS_X_MIN = vals["ws_x_min"]
        self.WS_X_MAX = vals["ws_x_max"]
        self.WS_Y_MIN = vals["ws_y_min"]
        self.WS_Y_MAX = vals["ws_y_max"]
        self.WS_Z_MIN = vals["ws_z_min"]
        self.WS_Z_MAX = vals["ws_z_max"]
        self.WS_T_MIN = vals["ws_t_min"]
        self.WS_T_MAX = vals["ws_t_max"]

        # Update info label
        self._ws_info_lbl.config(text=self._ws_info_text())

        # Update Z vertical scale range and all horizontal slider ranges
        self._z_scale.config(from_=self.WS_Z_MAX, to=self.WS_Z_MIN)
        self._apply_slider_ranges()
        self._z_update_hint()

        # Save to config.json
        ws_config.save({
            "ws_x_min": self.WS_X_MIN, "ws_x_max": self.WS_X_MAX,
            "ws_y_min": self.WS_Y_MIN, "ws_y_max": self.WS_Y_MAX,
            "ws_z_min": self.WS_Z_MIN, "ws_z_max": self.WS_Z_MAX,
            "ws_t_min": self.WS_T_MIN, "ws_t_max": self.WS_T_MAX,
            "ws_enabled": self.ws_limit_var.get(),
        })

        self._ik_update_preview()
        self._pad_redraw()

    def _ws_slider_range(self, key):
        """Return the (from_, to) range for a slider given current lock state."""
        if self.ws_limit_var.get():
            return {
                "x": (self.WS_X_MIN, self.WS_X_MAX),
                "y": (self.WS_Y_MIN, self.WS_Y_MAX),
                "z": (self.WS_Z_MIN, self.WS_Z_MAX),
                "t": (self.WS_T_MIN, self.WS_T_MAX),
            }[key]
        else:
            return self._full_ranges[key]

    def _apply_slider_ranges(self):
        """Physically set all slider from_/to to match current lock state."""
        for key, sc in self._ik_scales.items():
            lo, hi = self._ws_slider_range(key)
            sc.config(from_=lo, to=hi)
            # Clamp the current value into the new range
            v = self._ik_vars[key].get()
            self._ik_vars[key].set(max(lo, min(hi, v)))

    def _ws_toggle(self):
        """Enable/disable work envelope — physically resize sliders and save state."""
        self._apply_slider_ranges()
        ws_config.save({
            "ws_x_min": self.WS_X_MIN, "ws_x_max": self.WS_X_MAX,
            "ws_y_min": self.WS_Y_MIN, "ws_y_max": self.WS_Y_MAX,
            "ws_z_min": self.WS_Z_MIN, "ws_z_max": self.WS_Z_MAX,
            "ws_t_min": self.WS_T_MIN, "ws_t_max": self.WS_T_MAX,
            "ws_enabled": self.ws_limit_var.get(),
        })
        self._ik_update_preview()
        self._pad_redraw()

    def _ik_clamp(self, x, y, z, t):
        """Clamp XYZ to work envelope if lock is on."""
        if self.ws_limit_var.get():
            x = max(self.WS_X_MIN, min(self.WS_X_MAX, x))
            y = max(self.WS_Y_MIN, min(self.WS_Y_MAX, y))
            z = max(self.WS_Z_MIN, min(self.WS_Z_MAX, z))
            t = max(self.WS_T_MIN, min(self.WS_T_MAX, t))
        return x, y, z, t

    def _ik_slider_moved(self, key):
        """Called when any slider moves. Sliders are physically constrained
        to the envelope limits, so no extra clamping needed here."""
        self._ik_update_preview()
        if key in ("x", "y"):
            self._pad_redraw()

    def _ik_update_preview(self, _=None):
        """Compute Python IK preview. Movement always uses firmware T=1041."""
        x = self._ik_vars["x"].get()
        y = self._ik_vars["y"].get()
        z = self._ik_vars["z"].get()
        t = self._ik_vars["t"].get()
        x, y, z, t = self._ik_clamp(x, y, z, t)
        elbow_up = self.ik_elbow_up.get()

        joints = inverse_kinematics(x, y, z, t, elbow_up)
        if joints is None:
            joints = inverse_kinematics(x, y, z, t, not elbow_up)

        if joints is None:
            for v in self._ik_sol_vars.values():
                v.set("—")
            if not workspace_reachable(x, y, z, t):
                self._ik_status_var.set(
                    "✗  Out of reach  (max ~400mm horizontal from base axis)")
                self.ik_status_lbl.config(fg=RED)
            else:
                self._ik_status_var.set(
                    "⚠  Preview N/A (wrist at limit) — firmware IK will attempt")
                self.ik_status_lbl.config(fg=YELLOW)
        else:
            self._ik_sol_vars["b"].set(f"{joints.b:+.1f}°")
            self._ik_sol_vars["s"].set(f"{joints.s:+.1f}°")
            self._ik_sol_vars["e"].set(f"{joints.e:+.1f}°")
            self._ik_sol_vars["h"].set(f"{joints.h:+.1f}°")
            inside = "  [locked 300x300]" if self.ws_limit_var.get() else ""
            r = math.sqrt(x*x + y*y)
            self._ik_status_var.set(
                f"✓  IK OK — horiz {r:.0f}mm  Z {z:.0f}mm{inside}")
            self.ik_status_lbl.config(fg=GREEN)

    def _ik_send(self):
        """Send IK move via T=1041 (firmware onboard IK)."""
        if not self.arm.connected:
            messagebox.showwarning("Not connected", "Connect to the arm first.")
            return
        x = self._ik_vars["x"].get()
        y = self._ik_vars["y"].get()
        z = self._ik_vars["z"].get()
        t = self._ik_vars["t"].get()
        x, y, z, t = self._ik_clamp(x, y, z, t)
        spd = self.ik_spd.get()

        if not workspace_reachable(x, y, z, t):
            messagebox.showerror("Out of reach",
                f"Position ({x:.0f}, {y:.0f}, {z:.0f}) mm is outside the arm's workspace.")
            return

        cmd = make_firmware_ik_cmd(x, y, z, t, speed=spd)
        self.arm.send_raw(cmd)
        self._console_log(f"IK TX: {json.dumps(cmd, separators=(',', ':'))}")

    def _ik_go_home(self):
        self._safe(self.arm.go_home)
        # Home is at X=400mm; clamped to envelope X=350 for sliders
        self._ik_vars["x"].set(min(350, self.WS_X_MAX))
        self._ik_vars["y"].set(0)
        self._ik_vars["z"].set(max(62, self.WS_Z_MIN))
        self._ik_vars["t"].set(0)
        self._ik_update_preview()
        self._pad_redraw()

    def _ik_copy_fk(self):
        """Copy current FK readout into target sliders."""
        for key, v in self._fk_display_vars.items():
            txt = v.get().replace("°", "").strip()
            if txt and txt != "—":
                try:
                    val = float(txt)
                    if self.ws_limit_var.get():
                        limits = {"x": (self.WS_X_MIN, self.WS_X_MAX),
                                  "y": (self.WS_Y_MIN, self.WS_Y_MAX),
                                  "z": (self.WS_Z_MIN, self.WS_Z_MAX),
                                  "t": (self.WS_T_MIN, self.WS_T_MAX)}
                        if key in limits:
                            val = max(limits[key][0], min(limits[key][1], val))
                    self._ik_vars[key].set(val)
                except ValueError:
                    pass
        self._ik_update_preview()
        self._pad_redraw()

    def _update_fk_display(self, joints_deg: dict):
        """Compute FK from feedback joint angles and update the IK tab display."""
        try:
            j = JointAngles(
                b=joints_deg.get("b", 0.0),
                s=joints_deg.get("s", 0.0),
                e=joints_deg.get("e", 0.0),
                h=joints_deg.get("h", 0.0),
            )
            pose = forward_kinematics(j)
            self._fk_display_vars["x"].set(f"{pose.x:.1f}")
            self._fk_display_vars["y"].set(f"{pose.y:.1f}")
            self._fk_display_vars["z"].set(f"{pose.z:.1f}")
            self._fk_display_vars["t"].set(f"{pose.t:.1f}°")
            # Draw FK dot on pad
            self._last_fk_pose = pose
            self._pad_redraw(fk_pose=pose)
        except Exception:
            pass

    # ── XY Top-Down Pad ───────────────────────────────────────────────────────
    # Orientation (after 90° CCW rotation from user request):
    #   Pad horizontal axis → world X (forward), left=near, right=far
    #   Pad vertical axis   → world Y (lateral), bottom=right(-), top=left(+)
    #
    #   px = X mapped to horizontal  (left=0mm, right=400mm)
    #   py = Y mapped to vertical    (top=+200mm, bottom=-200mm)  ← inverted

    def _pad_world_to_px(self, x, y):
        """Convert world mm to canvas pixel after 90° CCW rotation.
        X (forward) → horizontal (right = far)
        Y (lateral) → vertical   (top = left/+Y)
        """
        S = self._PAD
        px = int(x / 400 * S)                  # X → horizontal
        py = int((1.0 - (y + 200) / 400) * S)  # Y → vertical (inverted: +Y at top)
        return px, py

    def _pad_px_to_world(self, px, py):
        """Convert canvas pixel to world mm."""
        S = self._PAD
        x = (px / S) * 400
        y = (1.0 - py / S) * 400 - 200
        return x, y

    def _pad_redraw(self, fk_pose=None):
        """Redraw the XY top-down workspace pad."""
        c = self._pad
        S = self._PAD
        c.delete("all")

        # Background
        c.create_rectangle(0, 0, S, S, fill=BG, outline="")

        # Grid lines
        for mm in range(0, 401, 50):
            # Vertical lines = constant X (forward distance)
            px, _ = self._pad_world_to_px(mm, 0)
            c.create_line(px, 0, px, S, fill="#1e2235", width=1)
            if mm % 100 == 0 and mm > 0:
                c.create_text(px + 2, S - 10, text=f"{mm}",
                              fill=FG_DIM, font=("Courier New", 7), anchor="nw")
        for mm in range(-200, 201, 50):
            # Horizontal lines = constant Y (lateral)
            _, py = self._pad_world_to_px(0, mm)
            c.create_line(0, py, S, py, fill="#1e2235", width=1)
            if mm != 0:
                c.create_text(4, py - 2, text=f"{mm:+d}",
                              fill=FG_DIM, font=("Courier New", 7), anchor="nw")

        # Work envelope rectangle
        wx1, wy1 = self._pad_world_to_px(self.WS_X_MIN, self.WS_Y_MAX)
        wx2, wy2 = self._pad_world_to_px(self.WS_X_MAX, self.WS_Y_MIN)
        locked = self.ws_limit_var.get()
        env_color = ACCENT if locked else "#334"
        c.create_rectangle(wx1, wy1, wx2, wy2,
                           outline=env_color, width=2, dash=(4, 2))
        lbl_x = self.WS_X_MIN
        lbl_y = self.WS_Y_MAX
        lx, ly = self._pad_world_to_px(lbl_x, lbl_y)
        ws_w = self.WS_X_MAX - self.WS_X_MIN
        ws_d = self.WS_Y_MAX - self.WS_Y_MIN
        c.create_text(lx + 4, ly + 8,
                      text=f"{ws_w}×{ws_d}mm",
                      fill=env_color, font=("Courier New", 7), anchor="nw")

        # Base position (origin)
        bx, by = self._pad_world_to_px(0, 0)
        c.create_oval(bx - 5, by - 5, bx + 5, by + 5, fill="#555", outline=FG_DIM)
        c.create_text(bx + 4, by - 8, text="base",
                      fill=FG_DIM, font=("Courier New", 7), anchor="w")

        # Max reach arc (semicircle in front of base)
        r_px = int(MAX_REACH / 400 * S)
        c.create_arc(bx - r_px, by - r_px, bx + r_px, by + r_px,
                     start=-90, extent=180, style="arc",
                     outline="#2a3050", width=1)

        # FK dot (current arm position from feedback)
        pose_to_draw = fk_pose or (self._last_fk_pose if hasattr(self, "_last_fk_pose") else None)
        if pose_to_draw:
            fx, fy = self._pad_world_to_px(pose_to_draw.x, pose_to_draw.y)
            c.create_oval(fx - 5, fy - 5, fx + 5, fy + 5, fill=YELLOW, outline="")
            c.create_text(fx + 8, fy - 6, text="actual",
                          fill=YELLOW, font=("Courier New", 7))

        # Target crosshair
        tx = self._ik_vars["x"].get()
        ty = self._ik_vars["y"].get()
        cx, cy = self._pad_world_to_px(tx, ty)
        ccolor = GREEN if locked and (
            self.WS_X_MIN <= tx <= self.WS_X_MAX and
            self.WS_Y_MIN <= ty <= self.WS_Y_MAX) else ACCENT2
        size = 8
        c.create_line(cx - size, cy, cx + size, cy, fill=ccolor, width=2)
        c.create_line(cx, cy - size, cx, cy + size, fill=ccolor, width=2)
        c.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill=ccolor, outline="")
        c.create_text(cx + 10, cy - 8,
                      text=f"X{tx:.0f} Y{ty:.0f}",
                      fill=ccolor, font=("Courier New", 7))

        # Axis labels
        c.create_text(S // 2, S - 6, text="X → forward (mm)",
                      fill=FG_DIM, font=("Courier New", 7))
        c.create_text(6, S // 2, text="Y\n+\n←",
                      fill=FG_DIM, font=("Courier New", 7))

    def _pad_click(self, event):
        """Click/drag on the XY pad sets the X and Y target sliders."""
        S = self._PAD
        px = max(0, min(S, event.x))
        py = max(0, min(S, event.y))
        x, y = self._pad_px_to_world(px, py)
        if self.ws_limit_var.get():
            x = max(self.WS_X_MIN, min(self.WS_X_MAX, x))
            y = max(self.WS_Y_MIN, min(self.WS_Y_MAX, y))
        else:
            x = max(0, min(400, x))
            y = max(-200, min(200, y))
        self._ik_vars["x"].set(round(x))
        self._ik_vars["y"].set(round(y))
        self._ik_update_preview()
        self._pad_redraw()

    # ── Connect Tab ───────────────────────────────────────────────────────────

    def _build_connect_tab(self):
        p = self.tab_connect
        pad = dict(padx=24, pady=12)

        section(p, "SERIAL PORT").pack(fill="x", padx=16, pady=(16, 4))

        row = tk.Frame(p, bg=BG2)
        row.pack(**pad, anchor="w")
        tk.Label(row, text="Port:", bg=BG2, fg=FG,
                 font=(FONT_UI, 10)).pack(side="left", padx=(0, 8))
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(row, textvariable=self.port_var, width=22,
                                     state="readonly")
        self.port_cb.pack(side="left")
        hex_btn(row, "Refresh", self._refresh_ports, color=BG3, fg=FG).pack(
            side="left", padx=8)

        row2 = tk.Frame(p, bg=BG2)
        row2.pack(anchor="w", padx=24, pady=4)
        self.conn_btn = hex_btn(row2, "CONNECT", self._toggle_connect,
                                color=GREEN, fg=BG)
        self.conn_btn.pack(side="left", padx=(0, 12))
        hex_btn(row2, "Reset", self._arm_reset,
                color=ACCENT2, fg=BG).pack(side="left", padx=4)
        hex_btn(row2, "Go Home", lambda: self._safe(self.arm.go_home),
                color=BG3, fg=FG).pack(side="left", padx=4)
        hex_btn(row2, "Torque ON", lambda: self._safe(self.arm.set_torque, True),
                color=BG3, fg=FG).pack(side="left", padx=4)
        hex_btn(row2, "Torque OFF", lambda: self._safe(self.arm.set_torque, False),
                color=BG3, fg=FG).pack(side="left", padx=4)

        section(p, "LED").pack(fill="x", padx=16, pady=(16, 4))
        led_row = tk.Frame(p, bg=BG2)
        led_row.pack(anchor="w", padx=24, pady=8)
        tk.Label(led_row, text="Brightness:", bg=BG2, fg=FG,
                 font=(FONT_UI, 10)).pack(side="left", padx=(0, 8))
        self.led_var = tk.IntVar(value=128)
        tk.Scale(led_row, variable=self.led_var, from_=0, to=255,
                 orient="horizontal", length=200, resolution=1,
                 bg=BG2, fg=FG, troughcolor=BG3, highlightthickness=0,
                 activebackground=YELLOW, sliderrelief="flat").pack(side="left")
        hex_btn(led_row, "Set LED", lambda: self._safe(self.arm.set_led,
                self.led_var.get()), color=YELLOW, fg=BG).pack(side="left", padx=8)

        section(p, "COMPLIANCE / SOFT MODE").pack(fill="x", padx=16, pady=(16, 4))
        comp_row = tk.Frame(p, bg=BG2)
        comp_row.pack(anchor="w", padx=24, pady=8)
        hex_btn(comp_row, "Enable Compliance",
                lambda: self._safe(self.arm.set_dynamic_adaptation, True),
                color=ACCENT).pack(side="left", padx=(0, 8))
        hex_btn(comp_row, "Disable Compliance",
                lambda: self._safe(self.arm.set_dynamic_adaptation, False),
                color=BG3, fg=FG).pack(side="left")

    # ── Cartesian Tab ─────────────────────────────────────────────────────────

    def _build_cartesian_tab(self):
        p = self.tab_cartesian
        section(p, "END-EFFECTOR POSITION  (mm)").pack(fill="x", padx=16, pady=(16, 4))

        axes = [("X  (mm)", "x", -500, 500),
                ("Y  (mm)", "y", -500, 500),
                ("Z  (mm)", "z",    0, 600),
                ("Wrist  (°)", "t", -180, 180)]
        self._cart_vars = {}
        for lbl_txt, key, mn, mx in axes:
            row = tk.Frame(p, bg=BG2)
            row.pack(padx=24, pady=6, anchor="w")
            tk.Label(row, text=lbl_txt, bg=BG2, fg=FG,
                     font=(FONT_UI, 10, "bold"), width=12, anchor="w").pack(side="left")
            var = tk.DoubleVar(value=0.0)
            self._cart_vars[key] = var
            tk.Scale(row, variable=var, from_=mn, to=mx,
                     orient="horizontal", resolution=1, length=300,
                     bg=BG2, fg=FG, troughcolor=BG3, highlightthickness=0,
                     activebackground=ACCENT, sliderrelief="flat").pack(side="left")
            tk.Label(row, textvariable=var, bg=BG2, fg=ACCENT,
                     font=(FONT_HEX, 10), width=6).pack(side="left", padx=6)

        section(p, "SPEED & ACCEL").pack(fill="x", padx=16, pady=(12, 4))
        sp_row = tk.Frame(p, bg=BG2)
        sp_row.pack(padx=24, pady=6, anchor="w")
        for lbl_txt, default, mx in [("Speed:", 800, 4096), ("Accel:", 10, 254)]:
            tk.Label(sp_row, text=lbl_txt, bg=BG2, fg=FG,
                     font=(FONT_UI, 10), width=7, anchor="w").pack(side="left")
        self.cart_spd = tk.IntVar(value=800)
        self.cart_acc = tk.IntVar(value=10)
        tk.Scale(sp_row, variable=self.cart_spd, from_=1, to=4096,
                 orient="horizontal", length=180, bg=BG2, fg=FG,
                 troughcolor=BG3, highlightthickness=0,
                 activebackground=ACCENT2, sliderrelief="flat").pack(side="left")
        tk.Label(sp_row, textvariable=self.cart_spd, bg=BG2, fg=ACCENT2,
                 font=(FONT_HEX, 10), width=5).pack(side="left", padx=(0, 16))
        tk.Scale(sp_row, variable=self.cart_acc, from_=1, to=254,
                 orient="horizontal", length=120, bg=BG2, fg=FG,
                 troughcolor=BG3, highlightthickness=0,
                 activebackground=ACCENT2, sliderrelief="flat").pack(side="left")
        tk.Label(sp_row, textvariable=self.cart_acc, bg=BG2, fg=ACCENT2,
                 font=(FONT_HEX, 10), width=4).pack(side="left")

        btn_row = tk.Frame(p, bg=BG2)
        btn_row.pack(padx=24, pady=16, anchor="w")
        hex_btn(btn_row, "Send Move", self._send_cartesian,
                color=ACCENT, fg=BG).pack(side="left", padx=(0, 12))
        hex_btn(btn_row, "Reset", self._arm_reset,
                color=ACCENT2, fg=BG).pack(side="left", padx=(0, 6))
        hex_btn(btn_row, "Home", lambda: self._safe(self.arm.go_home),
                color=BG3, fg=FG).pack(side="left")

    def _send_cartesian(self):
        self._safe(self.arm.move_to,
                   self._cart_vars["x"].get(),
                   self._cart_vars["y"].get(),
                   self._cart_vars["z"].get(),
                   self._cart_vars["t"].get(),
                   self.cart_spd.get(),
                   self.cart_acc.get())

    # ── Joints Tab ────────────────────────────────────────────────────────────

    def _build_joints_tab(self):
        p = self.tab_joints
        section(p, "INDIVIDUAL JOINTS  (degrees)").pack(fill="x", padx=16, pady=(16, 4))

        joints = [("Base  (J1)", 1), ("Shoulder  (J2)", 2),
                  ("Elbow  (J3)", 3), ("Hand/Wrist  (J4)", 4)]
        self._joint_sliders = {}
        for name, jid in joints:
            s = JointSlider(p, name)
            s.pack(padx=24, pady=8, anchor="w")
            self._joint_sliders[jid] = s

        row = tk.Frame(p, bg=BG2)
        row.pack(padx=24, pady=4, anchor="w")
        tk.Label(row, text="Speed:", bg=BG2, fg=FG,
                 font=(FONT_UI, 10), width=7, anchor="w").pack(side="left")
        self.joint_spd = tk.IntVar(value=800)
        tk.Scale(row, variable=self.joint_spd, from_=1, to=4096,
                 orient="horizontal", length=200, bg=BG2, fg=FG,
                 troughcolor=BG3, highlightthickness=0,
                 activebackground=ACCENT2, sliderrelief="flat").pack(side="left")
        tk.Label(row, textvariable=self.joint_spd, bg=BG2, fg=ACCENT2,
                 font=(FONT_HEX, 10), width=5).pack(side="left")

        btn_row = tk.Frame(p, bg=BG2)
        btn_row.pack(padx=24, pady=16, anchor="w")
        hex_btn(btn_row, "Send All Joints", self._send_all_joints,
                color=ACCENT, fg=BG).pack(side="left", padx=(0, 8))
        hex_btn(btn_row, "Reset", self._arm_reset,
                color=ACCENT2, fg=BG).pack(side="left", padx=(0, 8))
        for name, jid in joints:
            short = name.split()[0]
            hex_btn(btn_row, f"Send {short}",
                    lambda j=jid: self._send_single_joint(j),
                    color=BG3, fg=FG).pack(side="left", padx=4)

    def _send_all_joints(self):
        spd = self.joint_spd.get()
        self._safe(self.arm.move_all_joints,
                   self._joint_sliders[1].val.get(),
                   self._joint_sliders[2].val.get(),
                   self._joint_sliders[3].val.get(),
                   self._joint_sliders[4].val.get(),
                   spd)

    def _send_single_joint(self, jid):
        angle = self._joint_sliders[jid].val.get()
        self._safe(self.arm.move_joint, jid, angle, self.joint_spd.get())

    # ── Feedback Tab ──────────────────────────────────────────────────────────

    def _build_feedback_tab(self):
        p = self.tab_feedback
        section(p, "JOINT ANGLES  (°)").pack(fill="x", padx=16, pady=(16, 4))
        self._fb_angles = {}
        angle_frame = tk.Frame(p, bg=BG2)
        angle_frame.pack(padx=24, pady=4, fill="x")
        for name, key in [("Base", "b"), ("Shoulder", "s"),
                           ("Elbow", "e"), ("Hand", "h")]:
            bar = FeedbackBar(angle_frame, name, unit="°")
            bar.pack(side="left", padx=12, pady=4)
            self._fb_angles[key] = bar

        section(p, "SERVO TELEMETRY").pack(fill="x", padx=16, pady=(16, 4))
        tele = tk.Frame(p, bg=BG2)
        tele.pack(padx=24, pady=4, fill="x")
        self._fb_tele = {}
        for name, key, unit in [
            ("Voltage", "vol", "V"), ("Current", "cur", "mA"),
            ("Temp", "tmp", "°C"),  ("Load", "ld", ""),
            ("Speed", "spd", "rpm"),
        ]:
            bar = FeedbackBar(tele, name, unit=unit)
            bar.pack(side="left", padx=12, pady=4)
            self._fb_tele[key] = bar

        section(p, "CONTROLS").pack(fill="x", padx=16, pady=(16, 4))
        ctrl = tk.Frame(p, bg=BG2)
        ctrl.pack(padx=24, pady=8, anchor="w")
        hex_btn(ctrl, "Request Feedback", self._req_feedback,
                color=ACCENT, fg=BG).pack(side="left", padx=(0, 12))
        self.auto_poll_var = tk.BooleanVar(value=False)
        tk.Checkbutton(ctrl, text="Auto-poll (1 Hz)", variable=self.auto_poll_var,
                       bg=BG2, fg=FG, selectcolor=BG3,
                       activebackground=BG2, font=(FONT_UI, 10)).pack(side="left")

        section(p, "RAW FEEDBACK LOG").pack(fill="x", padx=16, pady=(12, 4))
        self.fb_log = scrolledtext.ScrolledText(p, height=8, bg=BG, fg=GREEN,
                                                font=(FONT_HEX, 9),
                                                insertbackground=ACCENT,
                                                relief="flat", bd=0)
        self.fb_log.pack(padx=16, pady=4, fill="both", expand=True)
        self.arm.add_feedback_callback(self._on_feedback)

    def _req_feedback(self):
        self._safe(self.arm.request_feedback)

    def _on_feedback(self, data: dict):
        """Called from RX thread — must use after() for UI updates."""
        self.after(0, self._update_feedback_ui, data)

    def _update_feedback_ui(self, data: dict):
        # Angles
        for key, bar in self._fb_angles.items():
            if key in data:
                bar.set(data[key])
        # Telemetry (single servo, first returned)
        for key, bar in self._fb_tele.items():
            if key in data:
                bar.set(data[key])
        # Log
        line = json.dumps(data, separators=(",", ":")) + "\n"
        self.fb_log.insert("end", line)
        self.fb_log.see("end")
        # Update joint sliders to match
        angle_map = {"b": 1, "s": 2, "e": 3, "h": 4}
        for key, jid in angle_map.items():
            if key in data:
                self._joint_sliders[jid].set_external(data[key])
        # Update FK display in IK tab (feedback gives normalised degrees)
        if any(k in data for k in ("b", "s", "e", "h")):
            self._update_fk_display({k: data.get(k, 0.0) for k in "bseh"})

    def _poll_feedback(self):
        """Periodic auto-poll if enabled."""
        if self.auto_poll_var.get() if hasattr(self, "auto_poll_var") else False:
            if self.arm.connected:
                self.arm.request_feedback()
        self.after(1000, self._poll_feedback)

    # ── Sequence Tab ──────────────────────────────────────────────────────────

    def _build_sequence_tab(self):
        p = self.tab_seq
        section(p, "SAVED SEQUENCES").pack(fill="x", padx=16, pady=(16, 4))

        list_frame = tk.Frame(p, bg=BG2)
        list_frame.pack(padx=24, pady=8, fill="x")

        self.seq_listbox = tk.Listbox(list_frame, bg=BG, fg=FG, selectbackground=ACCENT,
                                      selectforeground=BG, font=(FONT_HEX, 10),
                                      height=8, relief="flat", bd=0,
                                      activestyle="none")
        self.seq_listbox.pack(side="left", fill="both", expand=True)
        sb = tk.Scrollbar(list_frame, command=self.seq_listbox.yview, bg=BG3)
        sb.pack(side="right", fill="y")
        self.seq_listbox.config(yscrollcommand=sb.set)

        btn_row = tk.Frame(p, bg=BG2)
        btn_row.pack(padx=24, pady=8, anchor="w")
        hex_btn(btn_row, "Run", self._run_sequence, color=GREEN, fg=BG).pack(side="left", padx=(0, 8))
        hex_btn(btn_row, "Stop", self._stop_sequence, color=RED, fg=FG).pack(side="left", padx=(0, 8))
        hex_btn(btn_row, "Refresh", self._refresh_sequences, color=BG3, fg=FG).pack(side="left", padx=(0, 8))
        hex_btn(btn_row, "Delete", self._delete_sequence, color=BG3, fg=RED).pack(side="left")

        section(p, "PROGRESS").pack(fill="x", padx=16, pady=(12, 4))
        self.seq_progress_lbl = tk.Label(p, text="—", bg=BG2, fg=FG_DIM,
                                          font=(FONT_UI, 10))
        self.seq_progress_lbl.pack(padx=24, anchor="w")
        self.seq_progress = ttk.Progressbar(p, mode="determinate", length=500)
        self.seq_progress.pack(padx=24, pady=8, fill="x")

        section(p, "CREATE / IMPORT").pack(fill="x", padx=16, pady=(12, 4))
        cr_row = tk.Frame(p, bg=BG2)
        cr_row.pack(padx=24, pady=8, anchor="w")
        hex_btn(cr_row, "Import JSON", self._import_sequence,
                color=ACCENT, fg=BG).pack(side="left", padx=(0, 8))
        hex_btn(cr_row, "Export Selected", self._export_sequence,
                color=BG3, fg=FG).pack(side="left")

        self._refresh_sequences()

    def _refresh_sequences(self):
        self.seq_listbox.delete(0, "end")
        for name in self.seq_mgr.list_sequences():
            self.seq_listbox.insert("end", name)

    def _run_sequence(self):
        sel = self.seq_listbox.curselection()
        if not sel:
            messagebox.showwarning("No selection", "Select a sequence first.")
            return
        name = self.seq_listbox.get(sel[0])
        seq_data = self.seq_mgr.load(name)
        if not seq_data:
            return
        total = len(seq_data.get("steps", []))

        def on_step(i, t, _step):
            self.after(0, lambda: [
                self.seq_progress_lbl.config(text=f"Step {i+1} / {t}  —  {name}"),
                self.seq_progress.config(value=int((i / max(t, 1)) * 100)),
            ])

        def on_done(completed):
            self.after(0, lambda: [
                self.seq_progress.config(value=100 if completed else 0),
                self.seq_progress_lbl.config(
                    text=f"{'✓ Completed' if completed else '■ Stopped'}  —  {name}"),
            ])

        if not self.arm.connected:
            messagebox.showerror("Not connected", "Connect to the arm first.")
            return
        self.seq_mgr.run(self.arm, name, on_step=on_step, on_done=on_done)

    def _stop_sequence(self):
        self.seq_mgr.stop()

    def _import_sequence(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if not path:
            return
        with open(path) as f:
            data = json.load(f)
        name = data.get("name") or os.path.splitext(os.path.basename(path))[0]
        self.seq_mgr.save(name, data.get("steps", []), data.get("description", ""))
        self._refresh_sequences()
        messagebox.showinfo("Imported", f"Sequence '{name}' imported.")

    def _export_sequence(self):
        sel = self.seq_listbox.curselection()
        if not sel:
            return
        name = self.seq_listbox.get(sel[0])
        data = self.seq_mgr.load(name)
        path = filedialog.asksaveasfilename(defaultextension=".json",
                                             initialfile=f"{name}.json",
                                             filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w") as f:
                json.dump(data, f, indent=2)
            messagebox.showinfo("Exported", f"Saved to {path}")

    def _delete_sequence(self):
        sel = self.seq_listbox.curselection()
        if not sel:
            return
        name = self.seq_listbox.get(sel[0])
        if messagebox.askyesno("Delete", f"Delete sequence '{name}'?"):
            self.seq_mgr.delete(name)
            self._refresh_sequences()

    # ── Console Tab ───────────────────────────────────────────────────────────

    def _build_console_tab(self):
        p = self.tab_console
        section(p, "RAW JSON CONSOLE").pack(fill="x", padx=16, pady=(16, 4))
        tk.Label(p, text='Type a JSON command and press Send or Enter.  '
                         'Example: {"T":131}',
                 bg=BG2, fg=FG_DIM, font=(FONT_UI, 9)).pack(padx=16, anchor="w")

        self.console_out = scrolledtext.ScrolledText(p, height=22, bg=BG, fg=GREEN,
                                                     font=(FONT_HEX, 9),
                                                     insertbackground=ACCENT,
                                                     relief="flat", bd=0)
        self.console_out.pack(padx=16, pady=8, fill="both", expand=True)

        in_row = tk.Frame(p, bg=BG2)
        in_row.pack(padx=16, pady=4, fill="x")
        self.console_in = tk.Entry(in_row, bg=BG3, fg=FG, insertbackground=ACCENT,
                                   font=(FONT_HEX, 10), relief="flat", bd=4)
        self.console_in.pack(side="left", fill="x", expand=True, ipady=4)
        self.console_in.bind("<Return>", lambda _: self._console_send())
        hex_btn(in_row, "Send", self._console_send, color=ACCENT, fg=BG).pack(
            side="left", padx=(8, 0))
        hex_btn(in_row, "Clear", self._console_clear, color=BG3, fg=FG).pack(
            side="left", padx=4)

        # Quick-command buttons
        quick = tk.Frame(p, bg=BG2)
        quick.pack(padx=16, pady=4, fill="x")
        tk.Label(quick, text="Quick:", bg=BG2, fg=FG_DIM,
                 font=(FONT_UI, 9)).pack(side="left", padx=(0, 8))
        quick_cmds = [
            ('Home', '{"T":131}'),
            ('Feedback', '{"T":105}'),
            ('Torque ON', '{"T":210,"cmd":1}'),
            ('Torque OFF', '{"T":210,"cmd":0}'),
            ('LED 255', '{"T":114,"led":255}'),
            ('LED 0', '{"T":114,"led":0}'),
        ]
        for lbl_txt, cmd in quick_cmds:
            hex_btn(quick, lbl_txt,
                    lambda c=cmd: self._console_send_cmd(c),
                    color=BG3, fg=FG).pack(side="left", padx=2)

        # Mirror all feedback to console
        self.arm.add_feedback_callback(
            lambda d: self.after(0, self._console_log,
                                 "RX: " + json.dumps(d, separators=(",", ":"))))

    def _console_send(self):
        txt = self.console_in.get().strip()
        if txt:
            self._console_send_cmd(txt)
            self.console_in.delete(0, "end")

    def _console_send_cmd(self, cmd_str: str):
        try:
            cmd = json.loads(cmd_str)
        except json.JSONDecodeError as e:
            self._console_log(f"JSON ERROR: {e}")
            return
        self._console_log(f"TX: {json.dumps(cmd, separators=(',', ':'))}")
        self._safe(self.arm.send_raw, cmd)

    def _console_log(self, text: str):
        self.console_out.insert("end", text + "\n")
        self.console_out.see("end")

    def _console_clear(self):
        self.console_out.delete("1.0", "end")

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports:
            self.port_cb.current(0)

    def _toggle_connect(self):
        if self.arm.connected:
            self.arm.disconnect()
            self.conn_btn.config(text="CONNECT", bg=GREEN, fg=BG)
            self.status_dot.config(fg=RED)
            self.status_lbl.config(text="DISCONNECTED", fg=RED)
        else:
            port = self.port_var.get()
            if not port:
                messagebox.showerror("No port", "Select a serial port first.")
                return
            self.arm.port = port
            if self.arm.connect():
                self.conn_btn.config(text="DISCONNECT", bg=RED, fg=FG)
                self.status_dot.config(fg=GREEN)
                self.status_lbl.config(text=f"CONNECTED  {port}", fg=GREEN)
            else:
                messagebox.showerror("Connection failed",
                                     f"Could not open {port}.\n"
                                     "Check the port and that the arm is powered on.")

    def _arm_reset(self):
        """
        Reset the arm to its factory default/init position (T=100 CMD_MOVE_INIT).
        This is a full firmware re-initialization — all joints return to their
        power-on angles (base=0, shoulder=π/2, elbow=π/2, hand=π).
        Also resets the IK sliders to reflect the new position.
        """
        if not self.arm.connected:
            messagebox.showwarning("Not connected", "Connect to the arm first.")
            return
        self.arm.send_raw({"T": 100})
        self._console_log("RESET: sent T=100 (CMD_MOVE_INIT) - arm returning to default position")
        # Reset IK sliders to clamped home values
        self._ik_vars["x"].set(min(self.WS_X_MAX, 350))
        self._ik_vars["y"].set(0)
        self._ik_vars["z"].set(max(self.WS_Z_MIN, 62))
        self._ik_vars["t"].set(0)
        self._ik_update_preview()
        self._pad_redraw()

    def _safe(self, fn, *args, **kwargs):
        """Call arm function only if connected; show warning otherwise."""
        if not self.arm.connected:
            messagebox.showwarning("Not connected", "Connect to the arm first.")
            return
        fn(*args, **kwargs)


def main():
    app = App()
    app.mainloop()


if __name__ == "__main__":
    main()

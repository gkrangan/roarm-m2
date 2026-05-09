# RoArm-M2-S Controller

A full-featured Python desktop application for controlling the [Waveshare RoArm-M2-S](https://www.waveshare.com/wiki/RoArm-M2-S) 4-DOF robotic arm over USB/Serial (UART).

---

## The Arm

| | |
|---|---|
| ![Arm folded vertical](images/arm_vertical.jpeg) | ![Arm extended horizontal](images/arm_extended.jpeg) |
| *Arm folded vertical — tape measure for scale* | *Arm at home position — fully extended horizontal* |

![Arm side view](images/arm_side.jpeg)
*Top-down view showing reach over the work surface*


---

## GUI Screenshots

| Connect Tab | IK Control Tab |
|---|---|
| ![Connect Tab](images/gui_connect_tab.png) | ![IK Control Tab](images/gui_ik_control_tab.png) |
| *Port selection, Reset, Torque, LED and Compliance controls* | *XY pad, work envelope, joint angle preview and Z height slider* |

---

## Features

| Tab | What it does |
|-----|-------------|
| **Connect** | Port scan, connect/disconnect, Reset to home, Torque lock, LED brightness, Compliance mode |
| **IK Control** | Inverse kinematics — specify X/Y/Z in mm. Live XY pad (click to move), Z height slider, joint angle preview, live FK readout from feedback |
| **Cartesian** | Direct X/Y/Z/T coordinate control with speed and acceleration |
| **Joints** | Individual joint angle control (J1–J4) or all simultaneously |
| **Feedback** | Live joint angles, servo voltage/current/temperature/load; auto-poll |
| **Sequences** | Run/stop/import/export JSON motion sequences with step progress |
| **Console** | Raw JSON command input, RX log, quick-command buttons |

---

## Hardware

- **Arm:** Waveshare RoArm-M2-S (4-DOF, ESP32 MCU)
- **Connection:** USB/Serial at 115,200 baud
- **Protocol:** JSON commands — `{"T": <cmd>, ...}`

### Arm Geometry

```
Base plate  (Z = 0mm = table surface)
  └─ Shoulder pivot    Z = 62mm    (D_BASE)
       └─ Upper arm    L = 160mm   (shoulder to elbow)
            └─ Forearm L = 160mm   (elbow to wrist)
                 └─ Wrist/EoAT  L = 80mm  (wrist to tip)

Max horizontal reach: 400mm (fully extended)
```

### Joint Limits (from Waveshare documentation)

| Joint | Range | Notes |
|-------|-------|-------|
| Base (b) | ±180° | Full 360° rotation |
| Shoulder (s) | ±90° | 0° = horizontal |
| Elbow (e) | −135° to +90° | Asymmetric, 225° total |
| Hand/Wrist (h) | ±118° | Wrist mode, 270° total |

---

## Setup

### Requirements

```bash
pip install pyserial
```

Python 3.8+ required. Uses built-in `tkinter` — no additional GUI dependencies.

### Finding your serial port

| OS | Typical port |
|----|-------------|
| Windows | `COM3`, `COM4` (check Device Manager) |
| macOS | `/dev/tty.usbserial-*` or `/dev/cu.usbserial-*` |
| Linux | `/dev/ttyUSB0` or `/dev/ttyACM0` |

**Linux only** — add yourself to the `dialout` group if the port is inaccessible:
```bash
sudo usermod -a -G dialout $USER
# log out and back in for this to take effect
```

### Running

```bash
cd roarm_controller_v2
python gui.py
```

On launch, the terminal immediately prints the arm's home position (no connection needed):

```
==============================================================
  RoArm-M2-S  -  Home (init) Position
==============================================================
  Arm geometry:  base_h=62mm  upper=160mm  fore=160mm  wrist=80mm

  Joint angles at home:
    Base     (b) =   +0.00 deg
    Shoulder (s) =   +0.00 deg   (0=horizontal)
    Elbow    (e) =   +0.00 deg   (0=fully extended)
    Hand     (h) =   +0.00 deg   (0=inline with forearm)

  End-effector at home:
    X =  +400.0 mm   forward from base
    Y =    +0.0 mm   lateral
    Z =   +62.0 mm   height above base plate
    T =    +0.0 deg  EoAT tilt vs horizontal
==============================================================
```

---

## IK Control Tab

The main control interface. Uses the arm's **onboard firmware IK solver** (`T=1041`) for all movement — the Python IK is used only for the joint angle preview display.

### XY Pad

Top-down view of your work surface:

```
     Y+ (arm's left)
          |
  base ---+---------------->  X (forward)
          |
     Y- (arm's right)
```

- **Click or drag** the pad to set X and Y simultaneously
- **Green crosshair** = current target position
- **Yellow dot** = actual arm position (live from feedback)
- **Dashed rectangle** = configured work envelope

### Work Envelope

Constrains the arm to your table area. Default 300×300mm footprint:

| Axis | Default range |
|------|--------------|
| X (forward) | 50 – 350 mm |
| Y (lateral) | −150 – +150 mm |
| Z (height) | −100 – +400 mm |
| T (EoAT tilt) | −90 – +90° |

- Toggle **Lock to envelope** to enable/disable the constraint
- Click **Configure** to edit any limit — saved to `config.json` automatically

> **Z coordinate note:** Z is measured from the base plate (= table surface level).
> Z = 62mm is the home height (shoulder pivot). Negative Z values allow the EoAT
> to reach near the table at greater forward distances (X > 300mm).

---

## Sequence Files

Sequences are JSON files in the `sequences/` folder:

```json
{
  "name": "pick_and_place",
  "description": "Pick at position A and place at position B",
  "steps": [
    {"T": 131, "_delay": 1.0},
    {"T": 1041, "x": 250, "y": 0, "z": 80, "t": 0, "spd": 600, "acc": 10, "_delay": 1.5},
    {"T": 1041, "x": 250, "y": 0, "z": 10, "t": 0, "spd": 400, "acc": 5,  "_delay": 1.2},
    {"T": 131, "_delay": 1.0}
  ]
}
```

- `"T"` — command type (see table below)
- `"_delay"` — pause in seconds after this step (default: 0.5s)

---

## Key JSON Commands

| T | Command | Parameters |
|---|---------|-----------|
| 100 | **Reset** — full re-init, same as power-on | — |
| 131 | Go to home position | — |
| 1041 | **Move to XYZ** (firmware IK — preferred) | x, y, z (mm), t (deg), spd, acc |
| 122 | All joints simultaneously | b, s, e, h (deg), spd |
| 121 | Single joint | joint (1–4), angle (deg), spd |
| 105 | Request feedback (angles + EoAT position) | — |
| 210 | Torque lock | cmd: 0=off, 1=on |
| 112 | Compliance / soft mode | mode: 0=off, 1=on |
| 114 | LED brightness | led: 0–255 |

---

## Project Structure

```
roarm_controller_v2/
├── gui.py                   <- Launch this
├── config.json              <- Auto-generated, stores envelope settings
├── requirements.txt
├── README.md
├── images/
│   ├── arm_vertical.jpeg    <- Arm folded, tape measure for scale
│   ├── arm_extended.jpeg    <- Arm at home position (fully extended)
│   └── arm_side.jpeg        <- Top-down view over work surface
├── roarm/
│   ├── __init__.py
│   ├── arm.py               <- Serial communication (RoArm class)
│   ├── kinematics.py        <- Forward/inverse kinematics + joint limits
│   ├── sequences.py         <- Sequence manager
│   └── config.py            <- Work envelope persistence
└── sequences/
    ├── demo_wave.json
    ├── demo_sweep.json
    └── pick_and_place.json
```

---

## Safety

- Keep hands clear of the arm's range of motion when powered on
- Use **Reset** to return to a known safe position at any time
- Enable **Torque OFF** before manually moving joints by hand
- The **work envelope lock** prevents commands outside your configured area
- Operating voltage: **7–12.6V** — do not exceed 12.6V

"""
RoArm-M2-S Kinematics Module
==============================

Joint limits from Waveshare official documentation
(RoArm-M2-S_Robotic_Arm_Control wiki + spec sheet):

  BASE      (b): 360 deg total -> -180 to +180 deg
  SHOULDER  (s): 180 deg total -> -90  to +90  deg
                 firmware: 0=horizontal, +90=up, -90=down
  ELBOW     (e): 225 deg total -> firmware -45 to +180 deg
                 in our normalised convention (norm = fw - 90): -135 to +90 deg
  HAND/WRIST(h): clamp mode 135 deg: firmware 45-180 deg -> norm -118 to 0 deg
                 wrist mode 270 deg: firmware 45-315 deg -> norm -118 to +118 deg
                 We use wrist-mode range as the outer limit.

Physical geometry (from Waveshare URDF):
  D_BASE  = 62 mm   shoulder pivot height above base plate / table surface
  L_UPPER = 160 mm  shoulder -> elbow
  L_FORE  = 160 mm  elbow -> wrist pivot
  L_WRIST =  80 mm  wrist pivot -> EoAT tip
  MAX_REACH = 400 mm (fully extended horizontal)

Angle conventions (normalised degrees, matching JSON feedback keys b/s/e/h):
  b  base yaw:    0=forward, CCW positive
  s  shoulder:    0=horizontal, +90=straight up, -90=straight down
  e  elbow:       0=fully extended, positive=bend upward
  h  hand/wrist:  0=inline with forearm, positive=tilt up

Firmware home (power-on): b=0, s=pi/2, e=pi/2, h=pi (radians)
Normalised home:           b=0, s=0,    e=0,    h=0
FK at home:                X=400mm, Y=0, Z=62mm, T=0deg (arm straight forward, level)
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

# Physical constants (mm)
D_BASE  = 62.0
L_UPPER = 160.0
L_FORE  = 160.0
L_WRIST =  80.0
MAX_REACH = L_UPPER + L_FORE + L_WRIST  # 400 mm

HOME_RAD = dict(b=0.0, s=math.pi/2, e=math.pi/2, h=math.pi)

# Corrected joint limits (normalised degrees) from Waveshare documentation
JOINT_LIMITS = {
    "b": (-180.0,  180.0),   # BASE:     360 deg full rotation
    "s": ( -90.0,   90.0),   # SHOULDER: 180 deg, doc: -90 to +90
    "e": (-135.0,   90.0),   # ELBOW:    225 deg, doc: fw -45 to +180, norm = fw-90
    "h": (-118.0,  118.0),   # HAND:     270 deg wrist mode, doc: fw 45-315, norm = fw-180
}


@dataclass
class Pose:
    x: float
    y: float
    z: float
    t: float

    def __str__(self):
        return (f"X={self.x:+.1f}mm  Y={self.y:+.1f}mm  "
                f"Z={self.z:+.1f}mm  T={self.t:+.1f}deg")


@dataclass
class JointAngles:
    b: float = 0.0
    s: float = 0.0
    e: float = 0.0
    h: float = 0.0

    def within_limits(self, tol=0.5):
        for key, (lo, hi) in JOINT_LIMITS.items():
            if not (lo - tol <= getattr(self, key) <= hi + tol):
                return False
        return True

    def to_firmware_degrees(self):
        """Convert normalised -> firmware degree convention."""
        return dict(b=self.b, s=self.s + 90.0, e=self.e + 90.0, h=self.h + 180.0)

    @classmethod
    def from_firmware_radians(cls, b=0.0, s=math.pi/2, e=math.pi/2, h=math.pi):
        return cls(
            b=math.degrees(b),
            s=math.degrees(s) - 90.0,
            e=math.degrees(e) - 90.0,
            h=math.degrees(h) - 180.0,
        )

    def __str__(self):
        return f"b={self.b:+.2f}  s={self.s:+.2f}  e={self.e:+.2f}  h={self.h:+.2f}"


def forward_kinematics(joints: JointAngles) -> Pose:
    """3R planar chain + rotating base -> world XYZ + EoAT tilt."""
    s_r = math.radians(joints.s)
    e_r = math.radians(joints.e)
    h_r = math.radians(joints.h)
    b_r = math.radians(joints.b)

    a_upper = s_r
    a_fore  = s_r + e_r
    a_hand  = s_r + e_r + h_r

    r = (L_UPPER * math.cos(a_upper)
         + L_FORE  * math.cos(a_fore)
         + L_WRIST * math.cos(a_hand))
    z_above_sh = (L_UPPER * math.sin(a_upper)
                  + L_FORE  * math.sin(a_fore)
                  + L_WRIST * math.sin(a_hand))

    return Pose(
        x=round(r * math.cos(b_r), 2),
        y=round(r * math.sin(b_r), 2),
        z=round(D_BASE + z_above_sh, 2),
        t=round(math.degrees(a_hand), 2),
    )


def inverse_kinematics(x, y, z, t=None, elbow_up=True):
    """
    Closed-form 3R IK with corrected joint limits from Waveshare docs.
    t: desired EoAT tilt in degrees (None = keep level, T=0).
    Returns JointAngles or None if unreachable / outside limits.
    """
    b_deg = math.degrees(math.atan2(y, x))
    r_horiz = math.hypot(x, y)
    z_sh = z - D_BASE

    t_r = math.radians(t) if t is not None else 0.0
    r_wc = r_horiz - L_WRIST * math.cos(t_r)
    z_wc = z_sh    - L_WRIST * math.sin(t_r)

    d = math.hypot(r_wc, z_wc)

    if d > L_UPPER + L_FORE + 1e-3:
        return None
    if d < 1e-3:
        return None

    cos_e_int = (L_UPPER**2 + L_FORE**2 - d**2) / (2.0 * L_UPPER * L_FORE)
    cos_e_int = max(-1.0, min(1.0, cos_e_int))
    e_interior = math.acos(cos_e_int)
    e_r = math.pi - e_interior
    if not elbow_up:
        e_r = -e_r

    phi   = math.atan2(z_wc, r_wc)
    cos_b = (L_UPPER**2 + d**2 - L_FORE**2) / (2.0 * L_UPPER * d)
    cos_b = max(-1.0, min(1.0, cos_b))
    beta  = math.acos(cos_b)
    s_r   = phi + (beta if elbow_up else -beta)

    h_r = t_r - s_r - e_r

    joints = JointAngles(
        b=b_deg,
        s=math.degrees(s_r),
        e=math.degrees(e_r),
        h=math.degrees(h_r),
    )

    if not joints.within_limits():
        return None
    return joints


def workspace_reachable(x, y, z, t=0.0):
    """Quick geometric reachability check (ignores joint limits)."""
    r  = math.hypot(x, y) - L_WRIST * math.cos(math.radians(t))
    zs = z - D_BASE       - L_WRIST * math.sin(math.radians(t))
    d  = math.hypot(r, zs)
    return 1e-3 < d <= L_UPPER + L_FORE + 1e-3


def home_pose():
    """Return EoAT pose and joint angles at the firmware home position."""
    joints = JointAngles.from_firmware_radians(**HOME_RAD)
    pose   = forward_kinematics(joints)
    return pose, joints


def make_firmware_ik_cmd(x, y, z, t=0.0, speed=800, accel=10):
    """T=1041: uses the arm's own onboard IK solver (always preferred for movement)."""
    return {"T": 1041, "x": round(x, 1), "y": round(y, 1),
            "z": round(z, 1), "t": round(t, 1),
            "spd": speed, "acc": accel}


def make_joints_cmd(joints: JointAngles, speed=800):
    """T=122: all-joints command from our Python IK solution."""
    fw = joints.to_firmware_degrees()
    return {"T": 122, "b": round(fw["b"], 2), "s": round(fw["s"], 2),
            "e": round(fw["e"], 2), "h": round(fw["h"], 2), "spd": speed}


if __name__ == "__main__":
    print("=" * 62)
    print("  RoArm-M2-S  Kinematics  (corrected from Waveshare docs)")
    print("=" * 62)
    print(f"\n  Arm geometry (mm):")
    print(f"    D_BASE  = {D_BASE:.0f}  (shoulder pivot / table surface offset)")
    print(f"    L_UPPER = {L_UPPER:.0f}  (shoulder -> elbow)")
    print(f"    L_FORE  = {L_FORE:.0f}  (elbow -> wrist)")
    print(f"    L_WRIST = {L_WRIST:.0f}   (wrist -> EoAT tip)")
    print(f"    MAX_REACH = {MAX_REACH:.0f} mm horizontal")

    print(f"\n  Joint limits (normalised degrees, from Waveshare docs):")
    labels = {"b":"Base (360 total)","s":"Shoulder (180 total)",
              "e":"Elbow (225 total, asymmetric)","h":"Hand/Wrist (270 wrist mode)"}
    for k, (lo, hi) in JOINT_LIMITS.items():
        print(f"    {labels[k]:35s}: {lo:+.0f} to {hi:+.0f} deg")

    pose, joints = home_pose()
    print(f"\n  Home position (forward kinematics):")
    print(f"    X = {pose.x:+8.1f} mm   forward from base")
    print(f"    Y = {pose.y:+8.1f} mm   lateral")
    print(f"    Z = {pose.z:+8.1f} mm   height above table/base plate")
    print(f"    T = {pose.t:+8.1f} deg  EoAT tilt")

    print(f"\n  Min reachable Z at key X positions (elbow-up, T=0):")
    for x in [200, 250, 300, 350]:
        min_z = None
        for z in range(300, -150, -1):
            if inverse_kinematics(x, 0, z, t=0, elbow_up=True) or \
               inverse_kinematics(x, 0, z, t=0, elbow_up=False):
                min_z = z
            elif min_z is not None:
                break
        print(f"    X={x}mm -> min Z = {min_z}mm  "
              f"({'above' if min_z and min_z > 0 else 'below'} table surface)")
    print("=" * 62)

"""
RoArm-M2-S Serial Controller
Core communication layer over UART/USB at 115200 baud.
All commands are JSON with "T" as the command type field.
"""

import serial
import threading
import json
import time
import queue
import logging
from typing import Callable, Optional

logger = logging.getLogger(__name__)

# ── Command Type Constants ────────────────────────────────────────────────────
class CMD:
    # Movement
    XYZT_DIRECT      = 1041   # Move to XYZ+T coordinates (no blocking)
    JOINT_CTRL       = 121    # Single joint by angle
    ALL_JOINTS       = 122    # All joints simultaneously (b/s/e/h)
    # Info / Feedback
    GET_JOINT_FEEDBACK = 105  # Request joint angles + servo info
    # Torque
    TORQUE_LOCK      = 210    # {"T":210,"cmd":0|1}
    DYNAMIC_ADAPT    = 112    # Compliance / soft mode
    # LED
    LED_CTRL         = 114    # {"T":114,"led":0-255}
    # Task / Sequence
    TASK_RUN         = 220    # Run stored task file
    TASK_STOP        = 221    # Stop running task
    TASK_SAVE        = 201    # Save task file
    # Home / Reset
    GO_HOME          = 131    # Move to home pose


class RoArm:
    """
    Thread-safe interface to the RoArm-M2-S over serial.

    Usage:
        arm = RoArm("/dev/ttyUSB0")
        arm.connect()
        arm.move_to(x=200, y=0, z=150)
        arm.disconnect()
    """

    BAUD = 115200

    def __init__(self, port: str):
        self.port = port
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._rx_thread: Optional[threading.Thread] = None
        self._running = False
        self._feedback_queue: queue.Queue = queue.Queue(maxsize=64)
        self._feedback_callbacks: list[Callable] = []
        self.last_feedback: Optional[dict] = None

    # ── Connection ────────────────────────────────────────────────────────────

    def connect(self) -> bool:
        try:
            self._ser = serial.Serial(
                self.port,
                baudrate=self.BAUD,
                timeout=1.0,
                dsrdtr=None,
            )
            self._ser.setRTS(False)
            self._ser.setDTR(False)
            self._running = True
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()
            logger.info(f"Connected to RoArm on {self.port}")
            return True
        except serial.SerialException as e:
            logger.error(f"Connection failed: {e}")
            return False

    def disconnect(self):
        self._running = False
        if self._ser and self._ser.is_open:
            self._ser.close()
        logger.info("Disconnected from RoArm")

    @property
    def connected(self) -> bool:
        return bool(self._ser and self._ser.is_open and self._running)

    # ── Low-level send / receive ──────────────────────────────────────────────

    def send_raw(self, cmd: dict) -> bool:
        """Send a JSON command dict. Returns True on success."""
        if not self.connected:
            logger.warning("Not connected — command dropped")
            return False
        payload = json.dumps(cmd, separators=(",", ":")) + "\n"
        try:
            with self._lock:
                self._ser.write(payload.encode("utf-8"))
            logger.debug(f"TX: {payload.strip()}")
            return True
        except serial.SerialException as e:
            logger.error(f"Write error: {e}")
            return False

    def _rx_loop(self):
        """Background thread: read lines, parse JSON, dispatch callbacks."""
        while self._running:
            try:
                line = self._ser.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                logger.debug(f"RX: {line}")
                try:
                    data = json.loads(line)
                    self.last_feedback = data
                    self._feedback_queue.put_nowait(data)
                    for cb in self._feedback_callbacks:
                        try:
                            cb(data)
                        except Exception:
                            pass
                except json.JSONDecodeError:
                    logger.debug(f"Non-JSON RX: {line}")
            except Exception:
                if self._running:
                    time.sleep(0.05)

    def add_feedback_callback(self, cb: Callable):
        """Register a callable(data: dict) for every incoming JSON packet."""
        self._feedback_callbacks.append(cb)

    def poll_feedback(self, timeout: float = 0.5) -> Optional[dict]:
        """Block up to `timeout` seconds for the next feedback packet."""
        try:
            return self._feedback_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    # ── Movement Commands ─────────────────────────────────────────────────────

    def move_to(self, x: float, y: float, z: float, t: float = 0.0,
                speed: int = 1000, accel: int = 10) -> bool:
        """Move end-effector to Cartesian coordinates (mm) + wrist angle (°)."""
        return self.send_raw({"T": CMD.XYZT_DIRECT, "x": x, "y": y,
                               "z": z, "t": t, "spd": speed, "acc": accel})

    def move_joint(self, joint: int, angle: float, speed: int = 1000) -> bool:
        """
        Rotate a single joint.
        joint: 1=base, 2=shoulder, 3=elbow, 4=wrist/hand
        angle: degrees
        """
        return self.send_raw({"T": CMD.JOINT_CTRL, "joint": joint,
                               "angle": angle, "spd": speed})

    def move_all_joints(self, base: float, shoulder: float,
                        elbow: float, hand: float, speed: int = 1000) -> bool:
        """Set all four joints simultaneously."""
        return self.send_raw({"T": CMD.ALL_JOINTS, "b": base, "s": shoulder,
                               "e": elbow, "h": hand, "spd": speed})

    def go_home(self) -> bool:
        """Return to the home / zero pose."""
        return self.send_raw({"T": CMD.GO_HOME})

    # ── Feedback ──────────────────────────────────────────────────────────────

    def request_feedback(self) -> bool:
        """Ask the arm to send back current joint angles and servo status."""
        return self.send_raw({"T": CMD.GET_JOINT_FEEDBACK})

    # ── Torque / Compliance ───────────────────────────────────────────────────

    def set_torque(self, enabled: bool) -> bool:
        return self.send_raw({"T": CMD.TORQUE_LOCK, "cmd": 1 if enabled else 0})

    def set_dynamic_adaptation(self, enabled: bool,
                                max_torque: int = 200) -> bool:
        """Enable soft/compliance mode so the arm yields to external force."""
        mode = 1 if enabled else 0
        torque = max_torque if enabled else 1000
        return self.send_raw({"T": CMD.DYNAMIC_ADAPT, "mode": mode,
                               "b": torque, "s": torque,
                               "e": torque, "h": torque})

    # ── LED ───────────────────────────────────────────────────────────────────

    def set_led(self, brightness: int) -> bool:
        """0 = off, 255 = full brightness."""
        return self.send_raw({"T": CMD.LED_CTRL, "led": max(0, min(255, brightness))})

    # ── Sequences ─────────────────────────────────────────────────────────────

    def run_sequence(self, sequence: list[dict], delay: float = 0.5) -> int:
        """
        Execute a list of command dicts in order.
        Each step may include an optional "_delay" key (seconds) to override
        the default inter-step pause.
        Returns the number of commands sent.
        """
        sent = 0
        for step in sequence:
            step_delay = step.pop("_delay", delay)
            if self.send_raw(step):
                sent += 1
            time.sleep(step_delay)
        return sent

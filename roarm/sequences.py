"""
Sequence Manager
Load, save, and run pre-programmed motion sequences stored as JSON files.
"""

import json
import os
import time
import threading
import logging
from pathlib import Path
from typing import Optional, Callable

logger = logging.getLogger(__name__)

DEFAULT_DIR = Path(__file__).parent.parent / "sequences"


class SequenceManager:
    """
    Manages named motion sequences persisted as JSON files.

    A sequence file looks like:
    {
      "name": "Pick and Place",
      "description": "Simple demo sequence",
      "steps": [
        {"T": 131},
        {"T": 1041, "x": 200, "y": 0, "z": 150, "t": 0, "spd": 800, "acc": 10, "_delay": 1.5},
        ...
      ]
    }
    """

    def __init__(self, directory: Optional[Path] = None):
        self.directory = Path(directory) if directory else DEFAULT_DIR
        self.directory.mkdir(parents=True, exist_ok=True)
        self._run_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

    # ── File I/O ──────────────────────────────────────────────────────────────

    def list_sequences(self) -> list[str]:
        return sorted(p.stem for p in self.directory.glob("*.json"))

    def load(self, name: str) -> Optional[dict]:
        path = self.directory / f"{name}.json"
        if not path.exists():
            logger.error(f"Sequence not found: {name}")
            return None
        with open(path) as f:
            return json.load(f)

    def save(self, name: str, steps: list[dict],
             description: str = "") -> bool:
        path = self.directory / f"{name}.json"
        data = {"name": name, "description": description, "steps": steps}
        try:
            with open(path, "w") as f:
                json.dump(data, f, indent=2)
            logger.info(f"Saved sequence '{name}' ({len(steps)} steps)")
            return True
        except OSError as e:
            logger.error(f"Save failed: {e}")
            return False

    def delete(self, name: str) -> bool:
        path = self.directory / f"{name}.json"
        if path.exists():
            path.unlink()
            return True
        return False

    # ── Execution ─────────────────────────────────────────────────────────────

    def run(self, arm, name: str, on_step: Optional[Callable] = None,
            on_done: Optional[Callable] = None):
        """
        Run a named sequence in a background thread.
        on_step(index, total, step) called before each step.
        on_done(completed: bool) called when finished or stopped.
        """
        seq = self.load(name)
        if seq is None:
            if on_done:
                on_done(False)
            return

        self._stop_event.clear()

        def _runner():
            steps = seq.get("steps", [])
            total = len(steps)
            for i, raw_step in enumerate(steps):
                if self._stop_event.is_set():
                    logger.info("Sequence stopped by user")
                    if on_done:
                        on_done(False)
                    return
                step = dict(raw_step)  # copy so we don't mutate the file data
                delay = step.pop("_delay", 0.5)
                if on_step:
                    on_step(i, total, step)
                arm.send_raw(step)
                # Respect the stop event during the delay
                self._stop_event.wait(timeout=delay)
            if on_done:
                on_done(True)

        self._run_thread = threading.Thread(target=_runner, daemon=True)
        self._run_thread.start()

    def stop(self):
        self._stop_event.set()

    @property
    def running(self) -> bool:
        return self._run_thread is not None and self._run_thread.is_alive()


# ── Built-in example sequences ────────────────────────────────────────────────

EXAMPLE_SEQUENCES = {
    "demo_wave": {
        "name": "demo_wave",
        "description": "Simple wave gesture",
        "steps": [
            {"T": 131, "_delay": 1.0},
            {"T": 122, "b": 0.0, "s": 60.0, "e": -30.0, "h": 45.0, "spd": 800, "_delay": 1.5},
            {"T": 122, "b": 0.0, "s": 60.0, "e": -30.0, "h": -45.0, "spd": 600, "_delay": 0.8},
            {"T": 122, "b": 0.0, "s": 60.0, "e": -30.0, "h": 45.0, "spd": 600, "_delay": 0.8},
            {"T": 122, "b": 0.0, "s": 60.0, "e": -30.0, "h": -45.0, "spd": 600, "_delay": 0.8},
            {"T": 131, "_delay": 1.0},
        ],
    },
    "demo_sweep": {
        "name": "demo_sweep",
        "description": "Slow 180° base sweep",
        "steps": [
            {"T": 131, "_delay": 1.0},
            {"T": 121, "joint": 1, "angle": -90, "spd": 400, "_delay": 3.0},
            {"T": 121, "joint": 1, "angle":  90, "spd": 400, "_delay": 3.0},
            {"T": 131, "_delay": 1.0},
        ],
    },
}


def install_examples(manager: SequenceManager):
    """Write example sequences to disk if they don't already exist."""
    for name, data in EXAMPLE_SEQUENCES.items():
        if name not in manager.list_sequences():
            manager.save(name, data["steps"], data["description"])
